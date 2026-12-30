/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * chirp_tx: the transmit side of the chirp_corr over-the-air test. Every period it plays one up/down chirp pair,
 * the waveform chirp_corr correlates against (same L and bw: L samples at 16 MS/s per half, sweep bw * 16 MHz
 * centred on the carrier, the down half right after the up half), through the S3's own radio: the esp_sdr DAC
 * banks at 40 MS/s, streamed (esp_sdr_tx_fire_stream: three banks in rotation, refilled between seams by the
 * generator below), so a pair can be up to L_MAX long. Weakest power step by default, 2450 MHz (2.4 GHz ISM).
 *
 * Transmit is OFF at boot; `tx on` starts the bursts, `tx off` stops them, `tx once` sends one. `cw <offset_kHz> <ms>`
 * sends one CW tone burst (a reference for the receiver's loop tests): carrier + offset inside 2402-2480 MHz,
 * <= 1000 ms, then a rest of nine times its length. `pchirp` sends a chirp made by the PLL instead: the DAC holds a
 * constant word (CW at the LO) while core 0 steps the SDM frequency word on a timetable (same limits as cw).
 * Between bursts the radio is back in receive (the TX session lasts the PLL settle, about 8.5 ms, and the burst).
 *
 * The DAC skips ESP_SDR_SEAM_CYCLES at each bank seam: those samples are left out of the waveform, so the chirp
 * stays on its time grid. stage() (the old three-bank frame) is kept as the reference `gentest` checks against.
 */
#include <errno.h>
#include <stdint.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_idf_version.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "board_xtal.h"
#include "lab_shell.h"
#include "sdr_os.h"

#define P sdr_console_printf
#define TX_CORE 1
#define TX_RATE ESP_SDR_RATE_40MSPS
#define RX_FS   16e6 /* chirp_corr's sample rate: L and bw are given in its units */
#define LUT_BITS 12
#define LUT_N   (1U << LUT_BITS)
#define SEAM_SAMPLES 14U /* ESP_SDR_SEAM_CYCLES at 40 MS/s (6 cycles a sample at 240 MHz) */
#define UNIT    ESP_SDR_SAMPLES_MAX /* samples a bank in a streamed burst */
#define CHUNK   1024U /* words a fill call between seams */
#define SEG     2048U /* the generator restarts from the exact 64-bit phase this often */
#define L_MAX   (1U << 20)

static const char build_stamp[] = LTE_BUILD_STAMP;

static struct {
	volatile bool on, once;
	volatile uint32_t mhz, period_ms;
	volatile int gain, amp;
	volatile unsigned L;
	volatile float bw;
	volatile bool inv; /* swap the halves' sweep direction (conjugate), if the receiver sees them mirrored */
	volatile unsigned hold; /* each generated sample goes to `hold` DAC words (1, 2 or 4) */
	struct esp_sdr_tx_stream_stats st;
	uint32_t banks;
	/* statistics */
	uint32_t bursts, failures;
	int last_rc;
	uint32_t stage_us, session_us;
	/* CW: one pending burst (offset from the carrier, length), the rest that follows it */
	volatile bool cw_pending;
	volatile int32_t cw_off_khz;
	volatile uint32_t cw_ms;
	int64_t cw_rest_until_us;
	int cw_rc;
} g = {.mhz = 2450, .period_ms = 70, .gain = 0, .amp = 300, .L = 8192, .bw = 0.5f, .hold = 1};

static int16_t sin_lut[LUT_N];

static void lut_init(void)
{
	for (unsigned i = 0; i < LUT_N; i++) sin_lut[i] = (int16_t)lrint(32767.0 * sin(2.0 * M_PI * i / LUT_N));
}

/* The streamed generator: a table of packed DAC words (amplitude in), and the chirp's phase in Q48 cycles,
 * sample n of a half at n D0 + DD n (n - 1) / 2 (as stage() steps it). Each SEG samples restart from that in
 * 64 bits; inside, 32-bit phase, step and step change (errors well under a thousandth of a cycle a segment). The
 * down half is the up half conjugated: phase, step and step change negated. */
static uint32_t wlut[LUT_N];
static int wlut_amp = -1;
static struct {
	uint32_t h;
	uint64_t D0, DD;
	unsigned hold;
	bool inv;
} gs;

static void wlut_build(int amp)
{
	for (unsigned i = 0; i < LUT_N; i++) {
		const int32_t s = sin_lut[i], co = sin_lut[(i + LUT_N / 4U) & (LUT_N - 1U)];
		wlut[i] = esp_sdr_tx_word((int16_t)((co * amp) >> 15), (int16_t)((s * amp) >> 15));
	}
	wlut_amp = amp;
}

/* Hold 1: runs of 16 at a constant step, the phase and step brought back to the exact recurrence after each (the
 * phase inside a run lags by at most 105 dd: under a thousandth of a cycle for an 8 MHz sweep in 0.5 ms). */
#define RUN 16U
static IRAM_ATTR void run1(uint32_t *dst, uint32_t n, uint32_t ph, uint32_t d, uint32_t dd)
{
	const uint32_t *const lut = wlut;
	const uint32_t fix = dd * (RUN * (RUN - 1U) / 2U), step = dd * RUN;
	uint32_t i = 0;
	for (; i + RUN <= n; i += RUN) {
		uint32_t *const o = dst + i;
		uint32_t p = ph;
#pragma GCC unroll 16
		for (uint32_t k = 0; k < RUN; k++) {
			o[k] = lut[p >> (32 - LUT_BITS)];
			p += d;
		}
		ph = p + fix;
		d += step;
	}
	for (; i < n; i++) {
		dst[i] = lut[ph >> (32 - LUT_BITS)];
		ph += d;
		d += dd;
	}
}

static IRAM_ATTR void run2(uint32_t *dst, uint32_t n, uint32_t ph, uint32_t d, uint32_t dd)
{
	const uint32_t *const lut = wlut;
	uint32_t i = 0;
	for (; i + 1U < n; i += 2U) {
		const uint32_t w = lut[ph >> (32 - LUT_BITS)];
		dst[i] = w;
		dst[i + 1U] = w;
		ph += d;
		d += dd;
	}
	if (i < n) dst[i] = lut[ph >> (32 - LUT_BITS)];
}

static IRAM_ATTR void run4(uint32_t *dst, uint32_t n, uint32_t ph, uint32_t d, uint32_t dd)
{
	const uint32_t *const lut = wlut;
	uint32_t i = 0;
	for (; i + 3U < n; i += 4U) {
		const uint32_t w = lut[ph >> (32 - LUT_BITS)];
		dst[i] = w;
		dst[i + 1U] = w;
		dst[i + 2U] = w;
		dst[i + 3U] = w;
		ph += d;
		d += dd;
	}
	for (const uint32_t w = lut[ph >> (32 - LUT_BITS)]; i < n; i++) dst[i] = w;
}

/* esp_sdr_tx_fill_fn: stream samples [first, first + n), the pair then zeros. */
static IRAM_ATTR void fill(void *user, uint32_t *dst, uint32_t first, size_t n)
{
	(void)user;
	uint32_t s = first;
	while (n != 0U) {
		if (s >= 2U * gs.h) {
			for (size_t i = 0; i < n; i++) dst[i] = 0;
			return;
		}
		const bool second = s >= gs.h;
		const uint64_t m = second ? s - gs.h : s, H = gs.hold;
		uint32_t seg = (second ? 2U * gs.h : gs.h) - s;
		if (seg > n) seg = (uint32_t)n;
		if (seg > SEG) seg = SEG;
		const uint64_t ph48 = m * gs.D0 + gs.DD * (m * (m - 1U) / 2U), d48 = gs.D0 + m * gs.DD;
		const uint64_t dh48 = H * d48 + gs.DD * (H * (H - 1U) / 2U), ddh48 = H * H * gs.DD;
		uint32_t ph = (uint32_t)(ph48 >> 16), d = (uint32_t)((dh48 + 0x8000U) >> 16),
			 dd = (uint32_t)((ddh48 + 0x8000U) >> 16);
		if (second != gs.inv) ph = 0U - ph, d = 0U - d, dd = 0U - dd;
		if (H == 4U) run4(dst, seg, ph, d, dd);
		else if (H == 2U) run2(dst, seg, ph, d, dd);
		else run1(dst, seg, ph, d, dd);
		dst += seg;
		s += seg;
		n -= seg;
	}
}

static uint32_t half_len(unsigned L);

/* CW generator: phase steps d a DAC sample (Q32 cycles), continuous over the seams (stream sample s at phase s d). */
static uint32_t cw_d;

static IRAM_ATTR void fill_cw(void *user, uint32_t *dst, uint32_t first, size_t n)
{
	(void)user;
	run1(dst, (uint32_t)n, first * cw_d, cw_d, 0U);
}

static void gen_setup(unsigned L, float bw, unsigned hold, bool inv)
{
	const double r = RX_FS / esp_sdr_tx_rate_hz(TX_RATE), q48 = 281474976710656.0;
	gs.D0 = (uint64_t)llround(bw * (r * r / (2.0 * L) - r / 2.0) * q48);
	gs.DD = (uint64_t)llround(bw * r * r / L * q48);
	gs.h = half_len(L);
	gs.hold = hold;
	gs.inv = inv;
}

/* Banks a streamed burst takes: the pair, the last bank padded with zeros. */
static uint32_t stream_banks(uint32_t h)
{
	const uint32_t total = 2U * h, stride = UNIT + SEAM_SAMPLES;
	return total <= UNIT ? 1U : (total - UNIT + stride - 1U) / stride + 1U;
}

/* Samples of one half at the DAC rate, and the whole pair. */
static uint32_t half_len(unsigned L)
{
	return (uint32_t)((double)L * esp_sdr_tx_rate_hz(TX_RATE) / RX_FS + 0.5);
}

/* The pair into the three banks. Phase in cycles, Q48 (the low 48 bits of a uint64): t = n r in receive samples
 * (r = 16 MS/s / 40 MS/s), f(t) = bw (t^2 / (2 L) - t / 2), stepped by the exact second difference. counts out. */
static int stage(unsigned L, float bw, int amp, bool inv, size_t counts[3])
{
	const uint32_t h = half_len(L), total = 2U * h;
	if (total < 3U * ESP_SDR_SAMPLES_MIN + 2U * SEAM_SAMPLES) return -EINVAL;
	const uint32_t c = (total - 2U * SEAM_SAMPLES) / 3U;
	counts[0] = c;
	counts[1] = c;
	counts[2] = total - 2U * SEAM_SAMPLES - 2U * c;
	if (counts[2] > ESP_SDR_SAMPLES_MAX || c > ESP_SDR_SAMPLES_MAX) return -EINVAL;

	const double r = RX_FS / esp_sdr_tx_rate_hz(TX_RATE), q48 = 281474976710656.0;
	const double d0 = bw * (r * r / (2.0 * L) - r / 2.0), dd = bw * r * r / L;
	const int64_t D0 = llround(d0 * q48), DD = llround(dd * q48);
	volatile uint32_t *bank[3];
	for (int b = 0; b < 3; b++) {
		size_t words;
		bank[b] = esp_sdr_tx_loop_buf(b, &words);
		if (bank[b] == NULL || words < counts[b]) return -ENOSPC;
	}
	/* Sample n of the pair goes to bank b at j, or into a seam hole (dropped). */
	unsigned b = 0;
	uint32_t j = 0, hole = 0;
	for (int half = 0; half < 2; half++) {
		const bool down = (half == 1) != inv;
		uint64_t ph = 0, d = (uint64_t)D0;
		for (uint32_t n = 0; n < h; n++) {
			const uint32_t idx = (uint32_t)(ph >> (48 - LUT_BITS)) & (LUT_N - 1U);
			ph += d;
			d += (uint64_t)DD;
			if (hole != 0U) {
				hole--;
				continue;
			}
			const int32_t s = sin_lut[idx], co = sin_lut[(idx + LUT_N / 4U) & (LUT_N - 1U)];
			const int16_t re = (int16_t)((co * amp) >> 15), im = (int16_t)(((down ? -s : s) * amp) >> 15);
			bank[b][j++] = esp_sdr_tx_word(re, im);
			if (j == counts[b] && b < 2U) {
				b++;
				j = 0;
				hole = SEAM_SAMPLES;
			}
		}
	}
	return (b == 2U && j == counts[2]) ? 0 : -EIO;
}

/* One burst: fill the banks, open the TX session (PLL retune and settle), fire, back to receive. */
static int burst(void)
{
	const uint32_t mhz = g.mhz;
	uint32_t t0 = sdr_cycles32();
	int rc = esp_sdr_tx_set_gain(g.gain);
	if (g.amp != wlut_amp) wlut_build(g.amp);
	gen_setup(g.L, g.bw, g.hold, g.inv);
	g.banks = stream_banks(gs.h);
	const uint32_t t1 = sdr_cycles32();
	if (rc == 0) {
		rc = esp_sdr_tx_loop_begin_on(TX_RATE, mhz);
		if (rc == 0) {
			esp_sdr_tx_cpu_own();
			rc = esp_sdr_tx_fire_stream(UNIT, g.banks, CHUNK, fill, NULL, &g.st);
			const int e = esp_sdr_tx_loop_end_on(mhz);
			if (rc == 0) rc = e;
		}
	}
	g.stage_us = sdr_cycles_to_us(t1 - t0);
	g.session_us = sdr_cycles_to_us(sdr_cycles32() - t1);
	g.bursts++;
	if (rc != 0) g.failures++;
	g.last_rc = rc;
	return rc;
}

/* CW limits: the carrier plus offset stays inside 2402-2480 MHz (2.4 GHz ISM, with a margin), a burst is at most
 * CW_MAX_MS and is followed by a rest of nine times its length (10 % duty at most), enforced here. */
#define CW_MAX_MS 1000U
#define CW_LO_KHZ 2402000L
#define CW_HI_KHZ 2480000L
#define CW_MAX_OFF_KHZ 8000L

static int cw_burst(void)
{
	const uint32_t mhz = g.mhz, ms = g.cw_ms;
	const double fs = esp_sdr_tx_rate_hz(TX_RATE);
	int rc = esp_sdr_tx_set_gain(g.gain);
	if (g.amp != wlut_amp) wlut_build(g.amp);
	cw_d = (uint32_t)(int32_t)llround((double)g.cw_off_khz * 1e3 / fs * 4294967296.0);
	const uint32_t banks = (uint32_t)((double)ms * 1e-3 * fs / (UNIT + SEAM_SAMPLES)) + 1U;
	const uint32_t t1 = sdr_cycles32();
	if (rc == 0) {
		rc = esp_sdr_tx_loop_begin_on(TX_RATE, mhz);
		if (rc == 0) {
			esp_sdr_tx_cpu_own();
			rc = esp_sdr_tx_fire_stream(UNIT, banks, CHUNK, fill_cw, NULL, &g.st);
			const int e = esp_sdr_tx_loop_end_on(mhz);
			if (rc == 0) rc = e;
		}
	}
	const uint32_t us = sdr_cycles_to_us(sdr_cycles32() - t1);
	g.cw_rest_until_us = esp_timer_get_time() + 9LL * us;
	g.session_us = us;
	return rc;
}

/* ---- PLL-stepped chirp: the DAC plays a constant word (CW at the LO) and a task on core 0 steps the RF PLL's SDM
 * word (0x63 regs 3/4/5, f_pll = 30 MHz x (32 + W / 65536)) on a timetable: a sawtooth from -span/2 to +span/2 in
 * `steps` steps of `dwell` us, `sweeps` times. Same limits as cw (2402-2480 MHz, <= CW_MAX_MS, 9x rest), and the
 * span stays inside one cap code's lock range (+-PC_MAX_HALF_KHZ). */
#define PC_MAX_HALF_KHZ 12000L
#define PC_LEAD_US 2000U /* the sweep starts this long after the stream is fired (the first three banks fill first) */
static struct {
	volatile bool pending, go, done;
	int32_t half_khz, off_khz;
	uint32_t steps, sweeps;
	double dwell_us;
	int mode;
	uint32_t w0;
	int rc;
	/* results */
	uint32_t writes, wr_max_cyc, wr_sum_cyc, late, late_max_us, sweep_us, readback;
	TaskHandle_t task;
} pc;

/* ---- the analog I2C master (0x6000E000) behind rom_chip_i2c_*: register dump around one ROM write, and timings ---- */
extern void rom_chip_i2c_writeReg(unsigned block, unsigned host, unsigned reg, unsigned data);
extern unsigned rom_chip_i2c_readReg(unsigned block, unsigned host, unsigned reg);
#define I2C_MST ((volatile uint32_t *)0x6000E000)

/* Direct host-1 command: slave 7:0, reg 15:8, data 23:16, bit 24 write, bit 25 busy (from i2cdiag). */
static IRAM_ATTR void mst_write(unsigned reg, unsigned val)
{
	while (I2C_MST[1] & BIT(25)) {
	}
	I2C_MST[1] = BIT(24) | (val & 0xFFU) << 16 | (reg & 0xFFU) << 8 | 0x63U;
	while (I2C_MST[1] & BIT(25)) {
	}
}

static uint32_t sdm_read(void)
{
	return (uint32_t)esp_sdr_i2c_read(0x63, 3) << 16 | (uint32_t)esp_sdr_i2c_read(0x63, 4) << 8 |
	       (uint32_t)esp_sdr_i2c_read(0x63, 5);
}

/* mode 0: vendor latch bracket (0x63:0 = 07, hi, mid, lo, 0x63:0 = 17); 1: hi, mid, lo; 2: lo only; 3: mid, lo
 * (mode 4, in pc_task: direct master writes, the middle byte only when it changes).
 * Called on core 0 for the task on core 1 whose TX session holds the driver lock (esp_sdr_i2c_write_in_session). */
static void sdm_write(uint32_t w, int mode)
{
	if (mode == 0) (void)esp_sdr_i2c_write_in_session(0x63, 0, 0x07);
	if (mode <= 1) (void)esp_sdr_i2c_write_in_session(0x63, 3, (w >> 16) & 0xFFU);
	if (mode != 2) (void)esp_sdr_i2c_write_in_session(0x63, 4, (w >> 8) & 0xFFU);
	(void)esp_sdr_i2c_write_in_session(0x63, 5, w & 0xFFU);
	if (mode == 0) (void)esp_sdr_i2c_write_in_session(0x63, 0, 0x17);
}

static uint32_t pc_tab[4096]; /* the words of one sweep, filled at the start of the session */

static int32_t pc_words(double khz)
{
	return (int32_t)lround(khz * 1e3 * (g.mhz < esp_sdr_get_lo_split() ? 1.2 : 1.0) * 65536.0 / 30e6);
}

/* Core 0: waits for go, then the timetable (absolute times from the start, so a slow write does not stretch it). */
static void pc_task(void *arg)
{
	(void)arg;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		while (!pc.go) {
		}
		const uint32_t cps = sdr_cycles_per_sec() / 1000000U;
		const uint32_t t0 = sdr_cycles32() + PC_LEAD_US * cps;
		while ((int32_t)(sdr_cycles32() - t0) < 0) {
		}
		uint32_t k = 0, mid = (pc.w0 >> 8) & 0xFFU;
		sdr_irq_state_t ist = 0;
		if (pc.mode == 4) { /* the first step's middle byte ahead of time; no interrupts during the sweep (<= 200 ms) */
			ist = sdr_irq_mask();
			if (((pc_tab[0] >> 8) & 0xFFU) != mid) mid = (pc_tab[0] >> 8) & 0xFFU, mst_write(4, mid);
		}
		const uint32_t total = pc.steps * pc.sweeps;
		const uint64_t dq8 = (uint64_t)llround(pc.dwell_us * cps * 256.0);
		for (uint32_t s = 0; s < pc.sweeps; s++) {
			for (uint32_t i = 0; i < pc.steps; i++, k++) {
				const uint32_t due = t0 + (uint32_t)(((uint64_t)k * dq8) >> 8);
				int32_t late;
				while ((late = (int32_t)(sdr_cycles32() - due)) < 0) {
				}
				if ((uint32_t)late > cps) pc.late++;
				if ((uint32_t)late / cps > pc.late_max_us) pc.late_max_us = (uint32_t)late / cps;
				const uint32_t w = pc_tab[i];
				const uint32_t c0 = sdr_cycles32();
				if (pc.mode == 4) { /* direct: the low byte on time; the next step's middle byte right after it,
						     * when it changes (it only takes effect with the next low byte) */
					mst_write(5, w & 0xFFU);
					const uint32_t nx = pc_tab[i + 1U < pc.steps ? i + 1U : 0U];
					if (((nx >> 8) & 0xFFU) != mid) mid = (nx >> 8) & 0xFFU, mst_write(4, mid);
				} else {
					sdm_write(w, pc.mode);
				}
				const uint32_t c = sdr_cycles32() - c0;
				pc.writes++, pc.wr_sum_cyc += c;
				if (c > pc.wr_max_cyc) pc.wr_max_cyc = c;
			}
		}
		if (pc.mode == 4) sdr_irq_restore(ist);
		const uint32_t end = t0 + (uint32_t)(((uint64_t)total * dq8) >> 8);
		while ((int32_t)(sdr_cycles32() - end) < 0) {
		}
		pc.sweep_us = (sdr_cycles32() - t0) / cps;
		pc.done = true;
	}
}

/* pcloop: RF PLL loop registers (0x62 regs 4, 8, 10, 11 only: loop speed, measured on the receiver) written during a
 * pchirp session after the tune and restored before its end. The frequency word table is unchanged. */
static struct {
	int n;
	uint8_t reg[4], val[4], old[4];
} pcl;

static int pc_burst(void)
{
	const uint32_t mhz = g.mhz;
	const double fs = esp_sdr_tx_rate_hz(TX_RATE);
	int rc = esp_sdr_tx_set_gain(g.gain);
	if (g.amp != wlut_amp) wlut_build(g.amp);
	cw_d = (uint32_t)(int32_t)llround((double)pc.off_khz * 1e3 / fs * 4294967296.0);
	const double us = PC_LEAD_US + (double)pc.steps * pc.sweeps * pc.dwell_us + 1000.0;
	const uint32_t banks = (uint32_t)(us * 1e-6 * fs / (UNIT + SEAM_SAMPLES)) + 1U;
	pc.writes = pc.wr_max_cyc = pc.wr_sum_cyc = pc.late = pc.late_max_us = pc.sweep_us = 0;
	const uint32_t t1 = sdr_cycles32();
	if (rc == 0) {
		rc = esp_sdr_tx_loop_begin_on(TX_RATE, mhz);
		if (rc == 0) {
			pc.w0 = sdm_read();
			for (int i = 0; i < pcl.n; i++) {
				pcl.old[i] = (uint8_t)esp_sdr_i2c_read(0x62, pcl.reg[i]);
				(void)esp_sdr_i2c_write_in_session(0x62, pcl.reg[i], pcl.val[i]);
			}
			for (uint32_t i = 0; i < pc.steps; i++) {
				const double f = pc.steps > 1U ? -pc.half_khz + 2.0 * pc.half_khz * i / (pc.steps - 1U) : 0.0;
				pc_tab[i] = (uint32_t)((int32_t)pc.w0 + pc_words(f));
			}
			for (uint32_t i = 0; i < pc.steps && pc.mode == 4; i++)
				if ((pc_tab[i] >> 16) != (pc.w0 >> 16)) rc = -ERANGE; /* mode 4 never writes the high byte */
			if (rc == 0) {
				pc.go = false, pc.done = false;
				xTaskNotifyGive(pc.task);
				esp_sdr_tx_cpu_own();
				pc.go = true;
				rc = esp_sdr_tx_fire_stream(UNIT, banks, CHUNK, fill_cw, NULL, &g.st);
				const uint32_t tw = sdr_cycles32();
				while (!pc.done && sdr_cycles32() - tw < sdr_cycles_per_sec()) {
				}
				if (rc == 0 && !pc.done) rc = -ETIMEDOUT;
				pc.go = false;
			}
			pc.readback = sdm_read();
			for (int i = pcl.n; i-- > 0;) (void)esp_sdr_i2c_write_in_session(0x62, pcl.reg[i], pcl.old[i]);
			const int e = esp_sdr_tx_loop_end_on(mhz);
			if (rc == 0) rc = e;
		}
	}
	const uint32_t t = sdr_cycles_to_us(sdr_cycles32() - t1);
	g.cw_rest_until_us = esp_timer_get_time() + 9LL * t;
	g.session_us = t;
	return rc;
}

static void i2cdiag(void)
{
	uint32_t a[20], b[20];
	const unsigned v = (unsigned)esp_sdr_i2c_read(0x63, 5);
	sdr_irq_state_t st = sdr_irq_mask();
	for (int i = 0; i < 20; i++) a[i] = I2C_MST[i];
	rom_chip_i2c_writeReg(0x63, 1, 5, v);
	for (int i = 0; i < 20; i++) b[i] = I2C_MST[i];
	uint32_t c0 = sdr_cycles32();
	for (int k = 0; k < 100; k++) rom_chip_i2c_writeReg(0x63, 1, 5, v);
	const uint32_t cw = sdr_cycles32() - c0;
	c0 = sdr_cycles32();
	unsigned r = 0;
	for (int k = 0; k < 100; k++) r += rom_chip_i2c_readReg(0x63, 1, 5);
	const uint32_t cr = sdr_cycles32() - c0;
	sdr_irq_restore(st);
	P("i2cdiag: 0x63 reg 5 = %02x; ROM write %.2f us, ROM read %.2f us (100 each, interrupts masked, no lock)\n", v,
	  cw / 100.0 / (sdr_cycles_per_sec() / 1e6), cr / 100.0 / (sdr_cycles_per_sec() / 1e6));
	for (int i = 0; i < 20; i++)
		P("  +%02x: %08lx -> %08lx%s\n", i * 4, (unsigned long)a[i], (unsigned long)b[i], a[i] != b[i] ? "  *" : "");
	P("  +fc: %08lx\n", (unsigned long)I2C_MST[0xfc / 4]);
	(void)r;
}

/* i2cfast [conf_hex]: direct writes of 0x63 reg 5 (its own value), timed; optionally host-1 conf (+0x24) changed
 * for the test and restored. Reads the value back through the ROM. */
static void i2cfast(int conf)
{
	const unsigned v = (unsigned)esp_sdr_i2c_read(0x63, 5);
	sdr_irq_state_t st = sdr_irq_mask();
	const uint32_t old = I2C_MST[9];
	if (conf >= 0) I2C_MST[9] = (uint32_t)conf;
	uint32_t c0 = sdr_cycles32(), polls = 0;
	for (int k = 0; k < 100; k++) mst_write(5, v);
	const uint32_t cw = sdr_cycles32() - c0;
	/* one write: cycles until busy shows, and until it clears */
	I2C_MST[1] = BIT(24) | v << 16 | 5U << 8 | 0x63U;
	c0 = sdr_cycles32();
	uint32_t seen = 0, c1 = 0;
	while (1) {
		const uint32_t r = I2C_MST[1];
		polls++;
		if (r & BIT(25)) seen = 1;
		else if (seen || polls > 100000) break;
	}
	c1 = sdr_cycles32() - c0;
	const unsigned rb = rom_chip_i2c_readReg(0x63, 1, 5);
	const unsigned rb4 = rom_chip_i2c_readReg(0x63, 1, 4);
	I2C_MST[9] = old;
	sdr_irq_restore(st);
	const double cpu = sdr_cycles_per_sec() / 1e6;
	P("i2cfast conf %08lx (was %08lx): direct write %.2f us each (100), one write busy %s for %.2f us (%lu polls); "
	  "readback r5 %02x (wrote %02x), r4 %02x\n", (unsigned long)(conf >= 0 ? (uint32_t)conf : old), (unsigned long)old,
	  cw / 100.0 / cpu, seen ? "seen" : "never seen", c1 / cpu, (unsigned long)polls, rb, v, rb4);
}

static int pc_request(long half_khz, long steps, double dwell_us, long sweeps, int mode, long off_khz)
{
	if (g.on) return -EBUSY;
	if (half_khz < 0 || half_khz > PC_MAX_HALF_KHZ || steps < 1 || steps > 4096 || dwell_us < 1.0 || dwell_us > 100000 ||
	    sweeps < 1 || mode < 0 || mode > 4 || off_khz < -CW_MAX_OFF_KHZ || off_khz > CW_MAX_OFF_KHZ)
		return -EINVAL;
	const long total_ms = (long)((PC_LEAD_US + (double)steps * sweeps * dwell_us + 1000.0) / 1000.0) + 1;
	if (total_ms > (long)CW_MAX_MS || (mode == 4 && total_ms > 200)) return -E2BIG; /* mode 4 masks interrupts */
	const long c = (long)g.mhz * 1000L + off_khz;
	if (c - half_khz < CW_LO_KHZ || c + half_khz > CW_HI_KHZ) return -ERANGE;
	if (mode == 2) return -EINVAL; /* lo byte only would wrap inside the sweep */
	if (g.cw_pending || pc.pending || esp_timer_get_time() < g.cw_rest_until_us) return -EAGAIN;
	pc.half_khz = (int32_t)half_khz, pc.steps = (uint32_t)steps, pc.dwell_us = dwell_us;
	pc.sweeps = (uint32_t)sweeps, pc.mode = mode, pc.off_khz = (int32_t)off_khz;
	g.cw_rest_until_us = INT64_MAX;
	pc.pending = true;
	return 0;
}

static int cw_request(long off_khz, long ms)
{
	if (g.on) return -EBUSY;
	if (ms < 1 || ms > (long)CW_MAX_MS || off_khz < -CW_MAX_OFF_KHZ || off_khz > CW_MAX_OFF_KHZ) return -EINVAL;
	const long f = (long)g.mhz * 1000L + off_khz;
	if (f < CW_LO_KHZ || f > CW_HI_KHZ || (long)g.mhz * 1000L < CW_LO_KHZ || (long)g.mhz * 1000L > CW_HI_KHZ)
		return -ERANGE;
	if (g.cw_pending || pc.pending || esp_timer_get_time() < g.cw_rest_until_us) return -EAGAIN;
	g.cw_off_khz = (int32_t)off_khz;
	g.cw_ms = (uint32_t)ms;
	g.cw_rest_until_us = INT64_MAX; /* until the burst sets the real rest */
	g.cw_pending = true;
	return 0;
}

static void tx_loop(void)
{
	TickType_t next = xTaskGetTickCount();
	for (;;) {
		if (g.once) {
			g.once = false;
			const int rc = burst();
			P("tx once: rc %d, staging %lu us, session %lu us\n", rc, (unsigned long)g.stage_us,
			  (unsigned long)g.session_us);
			next = xTaskGetTickCount();
		}
		if (pc.pending) {
			pc.rc = pc_burst();
			pc.pending = false;
			next = xTaskGetTickCount();
			continue;
		}
		if (g.cw_pending) {
			g.cw_rc = cw_burst();
			g.cw_pending = false;
			next = xTaskGetTickCount();
			continue;
		}
		if (!g.on) {
			vTaskDelay(pdMS_TO_TICKS(1));
			next = xTaskGetTickCount();
			continue;
		}
		(void)burst();
		const TickType_t period = pdMS_TO_TICKS(g.period_ms) ? pdMS_TO_TICKS(g.period_ms) : 1;
		vTaskDelayUntil(&next, period);
	}
}

static void status(void)
{
	const uint32_t h = half_len(g.L);
	P("chirp_tx: %s, %lu MHz, power step %d of 17, amplitude %d of 511, period %lu ms%s\n",
	  g.on ? "TRANSMITTING" : "off", (unsigned long)g.mhz, g.gain, g.amp, (unsigned long)g.period_ms,
	  g.inv ? ", halves swapped" : "");
	P("  chirp: L %u (receive samples at 16 MS/s, %.3f ms a half), sweep %.2f MHz, %lu DAC samples a half\n", g.L,
	  g.L / RX_FS * 1e3, g.bw * RX_FS / 1e6, (unsigned long)h);
	P("  streamed: %lu banks of %u a burst (%.2f ms), hold %u\n", (unsigned long)stream_banks(h), UNIT,
	  stream_banks(h) * (UNIT + SEAM_SAMPLES) / (double)esp_sdr_tx_rate_hz(TX_RATE) * 1e3, g.hold);
	P("  bursts %lu, failures %lu, last rc %d, setup %lu us, TX session %lu us\n", (unsigned long)g.bursts,
	  (unsigned long)g.failures, g.last_rc, (unsigned long)g.stage_us, (unsigned long)g.session_us);
	if (g.st.banks)
		P("  last burst: %lu banks played, %lu fills, longest fill %lu us, least slack before a seam %lu us\n",
		  (unsigned long)g.st.banks, (unsigned long)g.st.chunks, (unsigned long)sdr_cycles_to_us(g.st.max_chunk),
		  (unsigned long)sdr_cycles_to_us(g.st.min_slack));
}

static int dec10(uint32_t v)
{
	return (int32_t)(v << 22) >> 22;
}

/* gentest: the generator's speed at each hold, and its words against stage()'s (pairs within three banks). */
static void gentest(void)
{
	size_t words;
	uint32_t *const b0 = esp_sdr_tx_loop_buf(0, &words);
	const uint32_t cps = sdr_cycles_per_sec() / esp_sdr_tx_rate_hz(TX_RATE);
	static const unsigned holds[3] = {1, 2, 4};
	if (g.amp != wlut_amp) wlut_build(g.amp);
	for (int i = 0; i < 3; i++) {
		gen_setup(g.L, g.bw, holds[i], g.inv);
		const uint32_t c0 = sdr_cycles32();
		fill(NULL, b0, 0, UNIT);
		const uint32_t c = sdr_cycles32() - c0;
		P("gentest: hold %u: %lu cycles for %u words, %.2f a word (the DAC takes one every %lu)\n", holds[i],
		  (unsigned long)c, UNIT, (double)c / UNIT, (unsigned long)cps);
	}
	gen_setup(g.L, g.bw, 1, g.inv);
	if (2U * gs.h > 3U * ESP_SDR_SAMPLES_MAX + 2U * SEAM_SAMPLES) {
		P("gentest: the comparison needs a pair within three banks (chirp L <= %u)\n",
		  (unsigned)((3U * ESP_SDR_SAMPLES_MAX) / 5U));
		return;
	}
	size_t counts[3];
	const int rc = stage(g.L, g.bw, g.amp, g.inv, counts);
	if (rc != 0) {
		P("gentest: stage %d\n", rc);
		return;
	}
	static uint32_t tmp[512];
	uint32_t s0 = 0, differ = 0, total = 0;
	int worst = 0;
	for (int b = 0; b < 3; b++) {
		const uint32_t *const bk = esp_sdr_tx_loop_buf(b, &words);
		for (uint32_t j = 0; j < counts[b]; j += 512U) {
			const uint32_t m = counts[b] - j < 512U ? counts[b] - j : 512U;
			fill(NULL, tmp, s0 + j, m);
			for (uint32_t k = 0; k < m; k++) {
				const int di = abs(dec10(tmp[k]) - dec10(bk[j + k]));
				const int dq = abs(dec10(tmp[k] >> 10) - dec10(bk[j + k] >> 10));
				if (di > worst) worst = di;
				if (dq > worst) worst = dq;
				differ += di != 0 || dq != 0;
				total++;
			}
		}
		s0 += (uint32_t)counts[b] + SEAM_SAMPLES;
	}
	P("gentest: against stage(): %lu of %lu words differ, by at most %d LSB (a table step is %.2f LSB at amplitude %d)\n",
	  (unsigned long)differ, (unsigned long)total, worst, 2.0 * M_PI * g.amp / LUT_N, g.amp);
}

/* ---- the external 433 MHz ASK module (GPIO 1 data, GPIO 2 enable) ----
 * ook carrier <ms> | ook sq <Hz> <ms> | ook off | ook enpol 0|1. Bursts are at most OOK_MAX_MS and the module then
 * rests nine times the burst length (10 % duty at most, the 433.05-434.79 MHz SRD rule), enforced here. */
#define OOK_DATA 1
#define OOK_EN   2
#define OOK_MAX_MS 2000U
static struct {
	bool init, on;
	int en_on; /* enable level that turns the module on */
	int64_t rest_until_us;
	esp_timer_handle_t off_timer;
} ook = {.en_on = 1};

static void ook_stop(void)
{
	(void)ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
	gpio_set_level(OOK_EN, !ook.en_on);
	ook.on = false;
}

static void ook_off_cb(void *arg)
{
	(void)arg;
	ook_stop();
}

static int ook_init(void)
{
	if (ook.init) return 0;
	/* Both pins driven at boot: a floating data pin would key the module at random. */
	const gpio_config_t c = {.pin_bit_mask = BIT64(OOK_EN) | BIT64(OOK_DATA), .mode = GPIO_MODE_OUTPUT};
	if (gpio_config(&c) != ESP_OK) return -EIO;
	gpio_set_level(OOK_DATA, 0);
	gpio_set_level(OOK_EN, !ook.en_on);
	const esp_timer_create_args_t ta = {.callback = ook_off_cb, .name = "ook_off"};
	if (esp_timer_create(&ta, &ook.off_timer) != ESP_OK) return -ENOMEM;
	ook.init = true;
	return 0;
}

/* hz 0 = carrier (data held high), else a 50 % square on the data pin. */
static int ook_start(uint32_t hz, uint32_t ms)
{
	if (ms == 0 || ms > OOK_MAX_MS || hz > 100000U) return -EINVAL;
	int rc = ook_init();
	if (rc) return rc;
	const int64_t now = esp_timer_get_time();
	if (ook.on || now < ook.rest_until_us) return -EBUSY;
	const ledc_timer_config_t tc = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
					.timer_num = LEDC_TIMER_0, .freq_hz = hz ? hz : 1000U, .clk_cfg = LEDC_AUTO_CLK};
	if (ledc_timer_config(&tc) != ESP_OK) return -EIO;
	const ledc_channel_config_t cc = {.gpio_num = OOK_DATA, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
					  .timer_sel = LEDC_TIMER_0, .duty = hz ? 512U : 1024U, .hpoint = 0};
	if (ledc_channel_config(&cc) != ESP_OK) return -EIO;
	gpio_set_level(OOK_EN, ook.en_on);
	ook.on = true;
	ook.rest_until_us = now + (int64_t)ms * 1000 * 10;
	(void)esp_timer_start_once(ook.off_timer, (uint64_t)ms * 1000U);
	return 0;
}

static void cmd_ook(char **w, int n)
{
	int rc;
	if (n == 2 && !strcmp(w[1], "off")) {
		if (ook.init) { (void)esp_timer_stop(ook.off_timer); ook_stop(); }
		P("ook off\n");
		return;
	}
	if (n == 3 && !strcmp(w[1], "enpol")) {
		ook.en_on = atoi(w[2]) != 0;
		if (ook.init && !ook.on) gpio_set_level(OOK_EN, !ook.en_on);
		P("ook: enable pin active %s\n", ook.en_on ? "high" : "low");
		return;
	}
	if (n == 3 && !strcmp(w[1], "carrier")) rc = ook_start(0, (uint32_t)atol(w[2]));
	else if (n == 4 && !strcmp(w[1], "sq")) rc = ook_start((uint32_t)atol(w[2]), (uint32_t)atol(w[3]));
	else { P("ook carrier <ms> | ook sq <Hz> <ms> | ook off | ook enpol 0|1 (bursts <= %u ms, 10%% duty)\n", OOK_MAX_MS); return; }
	if (rc == -EBUSY) {
		const int64_t left = ook.rest_until_us - esp_timer_get_time();
		P("ook: resting, %lld ms left\n", (long long)(left > 0 ? left / 1000 : 0));
	} else {
		P("ook %s: %d\n", w[1], rc);
	}
}

static bool run(char **w, int n)
{
	if (!strcmp(w[0], "ook")) {
		cmd_ook(w, n);
		return true;
	}
	if (!strcmp(w[0], "tx") && n == 2) {
		if (!strcmp(w[1], "on")) {
			g.on = true;
			P("tx on: one chirp pair every %lu ms at %lu MHz, power step %d\n", (unsigned long)g.period_ms,
			  (unsigned long)g.mhz, g.gain);
		} else if (!strcmp(w[1], "off")) {
			g.on = false;
			P("tx off\n");
		} else if (!strcmp(w[1], "once")) {
			g.once = true;
		} else {
			return false;
		}
	} else if (!strcmp(w[0], "cw") && n == 3) {
		const int rc = cw_request(atol(w[1]), atol(w[2]));
		if (rc == -EAGAIN) {
			const int64_t left = g.cw_rest_until_us - esp_timer_get_time();
			if (g.cw_pending || left > 3600000000LL) P("cw: busy, a burst is being sent\n");
			else P("cw: resting, %lld ms left\n", (long long)(left > 0 ? left / 1000 : 0));
		} else {
			P("cw %s kHz %s ms: %d%s\n", w[1], w[2], rc,
			  rc == -EBUSY ? " (chirp bursts are on: tx off first)" : rc == -ERANGE ? " (outside 2402-2480 MHz)" :
			  rc == -EINVAL ? " (offset +-8000 kHz, 1..1000 ms)" : "");
		}
	} else if (!strcmp(w[0], "pchirp") && n >= 5) {
		/* pchirp <half_span_kHz> <steps> <dwell_us> <sweeps> [mode 0|1|3|4] [offset_kHz] */
		const int rc = pc_request(atol(w[1]), atol(w[2]), strtod(w[3], NULL), atol(w[4]), n > 5 ? atoi(w[5]) : 3,
					  n > 6 ? atol(w[6]) : 0);
		if (rc == -EAGAIN) {
			const int64_t left = g.cw_rest_until_us - esp_timer_get_time();
			if (g.cw_pending || pc.pending || left > 3600000000LL) P("pchirp: busy, a burst is being sent\n");
			else P("pchirp: resting, %lld ms left\n", (long long)(left > 0 ? left / 1000 : 0));
		} else {
			P("pchirp +-%s kHz, %s steps of %s us, %s sweeps: %d%s\n", w[1], w[2], w[3], w[4], rc,
			  rc == -EBUSY ? " (chirp bursts are on: tx off first)" : rc == -ERANGE ? " (outside 2402-2480 MHz)" :
			  rc == -E2BIG ? " (over 1000 ms, mode 4 over 200 ms)" : rc == -EINVAL ? " (half span 0..12000 kHz, mode 0, 1, 3 or 4)" : "");
		}
	} else if (!strcmp(w[0], "pcloop") && n >= 2) { /* pcloop off | pcloop <reg> <hex> [<reg> <hex>]... */
		if (pc.pending) P("pcloop: busy\n");
		else if (!strcmp(w[1], "off")) pcl.n = 0, P("pcloop: off\n");
		else {
			int k = 0, bad = 0;
			for (int i = 1; i + 1 < n && k < 4; i += 2) {
				const int r = atoi(w[i]);
				if (r != 4 && r != 8 && r != 10 && r != 11) { bad = 1; break; }
				pcl.reg[k] = (uint8_t)r, pcl.val[k] = (uint8_t)strtol(w[i + 1], NULL, 16), k++;
			}
			if (bad || k == 0) pcl.n = 0, P("pcloop: only 0x62 regs 4, 8, 10, 11; off\n");
			else {
				pcl.n = k;
				P("pcloop:");
				for (int i = 0; i < k; i++) P(" 62:%u=%02x", pcl.reg[i], pcl.val[i]);
				P(" (pchirp sessions only)\n");
			}
		}
	} else if (!strcmp(w[0], "pcstat")) {
		const uint32_t cps = sdr_cycles_per_sec() / 1000000U;
		P("pchirp: %s, rc %d, W0 %06lx (readback at the end %06lx), %lu writes, write mean %.1f us max %.1f us, "
		  "%lu late by > 1 us (max %lu us), sweep %lu us, session %lu us\n",
		  pc.pending ? "sending" : "idle", pc.rc, (unsigned long)pc.w0, (unsigned long)pc.readback,
		  (unsigned long)pc.writes, pc.writes ? (double)pc.wr_sum_cyc / pc.writes / cps : 0.0,
		  (double)pc.wr_max_cyc / cps, (unsigned long)pc.late, (unsigned long)pc.late_max_us,
		  (unsigned long)pc.sweep_us, (unsigned long)g.session_us);
	} else if (!strcmp(w[0], "i2cfast")) {
		i2cfast(n > 1 ? (int)strtol(w[1], NULL, 16) : -1);
	} else if (!strcmp(w[0], "i2cdiag")) {
		i2cdiag();
	} else if (!strcmp(w[0], "cwstat")) {
		const int64_t left = g.cw_rest_until_us - esp_timer_get_time();
		P("cw: %s, last rc %d, last session %lu us, rest %lld ms\n", g.cw_pending ? "sending" : "idle", g.cw_rc,
		  (unsigned long)g.session_us, (long long)(g.cw_pending || left < 0 ? 0 : left / 1000));
	} else if (!strcmp(w[0], "freq") && n == 2) {
		const long m = atol(w[1]);
		const int rc = m > 0 ? esp_sdr_set_freq((uint32_t)m) : -EINVAL;
		if (rc == 0) g.mhz = (uint32_t)m;
		P("freq %ld: %d\n", m, rc);
	} else if (!strcmp(w[0], "gain") && n == 2) {
		const int v = atoi(w[1]);
		if (v < 0 || v > 17) P("gain: 0 (weakest) .. 17\n");
		else P("gain %d\n", g.gain = v);
	} else if (!strcmp(w[0], "amp") && n == 2) {
		const int v = atoi(w[1]);
		if (v < 1 || v > 511) P("amp: 1 .. 511\n");
		else P("amp %d\n", g.amp = v);
	} else if (!strcmp(w[0], "period") && n == 2) {
		const long v = atol(w[1]);
		if (v < 5 || v > 10000) P("period: 5 .. 10000 ms\n");
		else P("period %lu ms\n", (unsigned long)(g.period_ms = (uint32_t)v));
	} else if (!strcmp(w[0], "chirp") && n == 3) {
		const long L = atol(w[1]);
		const float bw = strtof(w[2], NULL);
		if (L < 64 || L > (long)L_MAX || bw <= 0.0f || bw > 1.0f)
			P("chirp: L 64 .. %u, bw 0 .. 1\n", L_MAX);
		else {
			g.L = (unsigned)L;
			g.bw = bw;
			status();
		}
	} else if (!strcmp(w[0], "hold") && n == 2) {
		const int v = atoi(w[1]);
		if (v != 1 && v != 2 && v != 4) P("hold: 1, 2 or 4\n");
		else P("hold %u\n", g.hold = (unsigned)v);
	} else if (!strcmp(w[0], "gentest")) {
		gentest();
	} else if (!strcmp(w[0], "inv") && n == 2) {
		P("inv %d\n", g.inv = atoi(w[1]) != 0);
	} else if (!strcmp(w[0], "status")) {
		status();
	} else {
		return false;
	}
	return true;
}

static int no_sim(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_none(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }

static void shell_task(void *arg)
{
	(void)arg;
	static const struct lab_shell shell = {build_stamp, no_sim, sim_none, sim_clear, run};
	lab_shell_run(&shell);
}

static void tx_task(void *arg)
{
	(void)arg;
	P("chirp_tx %s idf %s reset=%d\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	lut_init();
	if (ook_init() != 0) P("chirp_tx: 433 module pins not set up\n");
	int32_t ppb = 0;
	(void)board_xtal_load(&ppb);
	int rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_set_freq(g.mhz);
	if (rc != 0) P("chirp_tx: radio start failed (%d)\n", rc);
	P("chirp_tx: crystal %ld ppb; transmit is OFF until `tx on`\n"
	  "commands: tx on|off|once, freq <MHz>, gain <0..17>, amp <1..511>, period <ms>, chirp <L> <bw>, hold 1|2|4, inv 0|1, "
	  "gentest, status\n"
	  "  CW tone: cw <offset_kHz> <ms> (2402-2480 MHz, <= 1000 ms, then 9x rest), cwstat\n"
	  "  PLL-stepped chirp (CW I/Q, SDM word stepped): pchirp <half_span_kHz> <steps> <dwell_us> <sweeps> [mode 0|1|3|4] "
	  "[offset_kHz], pcstat\n"
		  "  433 MHz module (GPIO 1 data, GPIO 2 enable): ook carrier <ms> | ook sq <Hz> <ms> | ook off | ook enpol 0|1\n", (long)ppb);
	status();
	if (xTaskCreatePinnedToCore(pc_task, "pchirp", 4096, NULL, 10, &pc.task, 0) != pdPASS)
		P("chirp_tx: no memory for the pchirp task\n");
	if (xTaskCreatePinnedToCore(shell_task, "shell", 8192, NULL, 4, NULL, 0) != pdPASS)
		P("chirp_tx: no memory for the shell\n");
	tx_loop();
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(tx_task, "tx", 8192, NULL, 6, NULL, TX_CORE) != pdPASS)
		P("chirp_tx: no memory for the task\n");
}
