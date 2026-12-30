/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * chirp_corr: receive only. Live I/Q from the unlocked stream (esp_sdr_rx_stream: the dump engine rotating over three
 * banks, interrupts on) at 16 MS/s, packed to 8+8 bits and copied to PSRAM by GDMA, then an FFT cross-correlation of
 * up to 2^20 samples with an up/down chirp reference on one core (components/bigfft). The board has no transmitter here: `corr <snr>` adds a synthetic chirp pair to the live
 * capture at a chosen SNR, delay and frequency offset, to measure detection, delay and offset estimates.
 * Everything runs on the "corr" task, core 1; core 0 only runs the idle task.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_async_memcpy.h"
#include "esp_cache.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "esp_cpu.h"
#include "soc/gpio_reg.h"
#include "soc/rtc.h"
#include "soc/regi2c_bbpll.h"
#include "hal/clk_tree_ll.h"
#include "esp_private/regi2c_ctrl.h"
#include "esp_ipc_isr.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"
#include "soc/soc.h"

#include <esp_sdr/esp_sdr.h>

#include "bigfft.h"
#include "dec.h"
#include "freertos/idf_additions.h"
#include "board_xtal.h"
#include "lab_shell.h"
#include "sdr_os.h"

#define CORR_CORE 1
#define P sdr_console_printf
#define MHZ_CYC 240.0

static const char build_stamp[] = LTE_BUILD_STAMP;

/* Capture: 16 MS/s, samples stored as int16 I/Q << 4 (room to add a weak synthetic signal without losing it). */
static enum esp_sdr_rate RATE = ESP_SDR_RATE_16MSPS;
static double g_fs = 16e6; /* the capture rate: 16 MS/s, or 1 MS/s after the decimator (live) */
#define FS        g_fs
#define IQ_SHIFT  4 /* chirp_unpack8 shifts by 4 */
#define SEG_MAX   4

static struct {
	unsigned log2n;
	uint32_t *data;        /* 4 << log2n bytes, PSRAM */
	int8_t *ref;           /* 2 << log2n bytes, PSRAM */
	int8_t ref_exp[BF_SUB_MAX];
	bool ref_ok;
	unsigned ref_log2n;
	/* chirp: two halves of L samples (up, then down), sweep bw (fraction of fs) */
	unsigned L;
	float bw;
	uint32_t *seg;         /* copies of the input around probe lags (direct check) */
	bool raw;              /* data holds raw receive words, not I/Q << IQ_SHIFT */
	bool p8;               /* data holds packed int8 I/Q pairs (the DMA capture), 2 bytes a sample */
	double cap_call_us, cap_wait_us; /* the last DMA capture's longest sink call and DMA wait */
	bool synth;            /* corr/run on synthetic noise instead of a capture (pipeline check) */
	int32_t *dc;           /* 2 * BF_SUB_MAX: per row of the capture (N2 samples) sums of I and Q (PSRAM) */
	struct bigfft f;
} g = {.log2n = 20, .L = 8192, .bw = 0.5f};

/* Chirp half: phase 2 pi (-bw/2 t + bw t^2 / (2 L)), up = exp(+j ph), down = exp(-j ph). */
static void chirp_at(unsigned m, float *re, float *im)
{
	const unsigned t = m % g.L;
	const double ph = 2.0 * M_PI * ((double)g.bw * ((double)t * t / (2.0 * g.L) - 0.5 * t));
	*re = (float)cos(ph);
	*im = (float)(m < g.L ? sin(ph) : -sin(ph));
}

/* The reference weighs the down half 1/2: the stronger of the two peaks is the up chirp (-0.5 dB). */
#define REF_AMP 8000.0f
static void ref_word_at(unsigned m, int *re, int *im)
{
	float a, b;
	chirp_at(m, &a, &b);
	const float w = m < g.L ? REF_AMP : 0.5f * REF_AMP;
	*re = (int)lrintf(a * w);
	*im = (int)lrintf(b * w);
}

/* The buffers are allocated once for 2^20 and serve every smaller size (no PSRAM fragmentation). */
static bool alloc_for(unsigned log2n)
{
	if (g.data == NULL) {
		g.data = heap_caps_aligned_alloc(64, (size_t)4 << BF_LOG2N_MAX, MALLOC_CAP_SPIRAM);
		g.ref = heap_caps_aligned_alloc(64, (size_t)2 << BF_LOG2N_MAX, MALLOC_CAP_SPIRAM);
		g.seg = heap_caps_malloc((size_t)SEG_MAX * (2U * 16384U + 64U) * 4U, MALLOC_CAP_SPIRAM);
		g.dc = heap_caps_malloc(2U * BF_SUB_MAX * sizeof(int32_t), MALLOC_CAP_SPIRAM);
		if (g.data == NULL || g.ref == NULL || g.seg == NULL || g.dc == NULL) {
			P("alloc: no PSRAM for 2^%u (free %u)\n", BF_LOG2N_MAX,
			  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
			heap_caps_free(g.data);
			heap_caps_free(g.ref);
			heap_caps_free(g.seg);
			g.data = NULL;
			return false;
		}
		g.f.n = 0;
	}
	if (g.f.n != 0 && g.log2n == log2n) return true;
	g.ref_ok = false;
	if (bigfft_init(&g.f, log2n, g.data) != 0) {
		P("alloc: bigfft_init failed (internal free %u)\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
		g.f.n = 0;
		return false;
	}
	g.log2n = log2n;
	return true;
}

/* bigfft's work memory: the radio's three dump banks while no capture runs (g_blk columns per block, 32 or 16), or
 * bigfft's own heap buffers (0, 16 columns). The banks hold the radio: no esp_sdr call between begin and end. */
static unsigned g_blk = BF_B_MAX;

static bool work_begin(void)
{
	if (g_blk == 0U) {
		if (bigfft_own_work(&g.f) == 0) return true;
		P("work: no internal RAM for bigfft's own buffers (largest block %u)\n",
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
		return false;
	}
	void *m = esp_sdr_scratch_acquire();
	if (m == NULL) {
		P("work: the dump banks are busy\n");
		return false;
	}
	(void)bigfft_set_work(&g.f, m, bigfft_work_bytes(g_blk));
	return true;
}

static void work_end(void)
{
	(void)bigfft_set_work(&g.f, NULL, 0);
	if (g_blk != 0U) esp_sdr_scratch_release();
}

static void times_clear(void)
{
	memset(g.f.t, 0, sizeof(g.f.t));
}

static double pass_ms(int p)
{
	uint32_t s = 0;
	for (int i = 0; i < BF_T_N; i++) s += g.f.t[p][i];
	return s / (MHZ_CYC * 1000.0);
}

static void times_print(int passes)
{
	static const char *const name[BF_T_N] = {"load", "rotate", "fft", "post", "store"};
	for (int p = 0; p < passes; p++) {
		P("  pass %d %7.1f ms:", p + 1, pass_ms(p));
		for (int i = 0; i < BF_T_N; i++)
			if (g.f.t[p][i]) P(" %s %.1f", name[i], g.f.t[p][i] / (MHZ_CYC * 1000.0));
		P("\n");
	}
}

/* ---- stream ---- */

struct sink {
	uint32_t *dst;
	uint32_t pos;
	uint32_t acc;
};

/* Diagnosis sinks: read only, and a raw copy without the conversion. */
static int IRAM_ATTR sink_read(void *user, const uint32_t *w, size_t n)
{
	struct sink *s = user;
	uint32_t a = s->acc;
	for (size_t i = 0; i < n; i++) a += w[i];
	s->acc = a;
	s->pos += n;
	return 0;
}

static int IRAM_ATTR sink_raw(void *user, const uint32_t *w, size_t n)
{
	struct sink *s = user;
	memcpy(s->dst + s->pos, w, n * 4U);
	s->pos += n;
	return 0;
}

static int IRAM_ATTR sink_fn(void *user, const uint32_t *w, size_t n)
{
	struct sink *s = user;
	uint32_t *d = s->dst + s->pos;
	for (size_t i = 0; i < n; i++) {
		const uint32_t v = w[i];
		const int32_t ii = (int32_t)(v << 12) >> 22, qq = (int32_t)(v << 22) >> 22;
		d[i] = (uint32_t)(uint16_t)(ii << IQ_SHIFT) | ((uint32_t)(qq << IQ_SHIFT) << 16);
	}
	s->pos += n;
	return 0;
}

/* DMA sink (the default). Raw words at 16 MS/s are 64 MB/s, past both a GDMA copy to PSRAM (~62 MB/s measured) and
 * a CPU copy (~48 MB/s, the cache reads each line before writing it), so each sample is packed to 16 bits first:
 * Q and I saturated to int8 (Q low byte), full resolution for |x| < 128. The packing (pack8.S, PIE) is done in place
 * in the stream's bank (ours until fn returns for the next bank), then GDMA copies it past the data cache in whole
 * 64-byte lines. The destination is kept in phase with the ring (the bank address of sample k is 128-byte aligned
 * exactly when k is a multiple of 32: banks are 64 KiB aligned and the ring is gapless across them), so only the
 * line a run starts or ends inside goes through a staging line. A call into a new bank first waits for every copy
 * issued before it. */
#define DMA_PIECE 16384U /* samples packed per copy: a whole run (each esp_async_memcpy call costs ~70 us) */
#define CAP_SENTINEL 0xa5a0055aU
#define DMA_QMAX  16U
#define STAGE_N   8U
static async_memcpy_handle_t g_mcp;
static uint16_t g_stage[STAGE_N][32] __attribute__((aligned(64)));
static const uint32_t g_pack_consts[16] __attribute__((aligned(16))) = {
	0xffff0000U, 0xffff0000U, 0xffff0000U, 0xffff0000U,
	0x00010001U, 0x00010001U, 0x00010001U, 0x00010001U,
	0xff80ff80U, 0xff80ff80U, 0xff80ff80U, 0xff80ff80U,
	0x007f007fU, 0x007f007fU, 0x007f007fU, 0x007f007fU,
};
void chirp_pack8(const uint32_t *in, uint32_t *out, uint32_t groups, const uint32_t consts[16]);

struct dsink {
	uint16_t *dst;
	uint32_t pos, n;
	bool aligned;
	int err;
	uintptr_t bank;
	unsigned stage;
	uint32_t q[DMA_QMAX];
	volatile uint32_t qhead, qtail; /* issued, completed */
	volatile uint32_t queued;       /* samples not yet copied */
	uint32_t max_queued, bank_waits, wait_cyc, call_cyc, calls;
	esp_err_t dma_err;
};

static bool IRAM_ATTR dma_done(async_memcpy_handle_t h, async_memcpy_event_t *e, void *arg)
{
	(void)h;
	(void)e;
	struct dsink *s = arg;
	s->queued -= s->q[s->qtail % DMA_QMAX];
	s->qtail++;
	return false;
}

/* One copy of cnt packed samples (a multiple of 32) to sample at of the destination (64-byte aligned). */
static void IRAM_ATTR dma_issue(struct dsink *s, const void *src, uint32_t at, uint32_t cnt)
{
	while (s->qhead - s->qtail >= DMA_QMAX - 1U) {
	}
	const unsigned key = sdr_irq_mask();
	s->q[s->qhead % DMA_QMAX] = cnt;
	s->qhead++;
	s->queued += cnt;
	if (s->queued > s->max_queued) s->max_queued = s->queued;
	sdr_irq_restore(key);
	esp_err_t r;
	while ((r = esp_async_memcpy(g_mcp, s->dst + at, (void *)src, cnt * 2U, dma_done, s)) == ESP_ERR_INVALID_STATE) {
	}
	if (r != ESP_OK) {
		s->err = -EIO;
		s->dma_err = r;
	}
}

/* The reference for pack8.S: one raw word to a packed sample. */
static inline uint16_t pack1(uint32_t v)
{
	int32_t q = (int32_t)(v << 22) >> 22, i = (int32_t)(v << 12) >> 22;
	q = q < -128 ? -128 : q > 127 ? 127 : q;
	i = i < -128 ? -128 : i > 127 ? 127 : i;
	return (uint16_t)(((uint32_t)q & 0xffU) | (((uint32_t)i & 0xffU) << 8));
}

/* pack8.S against pack1 on random words (all bits random, so the saturation and the junk bits are covered), in
 * place as the sink uses it. Returns the mismatches. */
static uint32_t pack_selftest(void)
{
	static uint32_t buf[256] __attribute__((aligned(16)));
	uint32_t ref[256], bad = 0, x = 12345;
	for (int i = 0; i < 256; i++) {
		x = x * 1664525U + 1013904223U;
		buf[i] = i < 128 ? x : (x & 0xfff00000U) | ((x >> 8) & 0x0f) | (((x >> 12) & 0x0f) << 10) |
				       ((x & 0x10) ? 0x3f0U | (0x3f0U << 10) : 0U); /* small values, both signs */
		ref[i] = pack1(buf[i]);
	}
	chirp_pack8(buf, buf, 256 / 8, g_pack_consts);
	const uint16_t *o = (const uint16_t *)buf;
	for (int i = 0; i < 256; i++) {
		if (o[i] != ref[i]) {
			if (bad < 4) P("pack8: sample %d: got %04x want %04x\n", i, o[i], (unsigned)ref[i]);
			bad++;
		}
	}
	return bad;
}

/* Unpacking a capture (pack8.S): row sums, then packed samples to bigfft words (I << 4 - di, Q << 4 - dq). */
void chirp_rowsum8(const uint16_t *pk, uint32_t n16, const uint32_t masks[8], int32_t sums[2]);
void chirp_unpack8(uint32_t *dst_last, const uint16_t *src_last, uint32_t n16, const uint32_t k[8]);
static const uint32_t g_sum_masks[8] __attribute__((aligned(16))) = {
	0x01000100U, 0x01000100U, 0x01000100U, 0x01000100U, 0x00010001U, 0x00010001U, 0x00010001U, 0x00010001U,
};

static inline uint32_t unpack1(uint16_t v, int32_t di, int32_t dq)
{
	return bf_word((int32_t)(int8_t)(v >> 8) * 16 - di, (int32_t)(int8_t)v * 16 - dq);
}

/* chirp_rowsum8 / chirp_unpack8 against C, in place as to_iq() uses them. Returns the mismatches. */
static uint32_t unpack_selftest(void)
{
	static uint32_t buf[128] __attribute__((aligned(16)));
	static uint32_t k[8] __attribute__((aligned(16)));
	uint16_t pk[128];
	uint32_t bad = 0, x = 777;
	int32_t si = 0, sq = 0, sums[2];
	for (int i = 0; i < 128; i++) {
		x = x * 1664525U + 1013904223U;
		pk[i] = (uint16_t)(x >> 9);
		si += (int8_t)(pk[i] >> 8);
		sq += (int8_t)pk[i];
	}
	memcpy(buf, pk, sizeof pk);
	chirp_rowsum8((const uint16_t *)buf, 128 / 8, g_sum_masks, sums);
	if (sums[0] != si || sums[1] != sq) {
		P("unpack: sums %ld %ld want %ld %ld\n", (long)sums[0], (long)sums[1], (long)si, (long)sq);
		bad++;
	}
	const int32_t di = -37, dq = 1001;
	for (int i = 0; i < 4; i++) k[i] = 0x00010001U, k[4 + i] = (uint32_t)(uint16_t)di | ((uint32_t)(uint16_t)dq << 16);
	chirp_unpack8(buf + 128 - 4, (const uint16_t *)buf + 128 - 8, 128 / 8, k);
	for (int i = 0; i < 128; i++) {
		const uint32_t want = unpack1(pk[i], di, dq);
		if (buf[i] != want) {
			if (bad < 4) P("unpack: sample %d: got %08lx want %08lx\n", i, (unsigned long)buf[i], (unsigned long)want);
			bad++;
		}
	}
	return bad;
}

/* Mid-capture hook (lostep): sink_dma calls fn(i) once its position passes at[i] (task context, caches on). */
static struct {
	int n, done;
	uint32_t at[2], pos[2];
	void (*fn)(int i);
} g_hook;

/* lf: the LO stepper on core 0 starts at the sink's first call (the stream set up, its I2C writes done) and stops
 * LF_STOP samples before the capture's end (before the stream's own teardown). */
#define LF_STOP 32768U
static struct {
	volatile int armed, go, stop;
} g_lfs;

static int IRAM_ATTR sink_dma(void *user, const uint32_t *w, size_t count)
{
	struct dsink *s = user;
	const uint32_t c0 = bf_cycles();
	uint32_t n = (uint32_t)count;
	if (!s->aligned) { /* start where the bank address is 128-byte aligned: pos and the ring in phase */
		const uint32_t k = ((128U - ((uintptr_t)w & 127U)) & 127U) / 4U;
		if (k >= n) return 0;
		w += k;
		n -= k;
		s->aligned = true;
	}
	const uintptr_t bank = (uintptr_t)w & ~(uintptr_t)0xffffU;
	if (bank != s->bank) {
		if (s->qtail != s->qhead) s->bank_waits++;
		while (s->qtail != s->qhead) {
		}
		s->bank = bank;
	}
	{
		const uint32_t dw = bf_cycles() - c0;
		if (dw > s->wait_cyc) s->wait_cyc = dw;
	}
	s->calls++;
	if (n > s->n - s->pos) n = s->n - s->pos;
	while (n != 0U) {
		const uint32_t off = s->pos & 31U;
		if (off != 0U || n < 32U) { /* part of a line: into the staging line, sent once it is whole */
			const uint32_t c = 32U - off < n ? 32U - off : n;
			for (uint32_t i = 0; i < c; i++) g_stage[s->stage][off + i] = pack1(w[i]);
			s->pos += c;
			w += c;
			n -= c;
			if ((s->pos & 31U) == 0U) {
				dma_issue(s, g_stage[s->stage], s->pos - 32U, 32U);
				s->stage = (s->stage + 1U) % STAGE_N;
			}
		} else { /* whole lines: w is 128-byte aligned here */
			uint32_t c = n & ~31U;
			if (c > DMA_PIECE) c = DMA_PIECE;
			chirp_pack8(w, (uint32_t *)w, c / 8U, g_pack_consts);
			dma_issue(s, w, s->pos, c);
			s->pos += c;
			w += c;
			n -= c;
		}
	}
	{
		const uint32_t dc = bf_cycles() - c0;
		if (dc > s->call_cyc) s->call_cyc = dc;
	}
	if (g_lfs.armed) {
		g_lfs.go = 1;
		if (s->pos + LF_STOP >= s->n) g_lfs.stop = 1;
	}
	while (g_hook.done < g_hook.n && s->pos >= g_hook.at[g_hook.done]) {
		g_hook.pos[g_hook.done] = s->pos;
		g_hook.fn(g_hook.done);
		g_hook.done++;
	}
	return s->pos >= s->n;
}

static int capture_dma(struct esp_sdr_rx_stream_stats *st, uint32_t *max_queued)
{
	static struct dsink s;
	const uint32_t n = 1UL << g.log2n;
	if (g_mcp == NULL) {
		async_memcpy_config_t cfg = ASYNC_MEMCPY_DEFAULT_CONFIG();
		cfg.backlog = DMA_QMAX;
		cfg.dma_burst_size = 64;
		esp_err_t e = esp_async_memcpy_install_gdma_ahb(&cfg, &g_mcp);
		if (e != ESP_OK) {
			P("capture: async memcpy install failed (%d)\n", e);
			return -EIO;
		}
	}
	/* Sentinels (checked afterwards), then: dirty lines of the buffer (FFT passes, sentinels) must not land on top
	 * of the DMA's data later. */
	for (uint32_t i = 0; i < n / 2U; i += 512U) g.data[i] = CAP_SENTINEL; /* one per 1024 samples */
	const esp_err_t e1 = esp_cache_msync(g.data, (size_t)n * 2U,
					     ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
	if (e1 != ESP_OK) P("capture: msync C2M %d\n", e1);
	memset(&s, 0, sizeof(s));
	s.dst = (uint16_t *)g.data;
	s.n = n;
	int rc = esp_sdr_rx_stream(RATE, 1024, n + 64U, sink_dma, &s, st);
	const uint32_t t0 = bf_cycles();
	while (s.qtail != s.qhead && bf_cycles() - t0 < 240000000U) {
	}
	const esp_err_t e2 = esp_cache_msync(g.data, (size_t)n * 2U, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
	if (e2 != ESP_OK) P("capture: msync M2C %d\n", e2);
	if (rc == -ECANCELED && s.pos == n) rc = 0;
	if (rc == 0 && s.qtail != s.qhead) rc = -ETIMEDOUT;
	if (s.err) P("capture: sink err %d, dma err 0x%x, issued %lu completed %lu, pos %lu\n", s.err, s.dma_err,
		     (unsigned long)s.qhead, (unsigned long)s.qtail, (unsigned long)s.pos);
	if (rc == 0 && s.err) rc = s.err;
	if (rc == 0) { /* every sentinel must be gone: the DMA wrote the whole buffer */
		uint32_t left = 0;
		for (uint32_t i = 0; i < n / 2U; i += 512U) left += g.data[i] == CAP_SENTINEL;
		if (left) {
			P("capture: %lu of %lu sentinels left (the DMA's data did not land)\n", (unsigned long)left,
			  (unsigned long)(n / 1024U));
			rc = -EIO;
		}
	}
	if (max_queued) *max_queued = s.max_queued;
	g.cap_call_us = s.call_cyc / MHZ_CYC;
	g.cap_wait_us = s.wait_cyc / MHZ_CYC;
	g.raw = false;
	g.p8 = true;
	st->samples = s.pos;
	return rc;
}

static int capture_mode(struct esp_sdr_rx_stream_stats *st, int mode)
{
	struct sink s = {g.data, 0, 0};
	const uint32_t n = 1UL << g.log2n;
	if (mode == 3) return capture_dma(st, NULL);
	const esp_sdr_rx_stream_fn_t fn = mode == 1 ? sink_read : mode == 2 ? sink_raw : sink_fn;
	g.p8 = false, g.raw = mode == 2;
	return esp_sdr_rx_stream(RATE, 1024, n, fn, &s, st);
}

static int capture(struct esp_sdr_rx_stream_stats *st)
{
	return capture_dma(st, NULL);
}

/* Sample i as input LSB, whichever format data holds. */
static inline void sample_at(uint32_t i, int32_t *re, int32_t *im)
{
	if (g.p8) {
		const uint16_t v = ((const uint16_t *)g.data)[i];
		*re = (int8_t)(v >> 8);
		*im = (int8_t)(v & 0xffU);
		return;
	}
	const uint32_t v = g.data[i];
	if (g.raw) {
		*re = (int32_t)(v << 12) >> 22;
		*im = (int32_t)(v << 22) >> 22;
	} else {
		*re = bf_re(v) >> IQ_SHIFT;
		*im = bf_im(v) >> IQ_SHIFT;
	}
}

/* Raw words or packed samples to I/Q << IQ_SHIFT in place, minus each row's mean (as pass 1 does with raw input):
 * before adding a synthetic signal, and before the transform of a packed capture (pass 1 writes its 4-byte words
 * over the packed input). Packed (pack8.S kernels): rows from the last, each from its end, so every store goes over
 * packed samples already read. */
static uint32_t to_iq(void)
{
	if (!g.raw && !g.p8) return 0;
	const uint32_t c0 = bf_cycles();
	const uint32_t n = 1UL << g.log2n;
	const unsigned lr = g.f.log2n2;
	const uint32_t n2 = 1UL << lr;
	static uint32_t k[8] __attribute__((aligned(16)));
	for (int i = 0; i < 4; i++) k[i] = 0x00010001U;
	for (uint32_t r = n >> lr; r-- != 0U;) {
		uint32_t *const d = g.data;
		const uint16_t *const pk = (const uint16_t *)d + (size_t)r * n2;
		if (g.p8) /* the row's sums first (2 KiB, still cached for the expansion) */
			chirp_rowsum8(pk, n2 / 8U, g_sum_masks, &g.dc[2 * r]);
		const int32_t di = (g.dc[2 * r] * (1 << IQ_SHIFT) + (1 << (lr - 1))) >> lr;
		const int32_t dq = (g.dc[2 * r + 1] * (1 << IQ_SHIFT) + (1 << (lr - 1))) >> lr;
		if (g.p8) {
			for (int i = 0; i < 4; i++) k[4 + i] = (uint32_t)(uint16_t)di | ((uint32_t)(uint16_t)dq << 16);
			chirp_unpack8(d + (size_t)(r + 1U) * n2 - 4U, pk + n2 - 8U, n2 / 8U, k);
		} else {
			for (uint32_t i = r * n2; i < r * n2 + n2; i++) {
				const uint32_t v = d[i];
				const int32_t a = (int32_t)(v << 12) >> 22, b = (int32_t)(v << 22) >> 22;
				d[i] = bf_word(a * (1 << IQ_SHIFT) - di, b * (1 << IQ_SHIFT) - dq);
			}
		}
	}
	g.p8 = false, g.raw = false;
	return bf_cycles() - c0;
}

/* Mean power and DC of the capture (input units, before the << IQ_SHIFT). */
static void capture_stats(double *pwr, double *dc_re, double *dc_im)
{
	const uint32_t n = 1UL << g.log2n;
	int64_t sr = 0, si = 0;
	uint64_t sp = 0;
	for (uint32_t i = 0; i < n; i++) {
		int32_t a, b;
		sample_at(i, &a, &b);
		sr += a;
		si += b;
		sp += (uint64_t)(a * a + b * b);
	}
	*dc_re = (double)sr / n;
	*dc_im = (double)si / n;
	*pwr = (double)sp / n - (*dc_re * *dc_re + *dc_im * *dc_im);
}

static void print_stream(const char *what, int rc, const struct esp_sdr_rx_stream_stats *st)
{
	const double ms = st->cycles / (MHZ_CYC * 1000.0);
	P("%s: rc %d, %lu samples in %.2f ms (%.2f MS/s), %lu bank switches, latest %lu late, least slack %lu, "
	  "overruns %lu\n", what, rc, (unsigned long)st->samples, ms, st->samples / (ms * 1000.0), (unsigned long)st->polls,
	  (unsigned long)st->max_lag, (unsigned long)st->min_slack, (unsigned long)st->overruns);
}

static void cmd_stream(unsigned log2n, int reps, int mode)
{
	if (!alloc_for(log2n)) return;
	int ok = 0;
	uint32_t worst = 0;
	for (int r = 0; r < reps; r++) {
		struct esp_sdr_rx_stream_stats st;
		uint32_t mq = 0;
		const int rc = mode == 3 ? capture_dma(&st, &mq) : capture_mode(&st, mode);
		if (mode == 3 && (r == 0 || rc != 0))
			P("  sink: dma queue max %lu samples, longest call %.0f us, longest DMA wait %.0f us\n",
			  (unsigned long)mq, g.cap_call_us, g.cap_wait_us);
		if (rc == 0) ok++;
		if (st.max_lag > worst) worst = st.max_lag;
		if (r == 0 || rc != 0) print_stream("stream", rc, &st);
	}
	P("stream: rms per 1024-sample block from the start:");
	for (unsigned k = 0; k < 24; k++) {
		double e = 0;
		for (uint32_t i = k * 1024U; i < (k + 1U) * 1024U; i++) {
			int32_t a, b;
			sample_at(i, &a, &b);
			e += (double)a * a + (double)b * b;
		}
		P(" %.0f", sqrt(e / 1024));
	}
	P("\n");
	double p, dr, di;
	capture_stats(&p, &dr, &di);
	P("stream: %d/%d gapless captures of 2^%u, latest switch %lu late; last: power %.1f (rms %.1f LSB), DC %.2f%+.2fj\n", ok,
	  reps, log2n, (unsigned long)worst, p, sqrt(p), dr, di);
}

/* ---- FFT checks and benchmarks ---- */

static uint32_t lcg;
static int rnd(int amp)
{
	lcg = lcg * 1664525U + 1013904223U;
	return (int)((lcg >> 8) % (2U * (unsigned)amp + 1U)) - amp;
}

/* Test input: a tone on bin k0 + uniform noise, regenerated from the seed for the direct DFT. */
static uint32_t test_word(uint32_t i, uint32_t k0, int tone, int noise)
{
	float c, s;
	bigfft_twiddle(&g.f, (uint32_t)((uint64_t)i * k0), &c, &s); /* exp(-j...) */
	return bf_word((int)lrintf(tone * c) + rnd(noise), (int)lrintf(-tone * s) + rnd(noise));
}

static void fill_test(uint32_t k0, int tone, int noise)
{
	const uint32_t n = 1UL << g.log2n;
	lcg = 1;
	g.p8 = false, g.raw = false;
	for (uint32_t i = 0; i < n; i++) g.data[i] = test_word(i, k0, tone, noise);
}

/* Direct DFT of the test input at bin k (double accumulators). */
static void direct_bin(uint32_t k, uint32_t k0, int tone, int noise, double *re, double *im)
{
	const uint32_t n = 1UL << g.log2n;
	double ar = 0, ai = 0;
	lcg = 1;
	for (uint32_t i = 0; i < n; i++) {
		const uint32_t w = test_word(i, k0, tone, noise);
		float c, s;
		bigfft_twiddle(&g.f, (uint32_t)((uint64_t)i * k), &c, &s);
		const double xr = bf_re(w), xi = bf_im(w);
		ar += xr * c - xi * s;
		ai += xr * s + xi * c;
	}
	*re = ar;
	*im = ai;
}

static void cmd_check(unsigned log2n)
{
	if (!alloc_for(log2n)) return;
	const uint32_t n = 1UL << log2n, k0 = n / 7 + 3;
	const int tone = 4000, noise = 500;
	fill_test(k0, tone, noise);
	double et = 0;
	for (uint32_t i = 0; i < n; i++) et += (double)bf_re(g.data[i]) * bf_re(g.data[i]) +
					     (double)bf_im(g.data[i]) * bf_im(g.data[i]);
	if (!work_begin()) return;
	times_clear();
	const uint32_t t0 = bf_cycles();
	bigfft_forward(&g.f);
	const uint32_t t1 = bf_cycles();
	work_end();
	g.ref_ok = false;
	const double ef = bigfft_spectrum_energy(&g.f);
	P("check 2^%u: forward %.1f ms; Parseval sum|X|^2 / (N sum|x|^2) = %.5f\n", log2n, (t1 - t0) / (MHZ_CYC * 1000.0),
	  ef / ((double)n * et));
	times_print(2);
	const double rms = sqrt(ef / n);
	const uint32_t bins[] = {k0, k0 + 1, 12345 % n, n - 1, n / 2 + 77};
	double worst = 0;
	for (unsigned b = 0; b < sizeof bins / sizeof bins[0]; b++) {
		double fr, fi, dr, di;
		bigfft_spectrum_at(&g.f, bins[b], &fr, &fi);
		direct_bin(bins[b], k0, tone, noise, &dr, &di);
		const double e = hypot(fr - dr, fi - di) / fmax(rms, hypot(dr, di));
		if (e > worst) worst = e;
		P("  X[%lu] = %.4e%+.4ej, direct %.4e%+.4ej, error %.4f (of max(|X|, rms X))\n", (unsigned long)bins[b], fr, fi, dr,
		  di, e);
	}
	/* Tone: the largest bin other than k0, relative to the tone. */
	double tr, ti;
	bigfft_spectrum_at(&g.f, k0, &tr, &ti);
	P("check: tone bin %.1f dB above rms(X); worst relative bin error %.1f dB -> %s\n",
	  20 * log10(hypot(tr, ti) / rms), 20 * log10(worst + 1e-12), worst < 0.05 ? "PASS" : "FAIL");
}

static void cmd_bench(unsigned log2n)
{
	if (!alloc_for(log2n)) return;
	fill_test(1001, 2000, 2000);
	if (!work_begin()) return;
	times_clear();
	const uint32_t t0 = bf_cycles();
	bigfft_forward(&g.f);
	const uint32_t t1 = bf_cycles();
	work_end();
	g.ref_ok = false;
	const double ms = (t1 - t0) / (MHZ_CYC * 1000.0);
	P("bench 2^%u forward (cache-aware): %.1f ms = %.2f Msamples/s; 5 N log2 N / t = %.1f Mflop/s\n", log2n, ms,
	  (1UL << log2n) / (ms * 1000.0), 5.0 * (1UL << log2n) * log2n / (ms * 1000.0));
	times_print(2);
}

/* esp-dsp's own radix-2 kernel over the whole PSRAM array: the cache-unaware comparison (output bit-reversed). */
static void cmd_flat(unsigned log2n)
{
	if (!alloc_for(log2n)) return;
	const uint32_t n = 1UL << log2n, k0 = n / 7 + 3;
	int16_t *w = (int16_t *)g.ref; /* 2N bytes, the reference buffer */
	g.ref_ok = false;
	bigfft_flat_table(w, n);
	fill_test(k0, 4000, 500);
	const uint32_t t0 = bf_cycles();
	bigfft_flat_fft(g.data, n, w);
	const uint32_t t1 = bf_cycles();
	const double ms = (t1 - t0) / (MHZ_CYC * 1000.0);
	unsigned bits = g.log2n;
	uint32_t r = 0;
	for (unsigned i = 0; i < bits; i++) r |= ((k0 >> i) & 1U) << (bits - 1 - i);
	const uint32_t v = g.data[r];
	P("flat 2^%u (esp-dsp dsps_fft2r_sc16_aes3 on PSRAM, no bit reversal): %.1f ms = %.2f Msamples/s; tone bin "
	  "%d%+dj (expect ~%d)\n", log2n, ms, n / (ms * 1000.0), bf_re(v), bf_im(v), 4000);
}

/* ---- correlation ---- */

static int ref_build(void)
{
	const uint32_t n = 1UL << g.log2n;
	if (g.ref_ok && g.ref_log2n == g.log2n) return 0;
	if (2U * g.L > n / 2U) {
		P("ref: 2 L = %u is more than N/2\n", 2U * g.L);
		return -1;
	}
	memset(g.data, 0, (size_t)n * 4U);
	g.p8 = false, g.raw = false;
	g.f.raw10 = 0;
	for (unsigned m = 0; m < 2U * g.L; m++) {
		int a, b;
		ref_word_at(m, &a, &b);
		g.data[m] = bf_word(a, b);
	}
	if (!work_begin()) return -1;
	times_clear();
	const uint32_t t0 = bf_cycles();
	bigfft_corr_ref(&g.f, g.ref, g.ref_exp);
	work_end();
	P("ref: 2^%u spectrum of up+down chirp, L %u + %u samples (%.3f ms each), sweep %.2f MHz, built in %.1f ms\n",
	  g.log2n, g.L, g.L, g.L / FS * 1e3, g.bw * FS / 1e6, (bf_cycles() - t0) / (MHZ_CYC * 1000.0));
	g.ref_ok = true;
	g.ref_log2n = g.log2n;
	return 0;
}

/* Add the chirp pair (equal halves) at delay with a frequency offset, amplitude a (input LSB). */
static void inject(uint32_t delay, double a, double df_hz)
{
	const uint32_t n = 1UL << g.log2n;
	const double nu = df_hz / FS, amp = a * (1 << IQ_SHIFT);
	/* the phase in cycles, reduced in double, then float sin/cos (soft-double trig took ~1 s a call) */
	for (unsigned m = 0; m < 2U * g.L; m++) {
		const unsigned t = m % g.L;
		const double cyc = (double)g.bw * ((double)t * t / (2.0 * g.L) - 0.5 * t);
		double ph = (m < g.L ? cyc : -cyc) + nu * m; /* the down chirp is the up one conjugated */
		ph -= floor(ph);
		const float pf = (float)(2.0 * M_PI) * (float)ph;
		const uint32_t i = (delay + m) & (n - 1U);
		const double re = amp * cosf(pf), im = amp * sinf(pf);
		const int32_t xr = bf_re(g.data[i]) + (int32_t)lrint(re), xi = bf_im(g.data[i]) + (int32_t)lrint(im);
		g.data[i] = bf_word(xr > 32767 ? 32767 : xr < -32768 ? -32768 : xr,
				    xi > 32767 ? 32767 : xi < -32768 ? -32768 : xi);
	}
}

/* Direct correlation at lag t from a saved copy seg (seg[0] is sample `base`): sum x[t + m] conj(r[m]). */
static void direct_corr(const uint32_t *seg, uint32_t base, uint32_t t, double *re, double *im)
{
	int64_t ar = 0, ai = 0;
	const uint32_t *x = seg + (t - base);
	for (unsigned m = 0; m < 2U * g.L; m++) {
		int rr, ri;
		ref_word_at(m, &rr, &ri);
		const int32_t xr = bf_re(x[m]), xi = bf_im(x[m]);
		ar += (int64_t)xr * rr + (int64_t)xi * ri;
		ai += (int64_t)xi * rr - (int64_t)xr * ri;
	}
	*re = (double)ar;
	*im = (double)ai;
}

struct corr_out {
	double pmr_db, peak2_db, tau0, df_hz, proc_ms, cap_ms, noise_pwr, unpack_ms;
	uint32_t up, down;
	bool found, pair;
	int rc;
};

/* Peaks to a detection (corr_once, live): the strongest is the up chirp; the down peak is the second if it is within
 * the offset range and at least 12 dB over the mean. */
static void find_pair(const struct bf_result *rp, struct corr_out *o)
{
	const uint32_t n = 1UL << g.log2n;
	const double mean = rp->sum_mag2 / n;
	o->pmr_db = 10 * log10(rp->peak[0].mag2 / mean);
	o->peak2_db = rp->npeaks > 1 ? 10 * log10(rp->peak[1].mag2 / mean) : 0;
	o->found = o->pmr_db > 18.0;
	o->up = rp->peak[0].index;
	/* The down peak: the second one if it is within the offset range (|df| < bw fs / 4) and >= 3 dB weaker. */
	const double mu = g.bw / g.L; /* cycles / sample^2 */
	const uint32_t max_sep = (uint32_t)(g.bw / 4.0 / mu * 2.0) + 2U;
	if (o->found && rp->npeaks > 1) {
		const uint32_t a = rp->peak[0].index, b = rp->peak[1].index;
		const int32_t d = (int32_t)(((b - a + n / 2U) & (n - 1U)) - n / 2U);
		if ((uint32_t)abs(d) <= max_sep && o->peak2_db > 12.0) {
			o->pair = true;
			o->down = b;
			o->tau0 = a + d / 2.0;
			o->df_hz = mu * d / 2.0 * FS; /* nu = mu (t_down - t_up) / 2 */
		}
	}
	if (o->found && !o->pair) {
		o->tau0 = o->up;
		o->df_hz = 0;
	}
}

/* One capture + correlation. snr_db < -90: no injection. Probes (direct check) around the injected delay. */
static void corr_once(double snr_db, uint32_t delay, double df_hz, bool verbose, struct corr_out *o)
{
	const uint32_t n = 1UL << g.log2n;
	struct esp_sdr_rx_stream_stats st;
	memset(o, 0, sizeof(*o));
	if (g.synth) { /* uniform noise, +-12 LSB, as raw words */
		memset(&st, 0, sizeof(st));
		for (uint32_t i = 0; i < n; i++) {
			lcg = lcg * 1664525U + 1013904223U;
			const int32_t a = (int32_t)((lcg >> 8) % 25U) - 12, b = (int32_t)((lcg >> 18) % 25U) - 12;
			g.data[i] = ((uint32_t)(a & 0x3ff) << 10) | (uint32_t)(b & 0x3ff);
		}
		g.p8 = false, g.raw = true;
		memset(g.dc, 0, 2U * BF_SUB_MAX * sizeof(g.dc[0]));
		st.cycles = 1;
		st.samples = n;
	} else {
		o->rc = capture(&st);
	}
	o->cap_ms = st.cycles / (MHZ_CYC * 1000.0);
	if (o->rc != 0) {
		print_stream("corr: capture", o->rc, &st);
		return;
	}
	double dr, di;
	capture_stats(&o->noise_pwr, &dr, &di);
	const bool inj = snr_db > -90.0;
	struct bf_result res;
	memset(&res, 0, sizeof(res));
	const uint32_t seg_base = (delay - 8U) & (n - 1U);
	const unsigned seg_len = 2U * g.L + 16U;
	if (inj) {
		o->unpack_ms = to_iq() / (MHZ_CYC * 1000.0);
		inject(delay, sqrt(o->noise_pwr) * pow(10.0, snr_db / 20.0), df_hz);
		if (verbose && seg_base + seg_len <= n) {
			memcpy(g.seg, g.data + seg_base, seg_len * 4U);
			const int offs[] = {0, 1, -1, 3, -5, 700, -1000, 4000};
			for (unsigned i = 0; i < sizeof offs / sizeof offs[0]; i++)
				res.probe_idx[res.nprobe++] = delay + (uint32_t)offs[i];
		}
	}
	times_clear();
	const uint32_t t0 = bf_cycles();
	if (g.p8) o->unpack_ms = to_iq() / (MHZ_CYC * 1000.0); /* part of the processing */
	g.f.raw10 = g.raw;
	g.f.row_dc = g.raw ? g.dc : NULL;
	if (!work_begin()) {
		o->rc = -EBUSY;
		return;
	}
	bigfft_corr(&g.f, g.ref, g.ref_exp, &res);
	work_end();
	g.p8 = false, g.raw = false;
	o->proc_ms = (bf_cycles() - t0) / (MHZ_CYC * 1000.0) + (inj ? o->unpack_ms : 0.0);

	const double mean = res.sum_mag2 / n, mu = g.bw / g.L;
	find_pair(&res, o);
	if (!verbose) return;
	P("corr 2^%u: capture %.1f ms (%.2f MS/s, latest switch %lu), noise %.1f LSB rms, DC %.1f%+.1fj%s\n", g.log2n,
	  o->cap_ms, st.samples / (o->cap_ms * 1000.0), (unsigned long)st.max_lag, sqrt(o->noise_pwr), dr, di,
	  inj ? "" : " (no injection)");
	if (inj)
		P("  injected: up+down chirp at %lu, %.1f dB SNR per sample, %+.0f Hz offset (expect peaks at %.1f and %.1f)\n",
		  (unsigned long)delay, snr_db, df_hz, delay - df_hz / FS / mu, delay + df_hz / FS / mu);
	P("  correlation %.1f ms (%.1f%% of real time; unpack %.1f ms + 3 passes over PSRAM)\n", o->proc_ms,
	  100.0 * o->proc_ms / (n / FS * 1e3), o->unpack_ms);
	P("  capture sink: longest call %.0f us, longest DMA wait %.0f us\n", g.cap_call_us, g.cap_wait_us);
	times_print(3);
	P("  peaks (dB over mean |y|^2):");
	for (unsigned i = 0; i < res.npeaks; i++) P(" %lu:%.1f", (unsigned long)res.peak[i].index,
						     10 * log10(res.peak[i].mag2 / mean));
	P("\n");
	if (o->found && o->pair)
		P("  DETECTED: up %lu, down %lu -> delay %.1f, offset %+.0f Hz, peak %.1f dB\n", (unsigned long)o->up,
		  (unsigned long)o->down, o->tau0, o->df_hz, o->pmr_db);
	else if (o->found)
		P("  DETECTED: single peak at %lu (%.1f dB), no down peak paired\n", (unsigned long)o->up, o->pmr_db);
	else
		P("  nothing: largest peak %.1f dB (noise alone: about 11-14 dB at 2^%u lags; threshold 18)\n", o->pmr_db,
		  g.log2n);
	if (res.nprobe) {
		double worst = 0, pk = sqrt(res.peak[0].mag2);
		for (unsigned i = 0; i < res.nprobe; i++) {
			const uint32_t t = res.probe_idx[i];
			if (t < seg_base || t + 2U * g.L > seg_base + seg_len) continue;
			double cr, ci;
			direct_corr(g.seg, seg_base, t, &cr, &ci);
			/* y[t] = N conj(corr[t]) */
			const double yr = (double)n * cr, yi = -(double)n * ci;
			const double e = hypot(res.probe_re[i] - yr, res.probe_im[i] - yi) / pk;
			if (e > worst) worst = e;
			P("  check lag %lu: fft %.4e%+.4ej direct %.4e%+.4ej, error %.4f of peak\n", (unsigned long)t,
			  res.probe_re[i], res.probe_im[i], yr, yi, e);
		}
		P("  direct-correlation check: worst error %.1f dB of the peak -> %s\n", 20 * log10(worst + 1e-12),
		  worst < 0.02 ? "PASS" : "FAIL");
	}
}

static void cmd_corr(int nw, char **w)
{
	if (!alloc_for(g.log2n) || ref_build() != 0) return;
	const uint32_t n = 1UL << g.log2n;
	const double snr = nw > 1 ? atof(w[1]) : -99.0;
	const uint32_t delay = nw > 2 ? (uint32_t)strtoul(w[2], NULL, 0) & (n - 1U) : n / 3U + 17U;
	const double df = nw > 3 ? atof(w[3]) : 25000.0;
	struct corr_out o;
	corr_once(snr, delay, df, true, &o);
}

/* run <count> [snr_db]: back-to-back capture + correlation; the delay and offset change every time. */
static void cmd_run(int count, double snr)
{
	if (!alloc_for(g.log2n) || ref_build() != 0) return;
	const uint32_t n = 1UL << g.log2n;
	int hits = 0, good = 0, fails = 0;
	double cap = 0, proc = 0, err_t = 0, err_f = 0;
	const int64_t t_start = esp_timer_get_time(); /* runs outlast the 32-bit cycle counter (17.9 s) */
	for (int i = 0; i < count; i++) {
		uint32_t r;
		sdr_random_fill(&r, sizeof r);
		const uint32_t delay = (r % (n - 2U * g.L - 64U)) + 32U;
		const double df = snr > -90.0 ? ((int32_t)(r >> 8) % 60001) : 0.0; /* +-60 kHz */
		struct corr_out o;
		corr_once(snr, delay, df, false, &o);
		if (o.rc != 0) {
			fails++;
			continue;
		}
		cap += o.cap_ms;
		proc += o.proc_ms;
		if (o.found) hits++;
		const bool inj = snr > -90.0;
		bool ok = false;
		if (inj && o.found && o.pair) {
			const double et = o.tau0 - delay, ef = o.df_hz - df;
			ok = fabs(et) <= 1.0 && fabs(ef) <= 1000.0;
			err_t += et * et;
			err_f += ef * ef;
		}
		if (ok) good++;
		P("run %d: %s pmr %.1f dB", i, o.found ? (o.pair ? "pair" : "peak") : "none", o.pmr_db);
		if (inj) P(", true %lu %+.0f Hz, est %.1f %+.0f Hz%s", (unsigned long)delay, df, o.tau0, o.df_hz,
			   ok ? "" : " MISS");
		P(", cap %.1f + corr %.1f ms\n", o.cap_ms, o.proc_ms);
	}
	const double wall = (double)(esp_timer_get_time() - t_start) / 1000.0;
	const int done = count - fails;
	P("run: %d blocks of 2^%u (%.1f ms of signal each), %d capture failures; detections %d/%d", count, g.log2n,
	  n / FS * 1e3, fails, hits, done);
	if (snr > -90.0 && good)
		P(", correct %d/%d (rms delay error %.2f samples, offset error %.0f Hz)", good, done, sqrt(err_t / good),
		  sqrt(err_f / good));
	P("\nrun: mean capture %.1f ms + correlation %.1f ms per block; %.1f%% of the signal processed (duty), wall "
	  "%.1f s\n", done ? cap / done : 0, done ? proc / done : 0, 100.0 * (n / FS * 1e3) * done / wall, wall / 1000);
}


/* ---- live: 40 MS/s decimated to 1 MS/s on this core (dec.c, in the stream's sink), each finished block of 2^log2n
 * samples correlated on core 0 while the next one comes in ---- */

#define LIVE_SLACK  (1UL << 13) /* ring samples past a block (8 ms): the worker starts reading a block before the
				     * writer laps it (it polls every millisecond) */
#define LIVE_LOG2N_MAX 19U         /* a 2^20 block's ring (2 MB) does not fit next to the FFT buffer and reference */
#define LIVE_STG    2048U          /* the sink's output ring in internal RAM (2 ms; the copier empties it every
				     * millisecond): core 1 never waits on PSRAM */
static int g_dec_gain = 3;
static struct {
	struct dec *d;
	uint16_t *ring;        /* PSRAM: the blocks */
	uint32_t ring_n;
	uint16_t *stg;         /* internal: the decimator's output, copied to ring by the copier (core 0) */
	volatile uint32_t cpos; /* samples copied to ring */
	uint32_t stg_lost;
	volatile bool run;
	double snr;
	uint32_t done, lost, overwritten, hits, good, inj, pairs;
	double proc_sum, proc_max, rms_sum;
	TaskHandle_t worker, copier, main;
} lv;

/* Core 0, above the worker: every millisecond the decimator's new output from the staging ring to the block ring. */
static void live_copier(void *arg)
{
	(void)arg;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		for (;;) {
			const bool last = !lv.run;
			const uint32_t w = lv.d->wpos;
			if (w - lv.cpos > LIVE_STG) { /* lapped: those samples are gone */
				lv.stg_lost += w - lv.cpos - LIVE_STG;
				lv.cpos = w - LIVE_STG;
			}
			while (lv.cpos != w) {
				const uint32_t a = lv.cpos % LIVE_STG, r = lv.cpos % lv.ring_n;
				uint32_t c = w - lv.cpos;
				if (c > LIVE_STG - a) c = LIVE_STG - a;
				if (c > lv.ring_n - r) c = lv.ring_n - r;
				memcpy(lv.ring + r, lv.stg + a, c * 2U);
				lv.cpos += c;
			}
			if (last) break;
			vTaskDelay(1);
		}
		xTaskNotifyGive(lv.main);
	}
}

/* Block of the ring from sample `start` to bigfft words in g.data, rows in order (each row's mean removed, as to_iq).
 * False if the writer overwrote a row before it was read. */
static bool ring_to_iq(uint32_t start)
{
	const uint32_t n = 1UL << g.log2n;
	const unsigned lr = g.f.log2n2;
	const uint32_t n2 = 1UL << lr;
	static uint32_t k[8] __attribute__((aligned(16)));
	for (int i = 0; i < 4; i++) k[i] = 0x00010001U;
	for (uint32_t r = 0; r < n >> lr; r++) {
		const uint16_t *pk = lv.ring + (start + r * n2) % lv.ring_n;
		chirp_rowsum8(pk, n2 / 8U, g_sum_masks, &g.dc[2 * r]);
		const int32_t di = (g.dc[2 * r] * (1 << IQ_SHIFT) + (1 << (lr - 1))) >> lr;
		const int32_t dq = (g.dc[2 * r + 1] * (1 << IQ_SHIFT) + (1 << (lr - 1))) >> lr;
		for (int i = 0; i < 4; i++) k[4 + i] = (uint32_t)(uint16_t)di | ((uint32_t)(uint16_t)dq << 16);
		chirp_unpack8(g.data + (size_t)(r + 1U) * n2 - 4U, pk + n2 - 8U, n2 / 8U, k);
		if (lv.cpos - start > r * n2 + lv.ring_n) return false;
	}
	g.p8 = false, g.raw = false;
	return true;
}

/* Every up/down pair among the peaks (a block can hold several bursts): each peak, strongest first, takes the
 * strongest unused peak within the offset range and 12 dB over the mean. Prints delay and offset of each. */
static unsigned live_pairs(const struct bf_result *rp)
{
	const uint32_t n = 1UL << g.log2n;
	const double mean = rp->sum_mag2 / n, mu = g.bw / g.L;
	const uint32_t max_sep = (uint32_t)(g.bw / 4.0 / mu * 2.0) + 2U;
	bool used[BF_PEAKS] = {0};
	unsigned np = 0;
	for (unsigned i = 0; i < rp->npeaks; i++) {
		if (used[i] || 10 * log10(rp->peak[i].mag2 / mean) < 18.0) continue;
		for (unsigned j = i + 1U; j < rp->npeaks; j++) {
			const int32_t d = (int32_t)(((rp->peak[j].index - rp->peak[i].index + n / 2U) & (n - 1U)) - n / 2U);
			if (used[j] || (uint32_t)abs(d) > max_sep || 10 * log10(rp->peak[j].mag2 / mean) < 12.0) continue;
			used[i] = used[j] = true;
			P("%s%.1f %+.0f Hz %.1f dB", np ? ", " : "\n    pairs: ", rp->peak[i].index + d / 2.0, mu * d / 2.0 * FS,
			  10 * log10(rp->peak[i].mag2 / mean));
			np++;
			break;
		}
	}
	return np;
}

static void live_block(uint32_t blk)
{
	const uint32_t n = 1UL << g.log2n, start = blk << g.log2n;
	const uint32_t t0 = bf_cycles();
	if (!ring_to_iq(start)) {
		lv.overwritten++;
		P("live %lu: overwritten before it was read\n", (unsigned long)blk);
		return;
	}
	double pw = 0; /* noise power from every 16th row */
	for (uint32_t i = 0; i < n; i += (i & 1023U) == 1023U ? 15U * 1024U + 1U : 1U) {
		const int32_t a = bf_re(g.data[i]), b = bf_im(g.data[i]);
		pw += (double)(a * a + b * b);
	}
	pw /= (double)(n / 16U) * (1 << (2 * IQ_SHIFT));
	struct bf_result res;
	memset(&res, 0, sizeof(res));
	uint32_t delay = 0;
	double df = 0;
	const bool inj = lv.snr > -90.0;
	if (inj) {
		uint32_t r;
		sdr_random_fill(&r, sizeof r);
		delay = (r % (n - 2U * g.L - 64U)) + 32U;
		df = (int32_t)(r >> 8) % 20001; /* +-20 kHz at 1 MS/s */
		inject(delay, sqrt(pw) * pow(10.0, lv.snr / 20.0), df);
		lv.inj++;
	}
	bigfft_corr(&g.f, g.ref, g.ref_exp, &res);
	const double ms = (bf_cycles() - t0) / (MHZ_CYC * 1000.0);
	struct corr_out o;
	memset(&o, 0, sizeof(o));
	find_pair(&res, &o);
	lv.done++;
	lv.proc_sum += ms;
	lv.rms_sum += sqrt(pw);
	if (ms > lv.proc_max) lv.proc_max = ms;
	if (o.found) lv.hits++;
	bool ok = false;
	if (inj && o.found && o.pair) ok = fabs(o.tau0 - delay) <= 1.0 && fabs(o.df_hz - df) <= 200.0;
	if (ok) lv.good++;
	P("live %lu: t %.2f s, rms %.1f, %s pmr %.1f dB", (unsigned long)blk, (double)start / FS, sqrt(pw),
	  o.found ? (o.pair ? "pair" : "peak") : "none", o.pmr_db);
	if (o.found) P(" at %.1f %+.0f Hz", o.tau0, o.df_hz);
	if (inj) P(" (true %lu %+.0f Hz%s)", (unsigned long)delay, df, ok ? "" : " MISS");
	P(", %.0f ms", ms);
	if (!inj && o.found) lv.pairs += live_pairs(&res);
	P("\n");
}

static void live_worker(void *arg)
{
	(void)arg;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		uint32_t next = 1; /* block 0 holds the filters' start */
		while (lv.run) {
			const uint32_t have = lv.cpos >> g.log2n;
			if (have <= next) {
				vTaskDelay(1);
				continue;
			}
			const uint32_t blk = have - 1U; /* the newest finished block; any older unprocessed ones are lost */
			lv.lost += blk - next;
			live_block(blk);
			next = blk + 1U;
			vTaskDelay(1); /* core 0's idle task (task watchdog) */
		}
		xTaskNotifyGive(lv.main);
	}
}

/* live <seconds> [snr_db [lpf]]: decimated stream, block correlation on core 0, one line per block. */
static void cmd_live(double secs, double snr, int lpf)
{
	const unsigned log2n_old = g.log2n;
	if (g.log2n > LIVE_LOG2N_MAX) P("live: blocks of 2^%u (a 2^%u ring does not fit in PSRAM with the FFT buffer)\n",
					 LIVE_LOG2N_MAX, g.log2n);
	if (!alloc_for(g.log2n > LIVE_LOG2N_MAX ? LIVE_LOG2N_MAX : g.log2n)) return;
	const uint32_t n = 1UL << g.log2n;
	if (lv.ring == NULL) {
		lv.ring_n = (1UL << LIVE_LOG2N_MAX) + LIVE_SLACK;
		lv.ring = heap_caps_aligned_alloc(64, (size_t)lv.ring_n * 2U, MALLOC_CAP_SPIRAM);
		if (lv.ring == NULL) {
			P("live: no PSRAM for the %lu-sample ring (largest free %u)\n", (unsigned long)lv.ring_n,
			  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
			(void)alloc_for(log2n_old);
			return;
		}
	}
	lv.ring_n = n + LIVE_SLACK;
	/* bigfft's 64 KB block first: the largest free piece of internal RAM is not much bigger */
	const int ow = bigfft_own_work(&g.f);
	if (ow == 0 && lv.d == NULL) lv.d = dec_new(NULL, LIVE_STG, g_dec_gain);
	if (ow == 0 && lv.stg == NULL) lv.stg = heap_caps_aligned_alloc(16, LIVE_STG * 2U, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (lv.d == NULL || lv.stg == NULL || ow != 0) {
		P("live: no internal RAM for the decimator or bigfft's work (largest block %u)\n",
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
		return;
	}
	(void)bigfft_set_work(&g.f, NULL, 0); /* the worker's passes take bigfft's own buffers (the banks stream) */
	lv.d->ring = lv.stg, lv.d->ring_n = LIVE_STG, lv.d->gain = g_dec_gain;
	dec_reset(lv.d);
	const double fs_old = g_fs;
	g_fs = DEC_OUT_HZ;
	g.ref_ok = false;
	if (ref_build() != 0) {
		g_fs = fs_old;
		return;
	}
	const int lr = esp_sdr_rx_set_lpf(lpf);
	esp_sdr_rx_stream_set_lanes(DEC_LANES);
	/* the worker's stack in PSRAM: bigfft's buffers leave little internal RAM */
	if (lv.worker == NULL &&
	    xTaskCreatePinnedToCoreWithCaps(live_worker, "live", 8192, NULL, 4, &lv.worker, 0, MALLOC_CAP_SPIRAM) != pdPASS)
		lv.worker = NULL;
	if (lv.copier == NULL &&
	    xTaskCreatePinnedToCoreWithCaps(live_copier, "copy", 3072, NULL, 6, &lv.copier, 0, MALLOC_CAP_SPIRAM) != pdPASS)
		lv.copier = NULL;
	if (lv.worker == NULL || lv.copier == NULL) {
		P("live: no memory for the worker task\n");
		esp_sdr_rx_stream_set_lanes(0);
		g_fs = fs_old;
		return;
	}
	lv.main = xTaskGetCurrentTaskHandle();
	lv.snr = snr;
	lv.done = lv.lost = lv.overwritten = lv.hits = lv.good = lv.inj = lv.pairs = 0;
	lv.cpos = 0, lv.stg_lost = 0;
	lv.proc_sum = lv.proc_max = lv.rms_sum = 0;
	P("live: 40 MS/s, lpf %d (%d), decimated to 1 MS/s (gain 2^%d), blocks of 2^%u (%.0f ms), chirp L %u bw %.2f MHz%s\n",
	  lpf, lr, g_dec_gain, g.log2n, n / FS * 1e3, g.L, g.bw * FS / 1e6, snr > -90.0 ? ", synthetic chirps added" : "");
	lv.run = true;
	xTaskNotifyGive(lv.copier);
	xTaskNotifyGive(lv.worker);
	uint64_t left = (uint64_t)(secs * DEC_IN_HZ);
	int rc = 0, chunks = 0;
	uint32_t worst_slack = UINT32_MAX, overruns = 0;
	const int64_t t_start = esp_timer_get_time();
	while (left != 0U && rc == 0) { /* the stream's clock estimate is good for 2^28 samples a run */
		const uint32_t c = left > (1UL << 28) - 4096U ? (1UL << 28) - 4096U : (uint32_t)left;
		struct esp_sdr_rx_stream_stats st;
		rc = esp_sdr_rx_stream(ESP_SDR_RATE_40MSPS, 0, c, dec_feed, lv.d, &st);
		if (rc != 0 || chunks == 0) print_stream("live stream", rc, &st);
		if (st.min_slack < worst_slack) worst_slack = st.min_slack;
		overruns += st.overruns;
		left -= c;
		chunks++;
	}
	const double wall = (esp_timer_get_time() - t_start) / 1e6;
	lv.run = false;
	(void)ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(5000)); /* the copier and the worker */
	(void)ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(5000));
	esp_sdr_rx_stream_set_lanes(0);
	const struct dec *d = lv.d;
	P("live: %.1f s, %d stream runs, rc %d, overruns %lu, least slack %lu samples; decimator %llu words in, %lu out "
	  "(1/%.2f), longest sink call %.0f us (a bank visit is 384 us), resyncs %lu\n",
	  wall, chunks, rc, (unsigned long)overruns, (unsigned long)worst_slack, (unsigned long long)d->raw,
	  (unsigned long)d->wpos, d->wpos ? (double)d->raw / d->wpos : 0.0, d->max_cyc / MHZ_CYC, (unsigned long)d->resyncs);
	if (lv.stg_lost) P("live: the copier fell behind: %lu samples lost\n", (unsigned long)lv.stg_lost);
	P("live: blocks correlated %lu, skipped %lu, overwritten %lu; correlation mean %.0f ms, max %.0f ms (a block is "
	  "%.0f ms); mean noise %.1f LSB rms; DC tracked %.1f %+.1f\n",
	  (unsigned long)lv.done, (unsigned long)lv.lost, (unsigned long)lv.overwritten, lv.done ? lv.proc_sum / lv.done : 0.0,
	  lv.proc_max, n / FS * 1e3, lv.done ? lv.rms_sum / lv.done : 0.0, d->dc_q8[0] / 256.0, d->dc_q8[1] / 256.0);
	if (!lv.inj) P("live: blocks with a detection %lu/%lu, up/down pairs %lu\n", (unsigned long)lv.hits,
		       (unsigned long)lv.done, (unsigned long)lv.pairs);
	if (lv.inj) P("live: detections %lu/%lu, correct %lu/%lu (delay within 1 sample, offset within 200 Hz)\n",
		      (unsigned long)lv.hits, (unsigned long)lv.done, (unsigned long)lv.good, (unsigned long)lv.inj);
	g_fs = fs_old;
	g.ref_ok = false;
	/* the tasks' PSRAM stacks would otherwise split the ring's hole, and the next run's ring would not fit */
	vTaskDelay(pdMS_TO_TICKS(2));
	vTaskDeleteWithCaps(lv.worker);
	vTaskDeleteWithCaps(lv.copier);
	lv.worker = lv.copier = NULL;
	heap_caps_free(lv.ring);
	lv.ring = NULL;
	(void)alloc_for(log2n_old);
}

/* decrun <ms> [lpf]: the decimator alone on the live stream (no correlation), output into the capture buffer: the
 * sink's timing in real conditions, the output's level, DC and first samples. */
static void cmd_decrun(double ms, int lpf)
{
	if (!alloc_for(g.log2n)) return;
	const uint32_t cap = (1UL << g.log2n) & ~3UL;
	struct dec *d = dec_new((uint16_t *)g.data, cap, g_dec_gain);
	if (d == NULL) {
		P("decrun: no internal RAM (largest block %u)\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
		return;
	}
	(void)esp_sdr_rx_set_lpf(lpf);
	esp_sdr_rx_stream_set_lanes(DEC_LANES);
	struct esp_sdr_rx_stream_stats st;
	const uint32_t total = (uint32_t)(ms * 1e-3 * DEC_IN_HZ);
	const int rc = esp_sdr_rx_stream(ESP_SDR_RATE_40MSPS, 0, total, dec_feed, d, &st);
	esp_sdr_rx_stream_set_lanes(0);
	print_stream("decrun stream", rc, &st);
	const uint16_t *o = (const uint16_t *)g.data;
	const uint32_t m = d->wpos < cap ? d->wpos : cap;
	double si = 0, sq = 0, e = 0;
	uint32_t clip = 0;
	for (uint32_t i = 256; i < m; i++) {
		const int a = (int8_t)(o[i] >> 8), b = (int8_t)(o[i] & 0xffU);
		si += a, sq += b, e += a * a + b * b;
		clip += a == 127 || a == -128 || b == 127 || b == -128;
	}
	const double k = m > 256 ? m - 256.0 : 1.0;
	P("decrun: %llu words in, %lu out, sink calls %lu, longest %.0f us, resyncs %lu; output mean I %.2f Q %.2f, rms %.2f "
	  "(2^%d per LSB), clipped %lu; DC tracked I %.1f Q %.1f\n", (unsigned long long)d->raw, (unsigned long)d->wpos,
	  (unsigned long)d->calls, d->max_cyc / MHZ_CYC, (unsigned long)d->resyncs, si / k, sq / k, sqrt(e / k), g_dec_gain,
	  (unsigned long)clip, d->dc_q8[1] / 256.0, d->dc_q8[0] / 256.0);
	P("decrun: samples 0..: ");
	for (uint32_t i = 0; i < 24 && i < m; i++) P("%d,%d ", (int8_t)(o[i] >> 8), (int8_t)(o[i] & 0xffU));
	P("\n");
	g.p8 = true, g.raw = false;
	heap_caps_free(d);
}

/* decresp: synthetic tones through the decimator (gain 2^-2, amplitude 480 LSB): output level against the design. */
static void cmd_decresp(void)
{
	if (!alloc_for(g.log2n)) return;
	/* the input in internal RAM as the stream's (the dump banks, idle now), the output ring in PSRAM */
	uint32_t *raw = esp_sdr_scratch_acquire();
	uint16_t *ring = (uint16_t *)g.data;
	if (raw == NULL) {
		P("decresp: the dump banks are busy\n");
		return;
	}
	struct dec *d = dec_new(ring, 4096, -2);
	if (d == NULL) {
		esp_sdr_scratch_release();
		P("decresp: no internal RAM\n");
		return;
	}
	static const double fl[] = {0.05e6, 0.2e6, 0.3e6, 0.35e6, 0.4e6, 0.45e6, 0.5e6, 0.55e6, 0.6e6, 0.65e6, 0.8e6,
				    -0.3e6, -0.65e6, 1.2e6, 2.3e6, 4.7e6, 5.2e6, 9.7e6, 10.3e6, 15.2e6, 19.6e6, -19.7e6};
	g.p8 = false, g.raw = true;
	P("decresp: tone at f (40 MS/s in) -> 1 MS/s out; level dB vs a 0 dB passband, measured (int8 floor about -48) "
	  "and designed\n");
	for (unsigned t = 0; t < sizeof fl / sizeof fl[0]; t++) {
		dec_reset(d);
		d->dc_rate = 0;
		const double w = 2.0 * M_PI * fl[t] / DEC_IN_HZ;
		for (int c = 0; c < 2; c++) {
			for (uint32_t i = 0; i < 32768U; i++) {
				const double ph = w * (double)(c * 32768U + i);
				raw[i] = dec_raw_word((int)lrint(480.0 * cos(ph)), (int)lrint(480.0 * sin(ph)));
			}
			(void)dec_feed(d, raw, 32768U);
		}
		double e = 0;
		uint32_t m = 0;
		for (uint32_t i = 256; i < d->wpos; i++, m++) {
			const int a = (int8_t)(ring[i] >> 8), b = (int8_t)(ring[i] & 0xffU);
			e += a * a + b * b;
		}
		const double meas = m ? 10 * log10(e / m / (120.0 * 120.0) + 1e-12) : -99;
		const double fo = fmod(fl[t] + 100.5e6, 1e6) - 0.5e6;
		P("  %+8.3f MHz (out %+.3f): %6.1f dB, design %6.1f dB, %lu samples\n", fl[t] / 1e6, fo / 1e6, meas,
		  20 * log10(dec_response(d, fl[t]) + 1e-9), (unsigned long)m);
	}
	P("decresp: sink %lu calls, longest %.0f us for 32768 words (%.2f cycles a word; 40 MS/s at 240 MHz allows 6)\n",
	  (unsigned long)d->calls, d->max_cyc / MHZ_CYC, d->max_cyc / 32768.0);
	heap_caps_free(d);
	esp_sdr_scratch_release();
}

/* dirty: fill the buffer with a marker through the cache, DMA-capture over it, count markers left per 1/16. */
static void cmd_dirty(void)
{
	const uint32_t n = 1UL << g.log2n, mark = 0x5a5aa5a5U;
	for (uint32_t i = 0; i < n; i++) g.data[i] = mark;
	struct esp_sdr_rx_stream_stats st;
	const int rc = capture(&st);
	P("dirty: capture rc %d; markers left per 1/16 of the buffer:", rc);
	for (unsigned k = 0; k < 16; k++) {
		uint32_t c = 0;
		for (uint32_t i = k * (n / 16U); i < (k + 1U) * (n / 16U); i++) c += g.data[i] == mark;
		P(" %lu", (unsigned long)c);
	}
	P("\n");
}

/* psram: what the data cache costs over the 4 MB buffer (64-byte lines): one access per line, so each figure is
 * line fills / write-backs, not compute. */
static void cmd_psram(void)
{
	if (g.data == NULL) return;
	volatile uint32_t *d = g.data;
	const uint32_t words = 1UL << BF_LOG2N_MAX, lines = words / 16U;
	uint32_t acc = 0, t;
	g.p8 = false, g.raw = false; /* the buffer is overwritten: the capture is gone */
#define PS_T(name, body, bytes)                                                                                 \
	do {                                                                                                    \
		t = bf_cycles();                                                                                \
		body;                                                                                           \
		t = bf_cycles() - t;                                                                            \
		P("psram %-34s %7.1f ms, %6.1f MB/s, %5.0f ns per line\n", name, t / (MHZ_CYC * 1000.0),           \
		  (bytes) / (t / MHZ_CYC), t / MHZ_CYC * 1000.0 / lines);                                       \
	} while (0)
	for (uint32_t i = 0; i < words; i += 16) d[i] = i; /* everything dirty or evicted: a known state */
	PS_T("write, 1 word per line (dirty->wb)", for (uint32_t i = 0; i < words; i += 16) d[i] = i, 4.0 * words);
	PS_T("read, 1 word per line (wb + fill)", for (uint32_t i = 0; i < words; i += 16) acc += d[i], 4.0 * words);
	PS_T("read again, clean lines (fill)", for (uint32_t i = 0; i < words; i += 16) acc += d[i], 4.0 * words);
	PS_T("read all words, clean", for (uint32_t i = 0; i < words; i++) acc += d[i], 4.0 * words);
	PS_T("column blocks, 64 B per 4 KB row, clean",
	     for (uint32_t cb = 0; cb < 64; cb++) for (uint32_t r = 0; r < 1024; r++) acc += d[r * 1024 + cb * 16],
	     4.0 * words);
	PS_T("column blocks, 128 B per row, clean",
	     for (uint32_t cb = 0; cb < 32; cb++) for (uint32_t r = 0; r < 1024; r++) {
		     acc += d[r * 1024 + cb * 32];
		     acc += d[r * 1024 + cb * 32 + 16];
	     },
	     4.0 * words);
	PS_T("read-modify-write per line (fill + wb)",
	     for (uint32_t i = 0; i < words; i += 16) d[i] += 1, 4.0 * words);
	PS_T("read-modify-write again (wb + fill + wb)",
	     for (uint32_t i = 0; i < words; i += 16) d[i] += 1, 4.0 * words);
#undef PS_T
	P("psram: (checksum %lu)\n", (unsigned long)acc);
}

/* ---- tone search (433 MHz module harmonics, LO divider probing) and the 433 receiver pins ---- */

#define SP_N 4096U
static float *g_sp, *g_sp_tmp; /* averaged power spectrum, bin 0 = -fs/2 (PSRAM) */
static double g_sp_dc[2]; /* the last spectrum()'s raw I/Q mean (LSB), averaged over its bursts: spectrum() removes it */
static int64_t g_spt[5]; /* time in spectrum(): capture, convert, fft, power, median (us) */

/* The k-th smallest of a[0..n) (quickselect; reorders a). */
static float select_k(float *a, uint32_t n, uint32_t k)
{
	uint32_t lo = 0, hi = n - 1U;
	while (lo < hi) {
		const float piv = a[(lo + hi) / 2U];
		uint32_t i = lo, j = hi;
		while (i <= j) {
			while (a[i] < piv) i++;
			while (a[j] > piv) j--;
			if (i <= j) {
				const float t = a[i];
				a[i] = a[j], a[j] = t;
				i++;
				if (j == 0U) break;
				j--;
			}
		}
		if (k <= j) hi = j;
		else if (k >= i) lo = i;
		else break;
	}
	return a[k];
}

/* Averaged power spectrum of bursts x 4096 samples at 16 MS/s at the current tuning; median power to *med. Leaves
 * bigfft at 4096 points (re-initialising for 2^20 costs ~100 ms): callers restore the size when done. */
static bool spectrum(int bursts, double *med)
{
	if (g_sp == NULL) {
		g_sp = heap_caps_malloc(SP_N * sizeof(float), MALLOC_CAP_SPIRAM);
		g_sp_tmp = heap_caps_malloc(SP_N * sizeof(float), MALLOC_CAP_SPIRAM);
		if (g_sp == NULL || g_sp_tmp == NULL) return false;
	}
	if (!alloc_for(12)) return false;
	memset(g_sp, 0, SP_N * sizeof(float));
	g_sp_dc[0] = g_sp_dc[1] = 0;
	bool ok = true;
	for (int k = 0; k < bursts && ok; k++) {
		struct esp_sdr_rx_burst bu;
		int64_t t = esp_timer_get_time();
		if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, SP_N, &bu, 0, 1000, NULL) != 0) { ok = false; break; }
		g_spt[0] -= t, t = esp_timer_get_time(), g_spt[0] += t, g_spt[1] -= t;
		int64_t si = 0, sq = 0;
		for (unsigned i = 0; i < SP_N; i++) si += (int32_t)(bu.words[i] << 12) >> 22, sq += (int32_t)(bu.words[i] << 22) >> 22;
		const int32_t mi = (int32_t)(si / (int)SP_N), mq = (int32_t)(sq / (int)SP_N);
		g_sp_dc[0] += (double)si / SP_N / bursts, g_sp_dc[1] += (double)sq / SP_N / bursts;
		for (unsigned i = 0; i < SP_N; i++) {
			const int32_t a = ((int32_t)(bu.words[i] << 12) >> 22) - mi, b = ((int32_t)(bu.words[i] << 22) >> 22) - mq;
			g.data[i] = bf_word(a * 16, b * 16);
		}
		g.p8 = false, g.raw = false, g.ref_ok = false;
		t = esp_timer_get_time(), g_spt[1] += t, g_spt[2] -= t;
		if (!work_begin()) { ok = false; break; }
		bigfft_forward(&g.f);
		work_end();
		t = esp_timer_get_time(), g_spt[2] += t, g_spt[3] -= t;
		/* bin k = k1 + n1 k2 sits at row k1, column br2[k2] (bigfft_spectrum_at(), without its per-bin doubles) */
		for (unsigned k1 = 0; k1 < g.f.n1; k1++) {
			const uint32_t *row = g.data + (size_t)k1 * g.f.n2;
			const float sc = ldexpf(1.0f, 2 * g.f.row_exp[k1]) / (float)bursts;
			for (unsigned k2 = 0; k2 < g.f.n2; k2++) {
				const uint32_t wd = row[g.f.br2[k2]];
				const int32_t a = bf_re(wd), b = bf_im(wd);
				const uint32_t k = k1 + (k2 << g.f.log2n1);
				g_sp[(k + SP_N / 2U) & (SP_N - 1U)] += (float)((uint32_t)(a * a) + (uint32_t)(b * b)) * sc;
			}
		}
		g_spt[3] += esp_timer_get_time();
	}
	if (!ok) return false;
	const int64_t tm = esp_timer_get_time();
	memcpy(g_sp_tmp, g_sp, SP_N * sizeof(float));
	const float m = select_k(g_sp_tmp, SP_N, SP_N / 2U);
	g_spt[4] += esp_timer_get_time() - tm;
	*med = m > 0 ? m : 1e-30;
	return true;
}

#define SP_DC_GUARD 8U /* bins either side of DC skipped (+-31 kHz): the DC and LO leak */

/* The k strongest local maxima (3-bin sums, so a tone between bins counts whole), 3 bins apart, outside DC. */
static int peaks(int k, uint32_t *bin, double *db, double med)
{
	int got = 0;
	for (int j = 0; j < k; j++) {
		float best = 0;
		uint32_t bb = 0;
		for (uint32_t q = 1; q + 1 < SP_N; q++) {
			if (q + SP_DC_GUARD >= SP_N / 2U && q <= SP_N / 2U + SP_DC_GUARD) continue;
			bool near = false;
			for (int t = 0; t < got; t++) near |= (q > bin[t] ? q - bin[t] : bin[t] - q) < 4U;
			if (near) continue;
			const float v = g_sp[q - 1] + g_sp[q] + g_sp[q + 1];
			if (g_sp[q] >= g_sp[q - 1] && g_sp[q] >= g_sp[q + 1] && v > best) best = v, bb = q;
		}
		if (best <= 0) break;
		bin[got] = bb, db[got] = 10.0 * log10((double)best / (3.0 * med));
		got++;
	}
	return got;
}

static double bin_khz(uint32_t q)
{
	return ((double)q - SP_N / 2.0) * 16e3 / SP_N;
}

/* tone <MHz> [bursts]: tune, then the 12 strongest peaks (offset from the LO, dB over the median bin). */
static void cmd_tone(uint32_t mhz, int bursts)
{
	const unsigned old_log2n = g.log2n;
	const int rc = esp_sdr_set_freq(mhz);
	double med;
	const bool ok = spectrum(bursts, &med);
	(void)alloc_for(old_log2n);
	if (!ok) { P("tone: capture failed\n"); return; }
	uint32_t b[12];
	double d[12];
	const int n = peaks(12, b, d, med);
	const int r1 = esp_sdr_i2c_read(0x62, 1), r2 = esp_sdr_i2c_read(0x62, 2);
	P("tone %lu MHz: rc %d (%s), cap %03x r2 %02x, median %.3g;", (unsigned long)mhz, rc,
	  rc == 0 ? "in window" : "VCO out of window", ((r2 >> 4) & 1) << 8 | r1, r2, med);
	for (int i = 0; i < n; i++) P(" %+8.1f kHz %5.1f dB%s", bin_khz(b[i]), d[i], i + 1 < n ? "," : "");
	P("\n");
}

/* sweep <from> <to> <step> [bursts [peaks]]: one line per tuning, the strongest peaks. */
static void cmd_sweep(int32_t from, int32_t to, int32_t step, int bursts, int np)
{
	if (step == 0 || np < 1) return;
	if (np > 4) np = 4;
	const unsigned old_log2n = g.log2n;
	const int64_t t0 = esp_timer_get_time();
	int64_t t_tune = 0, t_spec = 0;
	memset(g_spt, 0, sizeof g_spt);
	for (int32_t f = from; step > 0 ? f <= to : f >= to; f += step) {
		const int64_t ta = esp_timer_get_time();
		const int rc = esp_sdr_set_freq((uint32_t)f);
		const int64_t tb = esp_timer_get_time();
		double med;
		if (!spectrum(bursts, &med)) { P("sweep: capture failed at %ld\n", (long)f); break; }
		t_tune += tb - ta, t_spec += esp_timer_get_time() - tb;
		uint32_t b[4];
		double d[4];
		const int n = peaks(np, b, d, med);
		P("sw %ld %d", (long)f, rc);
		for (int i = 0; i < n; i++) P(" %.1f %.1f", bin_khz(b[i]), d[i]);
		P("\n");
	}
	(void)alloc_for(old_log2n);
	P("sweep: %.0f ms (tuning %.0f, spectra %.0f: capture %.0f convert %.0f fft %.0f power %.0f median %.0f)\n",
	  (esp_timer_get_time() - t0) / 1e3, t_tune / 1e3, t_spec / 1e3, g_spt[0] / 1e3, g_spt[1] / 1e3, g_spt[2] / 1e3,
	  g_spt[3] / 1e3, g_spt[4] / 1e3);
}

/* valsweep <blk_hex> <reg> <from> <to> <MHz> [bursts]: at one tuning, each value of an analog register in turn (held
 * across retunes by the override), the strongest peaks; the register gets its old value back at the end. */
static void cmd_valsweep(unsigned blk, unsigned reg, unsigned from, unsigned to, uint32_t mhz, int bursts)
{
	const int old = esp_sdr_i2c_read(blk, reg);
	if (old < 0 || from > 255U || to > 255U) { P("valsweep: bad block/register/range\n"); return; }
	const unsigned old_log2n = g.log2n;
	const int rcf = esp_sdr_set_freq(mhz);
	const int64_t t0 = esp_timer_get_time();
	for (unsigned v = from; v <= to; v++) {
		const int rc = esp_sdr_rx_set_override(blk, reg, 0, v, true);
		double med;
		if (!spectrum(bursts, &med)) { P("valsweep: capture failed at %u\n", v); break; }
		uint32_t b[4];
		double d[4];
		const int n = peaks(4, b, d, med);
		P("vs %u %d %d %.1f", v, rc, (int)esp_sdr_pll_in_window(), 10.0 * log10(med));
		for (int i = 0; i < n; i++) P(" %.1f %.1f", bin_khz(b[i]), d[i]);
		P("\n");
	}
	(void)esp_sdr_rx_set_override(0, 0, 0, 0, false);
	(void)esp_sdr_i2c_write(blk, reg, (unsigned)old);
	(void)esp_sdr_set_freq(mhz);
	(void)alloc_for(old_log2n);
	P("valsweep %02x:%u %u..%u at %lu MHz (rc %d): %.0f ms, restored %02x\n", blk, reg, from, to, (unsigned long)mhz, rcf,
	  (esp_timer_get_time() - t0) / 1e3, (unsigned)esp_sdr_i2c_read(blk, reg));
}

/* adcdiv <0-3> [pulse]: BBPLL DIV_ADC set, measured (dump rate at the 80 and 16 MS/s taps, noise, spectrum peaks)
 * and restored in one call; then the rate again. */
static void cmd_adcdiv(int div, bool pulse)
{
	uint8_t r0, r1, r2, r3;
	struct esp_sdr_rx_probe p80, p16, pr;
	memset(&p80, 0, sizeof p80), memset(&p16, 0, sizeof p16), memset(&pr, 0, sizeof pr);
	const unsigned old_log2n = g.log2n;
	int rc = esp_sdr_adc_div_set(div, pulse, &r0, &r1);
	sdr_busy_wait_us(200);
	const int rc80 = esp_sdr_rx_rate_probe(0, 0x000c2040U, 3000, &p80);
	const int rc16 = esp_sdr_rx_rate_probe(1U << 16, 0x000c2040U, 3000, &p16);
	double med = 0;
	uint32_t b[4];
	double d[4];
	int np = 0;
	const bool sp = spectrum(4, &med);
	if (sp) np = peaks(4, b, d, med);
	/* 80 MS/s words: repeats of the previous I/Q (a slower ADC behind an 80 MHz engine) and lag-1 correlation */
	uint32_t rep = 0;
	double c0 = 0, c1 = 0;
	struct esp_sdr_rx_burst bu;
	const int rcb = esp_sdr_rx_capture_at(ESP_SDR_RATE_80MSPS, 4096, &bu, 0, 1000, NULL);
	if (rcb == 0) {
		int64_t si = 0;
		for (int i = 0; i < 4096; i++) si += (int32_t)(bu.words[i] << 12) >> 22;
		const double mi = si / 4096.0;
		for (int i = 1; i < 4096; i++) {
			rep += (bu.words[i] & 0xfffffU) == (bu.words[i - 1] & 0xfffffU);
			const double a = ((int32_t)(bu.words[i] << 12) >> 22) - mi, z = ((int32_t)(bu.words[i - 1] << 12) >> 22) - mi;
			c0 += a * a, c1 += a * z;
		}
	}
	const int rcr = esp_sdr_adc_div_set(-1, pulse, &r2, &r3);
	sdr_busy_wait_us(200);
	const int rcp = esp_sdr_rx_rate_probe(0, 0x000c2040U, 3000, &pr);
	(void)alloc_for(old_log2n);
	P("adcdiv %d%s: rc %d, reg4 %02x -> %02x | 80-tap %.4f MS/s (rc %d) rms %.1f DC %ld,%ld unwritten %lu | "
	  "16-tap %.4f MS/s (rc %d) rms %.1f | spectrum %s median %.1f dB:", div, pulse ? " pulse" : "", rc, r0, r1,
	  p80.rate_hz / 1e6, rc80, sqrt(p80.power), (long)p80.dc_i, (long)p80.dc_q, (unsigned long)p80.sentinels,
	  p16.rate_hz / 1e6, rc16, sqrt(p16.power), sp ? "ok" : "FAILED", sp ? 10.0 * log10(med) : 0.0);
	for (int i = 0; i < np; i++) P(" %+.1f/%.1f", bin_khz(b[i]), d[i]);
	P(" | 80 MS/s burst rc %d: %lu/4095 repeats, lag-1 corr %.3f", rcb, (unsigned long)rep, c0 > 0 ? c1 / c0 : 0.0);
	P(" | restore rc %d %02x -> %02x, 80-tap %.4f MS/s (rc %d)\n", rcr, r2, r3, pr.rate_hz / 1e6, rcp);
}

/* ---- BBPLL re-lock with a changed DIV_ADC (I2C 0x66 reg 4 bits 3:2) ----
 * rtc_clk_bbpll_configure() (ESP-IDF rtc_clk.c) with reg 4 patched: clk_ll_bbpll_set_config() writes 0x6B, then the
 * patched byte goes in while the self-calibration runs, so the PLL locks with it. CPU on the crystal meanwhile; runs
 * from IRAM with the other core parked (relock_parked()). */
/* Exported by ESP-IDF rtc_clk.c (IRAM, "public function for testing only") but not in a header. */
void rtc_clk_cpu_freq_to_xtal(int cpu_freq, int div);

/* Progress of the last re-lock, kept across a reset (RTC slow memory, not initialised at boot). */
static RTC_NOINIT_ATTR uint32_t g_rl_magic, g_rl_mark, g_rl_arg, g_rl_pu;
#define RL_MAGIC 0x52454c4bU
#define RL_MARK(m) (g_rl_mark = (m))

/* stage 1: CPU to the crystal and back; 2: + BBPLL self-calibration with ESP-IDF's bytes; 3: + reg4 patched;
 * 4: + the BBPLL powered down and up first (5: and the PHY re-initialised after, in cmd_relock()). */
static IRAM_ATTR uint8_t bbpll_relock(uint8_t reg4, int stage, uint32_t *wait_us)
{
	rtc_cpu_freq_config_t old;
	uint8_t rb = 0;
	uint32_t us = 0;
	RL_MARK(10);
	rtc_clk_cpu_freq_get_config(&old);
	rtc_clk_cpu_freq_to_xtal(40, 1);
	RL_MARK(11);
	if (stage >= 4) { /* power the BBPLL down and up (its I2C registers too), as when ESP-IDF leaves the crystal */
		clk_ll_bbpll_disable();
		esp_rom_delay_us(50);
		clk_ll_bbpll_enable();
		esp_rom_delay_us(50);
		g_rl_pu = REGI2C_READ(I2C_BBPLL, I2C_BBPLL_MODE_HF); /* the register's value after power-up */
	}
	if (stage >= 2) {
		clk_ll_bbpll_set_freq_mhz(CLK_LL_PLL_480M_FREQ_MHZ);
		clk_ll_bbpll_calibration_start();
		RL_MARK(12);
		clk_ll_bbpll_set_config(CLK_LL_PLL_480M_FREQ_MHZ, SOC_XTAL_FREQ_40M);
		RL_MARK(13);
		if (stage >= 3) REGI2C_WRITE(I2C_BBPLL, I2C_BBPLL_MODE_HF, reg4);
		RL_MARK(14);
		while (!clk_ll_bbpll_calibration_is_done() && us < 5000U) esp_rom_delay_us(1), us++;
		RL_MARK(us >= 5000U ? 16 : 15);
		esp_rom_delay_us(10);
		clk_ll_bbpll_calibration_stop();
		rb = REGI2C_READ(I2C_BBPLL, I2C_BBPLL_MODE_HF);
	}
	RL_MARK(17);
	rtc_clk_cpu_freq_set_config_fast(&old);
	RL_MARK(18);
	*wait_us = us;
	return rb;
}

/* As ESP-IDF's power management switches the CPU clock: a critical section, the other core parked in its IPC ISR
 * (IRAM), caches left on; bbpll_relock() touches no flash or PSRAM. */
static portMUX_TYPE s_rl_mux = portMUX_INITIALIZER_UNLOCKED;

static IRAM_ATTR uint8_t relock_parked(uint8_t reg4, int stage, uint32_t *us)
{
	uint8_t rb = 0;
	portENTER_CRITICAL(&s_rl_mux);
	RL_MARK(20);
	esp_ipc_isr_stall_other_cpu();
	RL_MARK(21);
	if (stage >= 1) rb = bbpll_relock(reg4, stage, us);
	esp_ipc_isr_release_other_cpu();
	portEXIT_CRITICAL(&s_rl_mux);
	return rb;
}

/* Rates at the 80 and 16 MS/s taps, noise, 80 MS/s sample repeats and lag-1 correlation, spectrum peaks, CPU clock. */
static int adc_measure(char *o, int len)
{
	struct esp_sdr_rx_probe p80, p16;
	memset(&p80, 0, sizeof p80), memset(&p16, 0, sizeof p16);
	const int64_t t0 = esp_timer_get_time();
	const uint32_t c0 = esp_cpu_get_cycle_count();
	sdr_busy_wait_us(10000);
	const double cpu_mhz = (double)(esp_cpu_get_cycle_count() - c0) / (double)(esp_timer_get_time() - t0);
	const int rc80 = esp_sdr_rx_rate_probe(0, 0x000c2040U, 3000, &p80);
	const int rc16 = esp_sdr_rx_rate_probe(1U << 16, 0x000c2040U, 3000, &p16);
	uint32_t rep = 0;
	double c00 = 0, c01 = 0;
	struct esp_sdr_rx_burst bu;
	const int rcb = esp_sdr_rx_capture_at(ESP_SDR_RATE_80MSPS, 4096, &bu, 0, 1000, NULL);
	if (rcb == 0) {
		int64_t si = 0;
		for (int i = 0; i < 4096; i++) si += (int32_t)(bu.words[i] << 12) >> 22;
		const double mi = si / 4096.0;
		for (int i = 1; i < 4096; i++) {
			rep += (bu.words[i] & 0xfffffU) == (bu.words[i - 1] & 0xfffffU);
			const double a = ((int32_t)(bu.words[i] << 12) >> 22) - mi, z = ((int32_t)(bu.words[i - 1] << 12) >> 22) - mi;
			c00 += a * a, c01 += a * z;
		}
	}
	const unsigned old_log2n = g.log2n;
	double med = 0;
	uint32_t b[4];
	double d[4];
	const bool sp = spectrum(4, &med);
	const int np = sp ? peaks(4, b, d, med) : 0;
	(void)alloc_for(old_log2n);
	int k = snprintf(o, len, "cpu %.1f MHz, 80-tap %.4f MS/s (rc %d) rms %.1f, 16-tap %.4f MS/s (rc %d) rms %.1f, "
			 "80 MS/s burst rc %d %lu/4095 repeats corr %.3f, spectrum %s median %.1f dB:", cpu_mhz,
			 p80.rate_hz / 1e6, rc80, sqrt(p80.power), p16.rate_hz / 1e6, rc16, sqrt(p16.power), rcb,
			 (unsigned long)rep, c00 > 0 ? c01 / c00 : 0.0, sp ? "ok" : "FAILED", sp ? 10.0 * log10(med) : 0.0);
	for (int i = 0; i < np && k < len; i++) k += snprintf(o + k, len - k, " %+.1f/%.1f", bin_khz(b[i]), d[i]);
	return k;
}

static char g_relock_res[1024];

/* relock <div 0-3>: re-lock the BBPLL with DIV_ADC = div, retune, measure; re-lock back to the boot byte, retune,
 * measure. Results also kept for `relockres` (the USB console runs from the BBPLL and may drop). */
static void cmd_relock(int div, int stage)
{
	if (div < 0 || div > 3 || stage < 0 || stage > 5) { P("relock: div 0..3, stage 0..5\n"); return; }
	g_rl_pu = 0xffffU;
	g_rl_magic = RL_MAGIC, g_rl_arg = (uint32_t)(div | stage << 4);
	RL_MARK(1);
	const uint32_t mhz = esp_sdr_get_freq();
	const uint8_t boot = REGI2C_READ(I2C_BBPLL, I2C_BBPLL_MODE_HF);
	const uint8_t want = (uint8_t)((boot & ~0x0cU) | ((unsigned)div << 2));
	char *o = g_relock_res;
	const int len = sizeof g_relock_res;
	uint32_t s1 = 0, s2 = 0;
	uint8_t rb1 = 0, rb2 = 0;

	RL_MARK(2);
	rb1 = relock_parked(want, stage, &s1);
	RL_MARK(4);
	sdr_busy_wait_us(2000);
	int phy1 = -1;
	if (stage >= 5) { /* the radio calibration again, as at boot, on the re-locked PLL */
		(void)esp_sdr_phy_reinit();
		phy1 = REGI2C_READ(I2C_BBPLL, I2C_BBPLL_MODE_HF);
	}
	const int rt1 = esp_sdr_set_freq(mhz);
	int k = snprintf(o, len, "relock div %d stage %d: reg4 %02x -> wrote %02x, read %02x, calibration %lu us%s, retune %d, "
			 "reg4 after power-up %s%02lx, after PHY init %s%02x\n  ", div, stage, boot, want, rb1, (unsigned long)s1,
			 s1 >= 5000U ? " (TIMED OUT)" : "", rt1, g_rl_pu > 0xffU ? "n/a " : "", (unsigned long)(g_rl_pu & 0xffU),
			 phy1 < 0 ? "n/a " : "", phy1 < 0 ? 0 : phy1);
	k += adc_measure(o + k, len - k);
	RL_MARK(5);

	if (stage >= 2) rb2 = relock_parked(boot, stage, &s2);
	RL_MARK(6);
	sdr_busy_wait_us(2000);
	if (stage >= 5) {
		(void)esp_sdr_phy_reinit();
	}
	const int rt2 = esp_sdr_set_freq(mhz);
	k += snprintf(o + k, len - k, "\n  restored: wrote %02x, read %02x, calibration %lu us, retune %d\n  ", boot, rb2,
		      (unsigned long)s2, rt2);
	k += adc_measure(o + k, len - k);
	snprintf(o + k, len - k, "\n");
	RL_MARK(7);
	P("%s", g_relock_res);
}

/* capscan <MHz> [r2_hex|-1 [r7_hex|-1]]: tune (vendor calibration), optionally force RF PLL 0x62 reg 2 (bits other than
 * bit 4) / reg 7, then step the 9-bit VCO capacitor code (0x62 reg 1 = cap[7:0], reg 2 bit 4 = cap[8]; manual-cap mode is
 * 0x62 reg 11 bit 6, already set after tuning) through 0..511 and read the VCO-window status (0x62 reg 12 bits 3:2: 0 in,
 * 1 below, 2 above) after each; the tuning is redone at the end. Prints the runs of equal status. */
static void cmd_capscan(uint32_t mhz, int r2, int r7, int xb, int xr, int xv)
{
	const int rc = esp_sdr_set_freq(mhz);
	const int xold = xb > 0 ? esp_sdr_i2c_read((unsigned)xb, (unsigned)xr) : -1;
	if (xb > 0) (void)esp_sdr_i2c_write((unsigned)xb, (unsigned)xr, (unsigned)xv);
	const int c1 = esp_sdr_i2c_read(0x62, 1), c2 = esp_sdr_i2c_read(0x62, 2), c7 = esp_sdr_i2c_read(0x62, 7),
		  c11 = esp_sdr_i2c_read(0x62, 11), st0 = esp_sdr_i2c_read(0x62, 12);
	const unsigned base2 = (unsigned)(r2 >= 0 ? r2 : c2) & ~0x10U;
	if (r7 >= 0) (void)esp_sdr_i2c_write(0x62, 7, (unsigned)r7);
	static char map[513];
	unsigned in_lo = 999, in_hi = 0, n_in = 0;
	for (unsigned c = 0; c < 512; c++) {
		(void)esp_sdr_i2c_write(0x62, 2, base2 | ((c >> 8) << 4));
		(void)esp_sdr_i2c_write(0x62, 1, c & 0xFFU);
		sdr_busy_wait_us(40);
		const int st = (esp_sdr_i2c_read(0x62, 12) >> 2) & 3;
		map[c] = (char)('0' + st);
		if (st == 0) { n_in++; if (c < in_lo) in_lo = c; in_hi = c; }
	}
	map[512] = 0;
	const int r7a = esp_sdr_i2c_read(0x62, 7);
	if (xb > 0) {
		P("capscan extra %02x:%u = %02x (was %02x); ", xb, xr, xv, xold);
		(void)esp_sdr_i2c_write((unsigned)xb, (unsigned)xr, (unsigned)xold);
	}
	(void)esp_sdr_set_freq(mhz);
	P("capscan %lu MHz (rc %d, vendor cap %03x r2 %02x r7 %02x r11 %02x st %02x; r2 base %02x r7 %s%02x, r7 after %02x): "
	  "%u in window", (unsigned long)mhz, rc, ((c2 >> 4) & 1) << 8 | c1, c2, c7, c11, st0, base2,
	  r7 < 0 ? "-" : "", r7 < 0 ? 0 : r7, r7a, n_in);
	if (n_in) P(" (%03x..%03x)", in_lo, in_hi);
	P("\n  ");
	for (unsigned c = 0; c < 512;) {
		unsigned e = c;
		while (e + 1 < 512 && map[e + 1] == map[c]) e++;
		P("%03x-%03x:%c ", c, e, map[c]);
		c = e + 1;
	}
	P("\n");
}

/* SDM word of the RF PLL (0x63:3/4/5): f_pll = 30 MHz x (32 + W / 65536) (eSpDR RADIO.md; matches the readback). */
static uint32_t sdm_read(void)
{
	return (uint32_t)esp_sdr_i2c_read(0x63, 3) << 16 | (uint32_t)esp_sdr_i2c_read(0x63, 4) << 8 |
	       (uint32_t)esp_sdr_i2c_read(0x63, 5);
}

/* mode 0: the vendor latch bracket (0x63:0 = 07, W hi/mid/lo, 0x63:0 = 17); 1: hi/mid/lo, no bracket; 2: lo byte only
 * (eSpDR issue #3: ~3 us, loop undisturbed); 3: mid + lo, no bracket. */
static void sdm_write(uint32_t w, int mode)
{
	if (mode == 0) (void)esp_sdr_i2c_write(0x63, 0, 0x07);
	if (mode <= 1) (void)esp_sdr_i2c_write(0x63, 3, (w >> 16) & 0xFFU);
	if (mode != 2) (void)esp_sdr_i2c_write(0x63, 4, (w >> 8) & 0xFFU);
	(void)esp_sdr_i2c_write(0x63, 5, w & 0xFFU);
	if (mode == 0) (void)esp_sdr_i2c_write(0x63, 0, 0x17);
}

/* PLL SDM step (in words) for an LO change of hz at the current path (the divided path runs the PLL at 6/5). */
static int32_t sdm_words(double hz)
{
	return (int32_t)lround(hz * (esp_sdr_get_freq() < esp_sdr_get_lo_split() ? 1.2 : 1.0) * 65536.0 / 30e6);
}

/* sdmjump <cal_MHz> <target_kHz> [mode]: calibrate (cap code) at cal, then move only the SDM word to the target LO and
 * look: window status and the spectrum's peaks. Shows how far one cap code pulls while staying locked. */
static void cmd_sdmjump(uint32_t cal, long target_khz, int mode)
{
	const unsigned old_log2n = g.log2n;
	const int rc = esp_sdr_set_freq(cal);
	const uint32_t w0 = sdm_read();
	const int32_t dw = sdm_words(((double)target_khz - cal * 1000.0) * 1000.0);
	const uint32_t w1 = (uint32_t)((int32_t)w0 + dw);
	const int cap = ((esp_sdr_i2c_read(0x62, 2) >> 4) & 1) << 8 | esp_sdr_i2c_read(0x62, 1);
	sdm_write(w1, mode);
	sdr_busy_wait_us(1000);
	const int st = (esp_sdr_i2c_read(0x62, 12) >> 2) & 3;
	const uint32_t wr = sdm_read();
	double med;
	const bool ok = spectrum(4, &med);
	(void)esp_sdr_set_freq(cal);
	(void)alloc_for(old_log2n);
	if (!ok) { P("sdmjump: capture failed\n"); return; }
	uint32_t b[12];
	double d[12];
	const int n = peaks(12, b, d, med);
	P("sdmjump cal %lu MHz (rc %d, cap %03x, W %06lx) -> %.3f MHz (W %06lx, read %06lx) mode %d: status %d;", (unsigned long)cal,
	  rc, cap, (unsigned long)w0, target_khz / 1000.0, (unsigned long)w1, (unsigned long)wr, mode, st);
	for (int i = 0; i < n; i++) P(" %+8.1f kHz %5.1f dB%s", bin_khz(b[i]), d[i], i + 1 < n ? "," : "");
	P("\n");
}

/* Offset folded into the 16 MS/s band, [-8000, 8000) kHz. */
static double fold16(double khz)
{
	double r = fmod(khz + 8000.0, 16000.0);
	if (r < 0) r += 16000.0;
	return r - 8000.0;
}

/* dB over the median of the strongest 3-bin sum within +-5 bins (+-20 kHz) of an offset. */
static double comb_db(double off_khz, double med)
{
	const int c = (int)lround(off_khz * (SP_N / 16e3)) + (int)(SP_N / 2U);
	double best = 0;
	for (int d = -5; d <= 5; d++) {
		const int q = c + d;
		if (q > 0 && q + 1 < (int)SP_N) best = fmax(best, (double)g_sp[q - 1] + g_sp[q] + g_sp[q + 1]);
	}
	return best > 0 ? 10.0 * log10(best / (3.0 * med)) : -99.0;
}

/* vcof <cal_MHz> <cap_hex|-1> <r2_hex|-1> <from_kHz> <to_kHz> <step_kHz> [blk reg val]x0..4: VCO edge test.
 * Calibrate at cal (vendor, run it on the direct path), write the extra registers, force the 9-bit cap code (0x62 r1,
 * r2 bit 4) and the other bits of 0x62 r2, then move only the SDM word over from..to. The reference is the crystal comb
 * (8 MHz-spaced lines; 40 MHz harmonics fold mod 16 MHz to -T and 8000-T kHz): locked means both lines sit at the
 * predicted offsets. When the PLL cannot follow, the VCO rails and the comb stops moving; the strongest peak then gives
 * the rail frequency mod 8 MHz. Prints per step: status, the comb dB at both predicted offsets, the two strongest peaks.
 * Everything is restored and the tuning redone at the end. */
static bool g_vcof_hold; /* vcohold: leave the forced state in place (undo with freq) */

static void cmd_vcof(uint32_t cal, int cap, int r2, long from, long to, long step, const int *xb, const int *xr,
		     const int *xv, int nx)
{
	if (step == 0 || (step > 0) != (to >= from)) { P("vcof: bad range\n"); return; }
	const unsigned old_log2n = g.log2n;
	const int rc = esp_sdr_set_freq(cal);
	const uint32_t w0 = sdm_read();
	const int o1 = esp_sdr_i2c_read(0x62, 1), o2 = esp_sdr_i2c_read(0x62, 2);
	int old[4];
	for (int i = 0; i < nx; i++) {
		old[i] = esp_sdr_i2c_read((unsigned)xb[i], (unsigned)xr[i]);
		(void)esp_sdr_i2c_write((unsigned)xb[i], (unsigned)xr[i], (unsigned)xv[i]);
	}
	if (cap >= 0 || r2 >= 0) {
		const unsigned c = cap >= 0 ? (unsigned)cap : (((unsigned)o2 >> 4) & 1U) << 8 | (unsigned)o1;
		const unsigned base = (unsigned)(r2 >= 0 ? r2 : o2) & ~0x10U;
		(void)esp_sdr_i2c_write(0x62, 2, base | ((c >> 8) & 1U) << 4);
		(void)esp_sdr_i2c_write(0x62, 1, c & 0xFFU);
	}
	sdr_busy_wait_us(200);
	const int f1 = esp_sdr_i2c_read(0x62, 1), f2 = esp_sdr_i2c_read(0x62, 2);
	P("vcof cal %lu MHz (rc %d, vendor cap %03x r2 %02x, W %06lx): cap %03x r2 %02x", (unsigned long)cal, rc,
	  ((o2 >> 4) & 1) << 8 | o1, o2, (unsigned long)w0, ((f2 >> 4) & 1) << 8 | f1, f2);
	for (int i = 0; i < nx; i++)
		P(", %02x:%d=%02x (was %02x, reads %02x)", xb[i], xr[i], xv[i], old[i],
		  esp_sdr_i2c_read((unsigned)xb[i], (unsigned)xr[i]));
	P("\n");
	for (long t = from; step > 0 ? t <= to : t >= to; t += step) {
		sdm_write((uint32_t)((int32_t)w0 + sdm_words(((double)t - cal * 1000.0) * 1000.0)), 1);
		sdr_busy_wait_us(300);
		const int st = (esp_sdr_i2c_read(0x62, 12) >> 2) & 3;
		double med;
		if (!spectrum(4, &med)) { P("vcof: capture failed at %ld\n", t); break; }
		const double a = fold16(-(double)t), b = fold16(8000.0 - (double)t);
		uint32_t pb[4];
		double pd[4];
		const int n = peaks(4, pb, pd, med);
		P("vf %ld %d %.1f %.1f %.1f %.1f |", t, st, a, comb_db(a, med), b, comb_db(b, med));
		for (int i = 0; i < n; i++) P(" %.1f %.1f", bin_khz(pb[i]), pd[i]);
		P("\n");
	}
	if (g_vcof_hold) { (void)alloc_for(old_log2n); return; }
	for (int i = nx - 1; i >= 0; i--) (void)esp_sdr_i2c_write((unsigned)xb[i], (unsigned)xr[i], (unsigned)old[i]);
	(void)esp_sdr_i2c_write(0x62, 2, (unsigned)o2);
	(void)esp_sdr_i2c_write(0x62, 1, (unsigned)o1);
	(void)esp_sdr_set_freq(cal);
	(void)alloc_for(old_log2n);
}


/* bpow <ms> [thr_dB]: gapless 16 MS/s stream at the current tuning (also a vcohold one), power in 64-sample (4 us)
 * blocks. Reference = median block power of the first 4096 samples' visit; blocks over it by thr dB (default 6) are
 * loud. Reports the block-power distribution, bursts (runs of loud blocks, gaps <= 2 blocks merged), the first burst
 * start times, and from up to 1024 stored 128-sample chunks of loud blocks (and 256 of quiet ones): the 1 MHz band
 * spectrum of loud minus quiet, and the normalised lag correlation at 13, 37, 51 and 64 samples (Wi-Fi OFDM: the
 * symbol is 3.2 us + 0.8 us cyclic prefix, 51.2 samples; the short preamble repeats every 12.8). Receive only. */
#define BP_B 64U
#define BP_CH 128U
#define BP_NL 512U
#define BP_NQ 128U
static struct {
	uint16_t *pw;
	uint32_t nb, cap, ref, thr_mul256;
	int32_t di, dq;
	bool have_dc;
	uint32_t part_n, part_p;
	uint32_t *ch;	/* loud chunks then quiet chunks */
	uint32_t nl, nq, quiet_every, loud_seen, copies;	/* copies: this call's, at most 4 (PSRAM writes are slow) */
} g_bp;

static int IRAM_ATTR bp_sink(void *user, const uint32_t *w, size_t count)
{
	(void)user;
	size_t i = 0;
	if (!g_bp.have_dc) {
		int64_t si = 0, sq = 0;
		const size_t m = count < 4096U ? count : 4096U;
		for (size_t k = 0; k < m; k++) si += (int32_t)(w[k] << 12) >> 22, sq += (int32_t)(w[k] << 22) >> 22;
		g_bp.di = (int32_t)(si / (int64_t)m), g_bp.dq = (int32_t)(sq / (int64_t)m);
		/* reference: median of this visit's block powers (simple selection over at most 64 blocks) */
		uint32_t tmp[64], nt = 0;
		for (size_t b = 0; b + BP_B <= m && nt < 64U; b += BP_B, nt++) {
			uint32_t p = 0;
			for (size_t k = b; k < b + BP_B; k += 4) {
				const int32_t a = ((int32_t)(w[k] << 12) >> 22) - g_bp.di, c = ((int32_t)(w[k] << 22) >> 22) - g_bp.dq;
				p += (uint32_t)(a * a + c * c);
			}
			tmp[nt] = p;
		}
		for (uint32_t x = 0; x < nt; x++)
			for (uint32_t y = x + 1; y < nt; y++)
				if (tmp[y] < tmp[x]) { const uint32_t t = tmp[x]; tmp[x] = tmp[y]; tmp[y] = t; }
		g_bp.ref = nt ? tmp[nt / 2] : 1U;
		if (g_bp.ref == 0) g_bp.ref = 1;
		g_bp.have_dc = true;
	}
	const uint64_t lim = (uint64_t)g_bp.ref * g_bp.thr_mul256 >> 8;
	const int32_t di = g_bp.di, dq = g_bp.dq;
	g_bp.copies = 0;
	while (i < count) {
		if (g_bp.part_n == 0 && i + BP_B <= count) { /* a whole block */
			uint32_t p = 0;
			const uint32_t *q = w + i;
			for (unsigned k = 0; k < BP_B; k += 4) { /* every 4th sample: the stream allows ~8 cycles a sample */
				const uint32_t v = q[k];
				const int32_t a = ((int32_t)(v << 12) >> 22) - di, c = ((int32_t)(v << 22) >> 22) - dq;
				p += (uint32_t)(a * a + c * c);
			}
			g_bp.part_p = p, g_bp.part_n = BP_B, i += BP_B;
		} else {
			if ((g_bp.part_n & 3U) == 0) {
				const int32_t a = ((int32_t)(w[i] << 12) >> 22) - di, c = ((int32_t)(w[i] << 22) >> 22) - dq;
				g_bp.part_p += (uint32_t)(a * a + c * c);
			}
			i++;
			if (++g_bp.part_n < BP_B) continue;
		}
		if (g_bp.nb < g_bp.cap) {
			const uint32_t p = g_bp.part_p;
			g_bp.pw[g_bp.nb] = (uint16_t)(p > 65535U ? 65535U : p);
			const size_t st = i - BP_B; /* this block's start in w, when it lies wholly in this call */
			if (i >= BP_B && st + BP_CH <= count) {
				if (p > lim) {
					if (g_bp.nl < BP_NL && g_bp.copies < 4U && (g_bp.loud_seen++ & 3U) == 0)
						memcpy(g_bp.ch + (size_t)g_bp.nl++ * BP_CH, w + st, BP_CH * 4U), g_bp.copies++;
				} else if (g_bp.nq < BP_NQ && g_bp.copies < 4U && g_bp.nb % g_bp.quiet_every == 0)
					memcpy(g_bp.ch + (size_t)(BP_NL + g_bp.nq++) * BP_CH, w + st, BP_CH * 4U), g_bp.copies++;
			}
			g_bp.nb++;
		}
		g_bp.part_n = 0, g_bp.part_p = 0;
	}
	return 0;
}


static void bp_chunk_stats(const uint32_t *ch, uint32_t n, double *band, double *corr)
{
	static float re[BP_CH], im[BP_CH], ct[BP_CH], st[BP_CH];
	for (unsigned k = 0; k < BP_CH; k++) ct[k] = cosf(2.0f * (float)M_PI * k / BP_CH), st[k] = sinf(2.0f * (float)M_PI * k / BP_CH);
	static const unsigned lags[4] = {13, 37, 51, 64};
	for (int b = 0; b < 16; b++) band[b] = 0;
	for (int l = 0; l < 4; l++) corr[l] = 0;
	for (uint32_t c = 0; c < n; c++) {
		const uint32_t *w = ch + (size_t)c * BP_CH;
		int64_t si = 0, sq = 0;
		for (unsigned k = 0; k < BP_CH; k++) si += (int32_t)(w[k] << 12) >> 22, sq += (int32_t)(w[k] << 22) >> 22;
		for (unsigned k = 0; k < BP_CH; k++) {
			re[k] = (float)(((int32_t)(w[k] << 12) >> 22) - si / (int)BP_CH);
			im[k] = (float)(((int32_t)(w[k] << 22) >> 22) - sq / (int)BP_CH);
		}
		for (int l = 0; l < 4; l++) {
			const unsigned L = lags[l];
			double xr = 0, xi = 0, e0 = 0, e1 = 0;
			for (unsigned k = 0; k + L < BP_CH; k++) {
				xr += re[k] * re[k + L] + im[k] * im[k + L], xi += im[k] * re[k + L] - re[k] * im[k + L];
				e0 += re[k] * re[k] + im[k] * im[k], e1 += re[k + L] * re[k + L] + im[k + L] * im[k + L];
			}
			corr[l] += sqrt(xr * xr + xi * xi) / (sqrt(e0 * e1) + 1e-9) / n;
		}
		for (unsigned f = 0; f < BP_CH; f++) { /* DFT bin f = (f - 64) * 125 kHz, Hann window */
			float ar = 0, ai = 0;
			const unsigned fb = (f + BP_CH / 2U) & (BP_CH - 1U);
			for (unsigned k = 0; k < BP_CH; k++) {
				const float wv = 0.5f - 0.5f * ct[k];
				const unsigned q = (fb * k) & (BP_CH - 1U);
				ar += wv * (re[k] * ct[q] + im[k] * st[q]), ai += wv * (im[k] * ct[q] - re[k] * st[q]);
			}
			band[f / 8U] += (ar * ar + ai * ai) / n;
		}
	}
}

static void cmd_bpow(unsigned ms, double thr_db)
{
	if (ms < 10U || ms > 2500U) { P("bpow: 10..2500 ms\n"); return; }
	P("bpow: free PSRAM %u, largest %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
	  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
	const uint32_t total = ms * 16000U;
	free(g_bp.pw);
	g_bp.pw = heap_caps_malloc((total / BP_B + 4U) * 2U, MALLOC_CAP_SPIRAM);
	if (g_bp.ch == NULL) g_bp.ch = heap_caps_malloc((size_t)(BP_NL + BP_NQ) * BP_CH * 4U, MALLOC_CAP_SPIRAM);
	if (g_bp.pw == NULL || g_bp.ch == NULL) { P("bpow: no memory\n"); return; }
	g_bp.cap = total / BP_B, g_bp.nb = 0, g_bp.have_dc = false, g_bp.part_n = g_bp.part_p = 0, g_bp.nl = g_bp.nq = 0, g_bp.loud_seen = 0;
	g_bp.thr_mul256 = (uint32_t)lround(256.0 * pow(10.0, thr_db / 10.0));
	g_bp.quiet_every = g_bp.cap / BP_NQ > 1U ? g_bp.cap / BP_NQ : 1U;
	const int c1 = esp_sdr_i2c_read(0x62, 1), c2 = esp_sdr_i2c_read(0x62, 2);
	const uint32_t w0 = sdm_read();
	struct esp_sdr_rx_stream_stats st;
	const int rc = esp_sdr_rx_stream(ESP_SDR_RATE_16MSPS, 1024, total, bp_sink, NULL, &st);
	const int c1b = esp_sdr_i2c_read(0x62, 1), c2b = esp_sdr_i2c_read(0x62, 2);
	const uint32_t w1 = sdm_read();
	const uint32_t nb = g_bp.nb;
	P("bpow %u ms at %lu MHz: rc %d, %lu blocks, cap %03x r2 %02x W %06lx (after %03x %02x %06lx), dc %ld %ld, ref %lu, thr %.1f dB\n",
	  ms, (unsigned long)esp_sdr_get_freq(), rc, (unsigned long)nb, ((c2 >> 4) & 1) << 8 | c1, c2, (unsigned long)w0,
	  ((c2b >> 4) & 1) << 8 | c1b, c2b, (unsigned long)w1, (long)g_bp.di, (long)g_bp.dq, (unsigned long)g_bp.ref, thr_db);
	if (nb < 100U) return;
	static uint32_t hb[200]; /* block power in 0.25 dB bins of 10 log10(p + 1) */
	memset(hb, 0, sizeof hb);
	for (uint32_t b = 0; b < nb; b++) {
		const int k = (int)(40.0f * log10f((float)g_bp.pw[b] + 1.0f));
		hb[k < 0 ? 0 : k > 199 ? 199 : k]++;
	}
	double pct[5];
	const double want[5] = {0.5, 0.9, 0.99, 0.999, 1.0};
	for (int j = 0; j < 5; j++) {
		uint32_t acc = 0, k = 0;
		const uint32_t need = (uint32_t)(want[j] * nb) < nb ? (uint32_t)(want[j] * nb) : nb - 1U;
		while (k < 199U && acc + hb[k] <= need) acc += hb[k++];
		pct[j] = k / 4.0;
	}
	const double med = pow(10.0, pct[0] / 10.0);
	const double lim = med * pow(10.0, thr_db / 10.0);
	P("  block power dB over median %.0f: p90 %.1f p99 %.1f p99.9 %.1f max %.1f\n", med, pct[1] - pct[0], pct[2] - pct[0],
	  pct[3] - pct[0], pct[4] - pct[0]);
	{
		double sum = 0, s1 = 0, s2 = 0;
		uint32_t n1 = 0;
		for (uint32_t b = 0; b < nb; b++) sum += g_bp.pw[b];
		for (uint32_t b = 0; b + 250U <= nb; b += 250U, n1++) { /* 1 ms means */
			double m1 = 0;
			for (uint32_t k = b; k < b + 250U; k++) m1 += g_bp.pw[k];
			m1 /= 250.0, s1 += m1, s2 += m1 * m1;
		}
		const double mu = s1 / n1, sdv = sqrt(fmax(0.0, s2 / n1 - mu * mu));
		P("  mean %.2f (%.2f dB over median), 1 ms means: sd/mean %.4f\n", sum / nb, 10 * log10(sum / nb / med), sdv / mu);
	}
	uint32_t o3 = 0, o6 = 0, o10 = 0, o20 = 0;
	for (uint32_t b = 0; b < nb; b++) {
		const double p = g_bp.pw[b];
		o3 += p > med * 2.0, o6 += p > med * 3.98, o10 += p > med * 10.0, o20 += p > med * 100.0;
	}
	P("  over +3 dB %.3f%%, +6 %.3f%%, +10 %.3f%%, +20 %.4f%% of blocks\n", 100.0 * o3 / nb, 100.0 * o6 / nb, 100.0 * o10 / nb,
	  100.0 * o20 / nb);
	/* bursts over thr (relative to the median), gaps of <= 2 blocks merged */
	uint32_t nbur = 0, hist[6] = {0}, longest = 0, first[24];
	double peakdb[24];
	for (uint32_t b = 0; b < nb;) {
		if (g_bp.pw[b] <= lim) { b++; continue; }
		uint32_t e = b, gap = 0;
		double pk = 0;
		for (uint32_t k = b; k < nb && gap <= 2U; k++) {
			if (g_bp.pw[k] > lim) e = k, gap = 0, pk = fmax(pk, g_bp.pw[k]); else gap++;
		}
		const uint32_t len_us = (e - b + 1U) * 4U;
		hist[len_us < 20 ? 0 : len_us < 100 ? 1 : len_us < 300 ? 2 : len_us < 1000 ? 3 : len_us < 3000 ? 4 : 5]++;
		if (len_us > longest) longest = len_us;
		if (nbur < 24U) first[nbur] = b, peakdb[nbur] = 10 * log10(pk / med);
		nbur++;
		b = e + 1U;
	}
	P("  bursts over +%.1f dB: %lu; length <20 us %lu, <100 %lu, <300 %lu, <1 ms %lu, <3 ms %lu, longer %lu; longest %lu us\n  starts (ms/peak dB):",
	  thr_db, (unsigned long)nbur, (unsigned long)hist[0], (unsigned long)hist[1], (unsigned long)hist[2],
	  (unsigned long)hist[3], (unsigned long)hist[4], (unsigned long)hist[5], (unsigned long)longest);
	for (uint32_t k = 0; k < nbur && k < 24U; k++) P(" %.2f/%.0f", first[k] * 0.004, peakdb[k]);
	P("\n");
	/* fold at the Wi-Fi beacon interval, 100 TU = 102.4 ms = 25600 blocks, and at 97.3 ms (24325 blocks) as a control:
	 * 256 phase bins, block power clipped at +10 dB (the 4 us glitches), z of the best bin against the bins' spread */
	for (int f = 0; f < 2; f++) {
		const uint32_t per = f == 0 ? 25600U : 24325U;
		if (nb < 2U * per) break;
		static double fb[256];
		static uint32_t fc[256];
		memset(fb, 0, sizeof fb), memset(fc, 0, sizeof fc);
		const double clip = med * 10.0;
		for (uint32_t b = 0; b < nb; b++) {
			const uint32_t k = (uint32_t)((uint64_t)(b % per) * 256U / per);
			fb[k] += fmin((double)g_bp.pw[b], clip), fc[k]++;
		}
		static double v[256];
		double m = 0, sd = 0, best = -1;
		int bi = 0;
		for (int k = 0; k < 256; k++) v[k] = fb[k] / (fc[k] ? fc[k] : 1), m += v[k] / 256;
		for (int k = 0; k < 256; k++) sd += (v[k] - m) * (v[k] - m) / 255;
		sd = sqrt(sd);
		for (int k = 0; k < 256; k++) if (v[k] > best) best = v[k], bi = k;
		double second = -1;
		for (int k = 0; k < 256; k++) if (abs(k - bi) > 2 && abs(k - bi) < 254 && v[k] > second) second = v[k];
		P("  fold %.1f ms (%lu periods): best bin %d (%.2f ms) +%.3f dB, z %.1f; next best z %.1f\n", per * 0.004,
		  (unsigned long)(nb / per), bi, bi * per * 0.004 / 256, 10 * log10(best / m), (best - m) / (sd + 1e-12),
		  (second - m) / (sd + 1e-12));
	}
	double bl[16], bq[16], cl[4], cq[4];
	if (g_bp.nl >= 4U && g_bp.nq >= 4U) {
		bp_chunk_stats(g_bp.ch, g_bp.nl, bl, cl);
		bp_chunk_stats(g_bp.ch + (size_t)BP_NL * BP_CH, g_bp.nq, bq, cq);
		P("  %lu loud / %lu quiet chunks; loud-quiet dB per 1 MHz band from -8 MHz:", (unsigned long)g_bp.nl, (unsigned long)g_bp.nq);
		for (int b = 0; b < 16; b++) P(" %.1f", 10 * log10((bl[b] + 1e-9) / (bq[b] + 1e-9)));
		P("\n  lag corr loud (quiet): 13 %.3f (%.3f), 37 %.3f (%.3f), 51 %.3f (%.3f), 64 %.3f (%.3f)\n", cl[0], cq[0], cl[1],
		  cq[1], cl[2], cq[2], cl[3], cq[3]);
	} else P("  %lu loud / %lu quiet chunks: too few for spectra\n", (unsigned long)g_bp.nl, (unsigned long)g_bp.nq);
	free(g_bp.pw), g_bp.pw = NULL;
}

static uint32_t g_ls_w[2], g_ls_cyc[2];
static int g_ls_mode;

static void ls_hook(int i)
{
	const uint32_t c0 = bf_cycles();
	sdm_write(g_ls_w[i], g_ls_mode);
	g_ls_cyc[i] = bf_cycles() - c0;
}

/* lostep <MHz> <tone_kHz> <step_kHz> <mode> [B [blk reg val]]: tune, optionally set one analog register (restored
 * after), stream 2^16 samples (4.1 ms) at 16 MS/s and, a quarter in, step the LO by step_kHz writing only the SDM word
 * (mode as sdm_write). The tone near tone_kHz is followed by its instantaneous frequency over B-sample blocks (mixed
 * down to DC, boxcar): prints the write time, the onset, the mean/rms before and after, and the transient from 10
 * blocks before the onset (kHz relative to the final value, then |z| relative to before). */
static float *g_ls_f, *g_ls_a;

static void cmd_lostep(uint32_t mhz, double tone_khz, double step_khz, int mode, unsigned B, int xb, int xr, int xv)
{
	const unsigned old_log2n = g.log2n, log2n = 16;
	if (B < 8U || B > 256U) B = 32U;
	const uint32_t n = 1UL << log2n, nb = n / B;
	if (g_ls_f == NULL) {
		g_ls_f = heap_caps_malloc(8192U * sizeof(float), MALLOC_CAP_SPIRAM);
		g_ls_a = heap_caps_malloc(8192U * sizeof(float), MALLOC_CAP_SPIRAM);
		if (g_ls_f == NULL || g_ls_a == NULL) { P("lostep: no memory\n"); return; }
	}
	if (!alloc_for(log2n)) return;
	const int rc = esp_sdr_set_freq(mhz);
	const int xold = xb > 0 ? esp_sdr_i2c_read((unsigned)xb, (unsigned)xr) : -1;
	if (xb > 0) {
		(void)esp_sdr_i2c_write((unsigned)xb, (unsigned)xr, (unsigned)xv);
		sdr_busy_wait_us(2000);
	}
	const uint32_t w0 = sdm_read();
	g_ls_w[0] = (uint32_t)((int32_t)w0 + sdm_words(step_khz * 1000.0));
	g_ls_mode = mode;
	g_ls_cyc[0] = 0;
	g_hook.n = 1, g_hook.done = 0, g_hook.at[0] = n / 4U, g_hook.fn = ls_hook;
	struct esp_sdr_rx_stream_stats st;
	const int crc = capture(&st);
	g_hook.n = 0;
	const int stat = (esp_sdr_i2c_read(0x62, 12) >> 2) & 3;
	const uint32_t wr = sdm_read();
	if (xb > 0) (void)esp_sdr_i2c_write((unsigned)xb, (unsigned)xr, (unsigned)xold);
	(void)esp_sdr_set_freq(mhz);
	if (crc != 0) { P("lostep: capture %d\n", crc); (void)alloc_for(old_log2n); return; }
	/* block phasors of the tone mixed to DC */
	const double fmix = tone_khz - step_khz / 2.0; /* midway: the tone sits at +-step/2 before and after */
	const double fs = g_fs, wstep = -2.0 * M_PI * fmix * 1e3 / fs;
	double cr = 1, ci = 0;
	const double sr = cos(wstep), si = sin(wstep);
	float zr_prev = 0, zi_prev = 0;
	for (uint32_t bk = 0; bk < nb; bk++) {
		double ar = 0, ai = 0;
		for (uint32_t j = 0; j < B; j++) {
			int32_t a, b;
			sample_at(bk * B + j, &a, &b);
			ar += a * cr - b * ci;
			ai += a * ci + b * cr;
			const double t = cr * sr - ci * si;
			ci = cr * si + ci * sr, cr = t;
		}
		const double m = 1.0 / hypot(cr, ci);
		cr *= m, ci *= m;
		const float zr = (float)ar, zi = (float)ai;
		g_ls_a[bk] = hypotf(zr, zi);
		g_ls_f[bk] = bk == 0 ? 0.0f
			: (float)(atan2(zi * zr_prev - zr * zi_prev, zr * zr_prev + zi * zi_prev) * fs / (2.0 * M_PI * B) / 1e3 + fmix);
		zr_prev = zr, zi_prev = zi;
	}
	(void)alloc_for(old_log2n);
	/* onset: the first block after the hook's position where 3 in a row are off by more than step/2 */
	double m0 = 0, q0 = 0, a0 = 0;
	/* the write cannot act on samples the sink already had: search from there; "before" = everything up to it */
	const uint32_t pre = g_hook.pos[0] / B > 2U && g_hook.pos[0] / B < nb - 8U ? g_hook.pos[0] / B - 1U : nb / 8U;
	for (uint32_t k = 1; k <= pre; k++) m0 += g_ls_f[k], q0 += (double)g_ls_f[k] * g_ls_f[k], a0 += g_ls_a[k];
	m0 /= pre, q0 = sqrt(fmax(0, q0 / pre - m0 * m0)), a0 /= pre;
	uint32_t on = 0;
	for (uint32_t k = pre; k + 3 < nb && !on; k++) {
		bool off = true;
		for (int j = 0; j < 3; j++) off &= fabs(g_ls_f[k + j] - m0) > fabs(step_khz) / 2;
		if (off) on = k;
	}
	double m1 = 0, q1 = 0, a1 = 0;
	const uint32_t t0 = nb - nb / 4U;
	for (uint32_t k = t0; k < nb; k++) m1 += g_ls_f[k], q1 += (double)g_ls_f[k] * g_ls_f[k], a1 += g_ls_a[k];
	m1 /= (nb - t0), q1 = sqrt(fmax(0, q1 / (nb - t0) - m1 * m1)), a1 /= (nb - t0);
	P("lostep %lu MHz (rc %d) tone %.1f kHz step %+.1f kHz mode %d B %u (%.2f us)%s: write %.1f us at sample %lu, W %06lx -> %06lx "
	  "(read %06lx), status after %d, capture %d; before %.2f rms %.2f kHz, after %.2f rms %.2f kHz (moved %+.2f), |z| %.2f; "
	  "onset block %lu (sample %lu)\n", (unsigned long)mhz, rc, tone_khz, step_khz, mode, B, B * 1e6 / fs,
	  xb > 0 ? " (extra register)" : "", g_ls_cyc[0] / (double)MHZ_CYC, (unsigned long)g_hook.pos[0], (unsigned long)w0,
	  (unsigned long)g_ls_w[0], (unsigned long)wr, stat, crc, m0, q0, m1, q1, m1 - m0, a1 / a0, (unsigned long)on,
	  (unsigned long)(on * B));
	if (xb > 0) P("  extra %02x:%u = %02x (was %02x)\n", xb, xr, xv, xold);
	if (on) {
		P("  tr");
		for (uint32_t k = on >= 10U ? on - 10U : 0U; k < on + 150U && k < nb; k++) P(" %.1f", g_ls_f[k] - m1);
		P("\n  am");
		for (uint32_t k = on >= 10U ? on - 10U : 0U; k < on + 150U && k < nb; k++) P(" %.2f", g_ls_a[k] / a0);
		P("\n");
	}
}

/* pn <MHz> <tone_kHz> [blk reg val]: tune, optionally set one analog register (restored after), capture 2^16 samples
 * (4.1 ms, 244 Hz bins), Hann window, FFT; the tone's power (main lobe) and the phase-noise density in offset bands
 * on each side (dBc/Hz, Hann ENBW 1.5 bins), plus the median bin as the noise floor in the same units. */
static void cmd_pn(uint32_t mhz, double tone_khz, int xb, int xr, int xv)
{
	const unsigned old_log2n = g.log2n, log2n = 16;
	const uint32_t n = 1UL << log2n;
	if (!alloc_for(log2n)) return;
	const int rc = esp_sdr_set_freq(mhz);
	const int xold = xb > 0 ? esp_sdr_i2c_read((unsigned)xb, (unsigned)xr) : -1;
	if (xb > 0) {
		(void)esp_sdr_i2c_write((unsigned)xb, (unsigned)xr, (unsigned)xv);
		sdr_busy_wait_us(2000);
	}
	struct esp_sdr_rx_stream_stats st;
	const int crc = capture(&st);
	if (xb > 0) (void)esp_sdr_i2c_write((unsigned)xb, (unsigned)xr, (unsigned)xold);
	(void)esp_sdr_set_freq(mhz);
	if (crc != 0) { P("pn: capture %d\n", crc); (void)alloc_for(old_log2n); return; }
	(void)to_iq();
	for (uint32_t i = 0; i < n; i++) {
		const float w = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float)i / (float)n);
		const uint32_t v = g.data[i];
		g.data[i] = bf_word((int32_t)lrintf(bf_re(v) * w), (int32_t)lrintf(bf_im(v) * w));
	}
	if (!work_begin()) { (void)alloc_for(old_log2n); return; }
	bigfft_forward(&g.f);
	work_end();
	g.ref_ok = false;
	const double fs = g_fs, bin_hz = fs / n;
#define PN_P(k) ({ double _r, _i; bigfft_spectrum_at(&g.f, (uint32_t)(k) & (n - 1U), &_r, &_i); _r * _r + _i * _i; })
	const int32_t k0 = (int32_t)lround(tone_khz * 1e3 / bin_hz);
	int32_t kp = k0;
	double best = 0;
	for (int32_t k = k0 - 12; k <= k0 + 12; k++) { /* +-3 kHz */
		const double v = PN_P(k);
		if (v > best) best = v, kp = k;
	}
	double pc = 0;
	for (int32_t k = kp - 2; k <= kp + 2; k++) pc += PN_P(k);
	static float tmp[4096];
	for (uint32_t i = 0; i < 4096U; i++) tmp[i] = (float)PN_P(i * 16U + 5U);
	const double floor_dbc = 10 * log10(select_k(tmp, 4096U, 2048U) / pc / (1.5 * bin_hz));
	static const double edges[] = {1e3, 3e3, 10e3, 30e3, 100e3, 300e3, 1000e3};
	const double medv = (double)select_k(tmp, 4096U, 2048U);
	P("pn %lu MHz (rc %d)%s: tone at %+.2f kHz, %.1f dB over the median bin; floor %.1f dBc/Hz; median %.2f dB; capture %d\n  dBc/Hz",
	  (unsigned long)mhz, rc, xb > 0 ? " (extra register)" : "", kp * bin_hz / 1e3, 10 * log10(pc / 5.0 / medv), floor_dbc,
	  10 * log10(medv), crc);
	for (unsigned e = 0; e + 1 < sizeof edges / sizeof edges[0]; e++) {
		const int32_t a = (int32_t)ceil(edges[e] / bin_hz), b = (int32_t)floor(edges[e + 1] / bin_hz);
		double lo = 0, hi = 0;
		for (int32_t k = a; k <= b; k++) lo += PN_P(kp - k), hi += PN_P(kp + k);
		const double nb = b - a + 1;
		P(" %.0f-%.0fk: %.1f/%.1f", edges[e] / 1e3, edges[e + 1] / 1e3, 10 * log10(lo / nb / pc / (1.5 * bin_hz)),
		  10 * log10(hi / nb / pc / (1.5 * bin_hz)));
	}
	P("\n");
	if (xb > 0) P("  extra %02x:%u = %02x (was %02x)\n", xb, xr, xv, xold);
#undef PN_P
	(void)alloc_for(old_log2n);
}

/* ---- lf: the RX PLL's step response, folded ----
 * lf <tone_kHz> <half_kHz> <flags> [cfg]: with a CW tone near tone_kHz (COM7 `cw`), write the analog registers of cfg
 * ("bbrrvv,bbrrvv,..." hex: block, register, value; restored after, then retuned), optionally (flags bit 0) restart
 * the VCO calibration (the SAR cap search) under them, then capture 2^19 samples (32.8 ms) at 16 MS/s while core 0,
 * interrupts masked, steps the SDM word between W0 -+ half_kHz every 32 us (direct master writes: the middle byte
 * ahead, the low byte on time). Analysis: per 64 us period (1024 samples) the tone's phasor S_p; periods with a packet
 * (power > 1.5x median), a weak tone or a saturated sample are dropped; every period is rotated by conj(S_p)/|S_p| and
 * folded, so the fold is coherent whatever the two crystals do. Prints the fold's phase (mrad) and amplitude in 256
 * points of 0.25 us (LFP, LFA), and per-period phase noise of S_p: rms detrended (pn, mrad) and of its differences
 * (fn, Hz). flags bit 1: no stepping. */
#define LF_LOG2N 19U
#define LF_PS    1024U /* samples per period: 64 us */
#define LF_NP    (1U << (LF_LOG2N - 10U))
#define LF_MAXCFG 16
#define I2C_MST ((volatile uint32_t *)0x6000E000)

static struct {
	TaskHandle_t task;
	volatile int busy;
	uint32_t wa, wb, w0;
	int nostep;
	uint32_t steps, late, late_max, wr_max;
} g_lf;

static IRAM_ATTR void lf_mst_write(unsigned reg, unsigned val)
{
	while (I2C_MST[1] & BIT(25)) {
	}
	I2C_MST[1] = BIT(24) | (val & 0xFFU) << 16 | (reg & 0xFFU) << 8 | 0x63U;
	while (I2C_MST[1] & BIT(25)) {
	}
}

static void IRAM_ATTR lf_task(void *arg)
{
	(void)arg;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		const uint32_t cps = 240U, half = 32U * cps;
		const uint32_t tw = sdr_cycles32();
		while (!g_lfs.go && sdr_cycles32() - tw < 240000000U) {
		}
		uint32_t k = 0, late = 0, late_max = 0, wr_max = 0;
		if (g_lfs.go && !g_lf.nostep) {
			const sdr_irq_state_t ist = sdr_irq_mask();
			unsigned mid = (g_lf.w0 >> 8) & 0xFFU;
			if (((g_lf.wb >> 8) & 0xFFU) != mid) mid = (g_lf.wb >> 8) & 0xFFU, lf_mst_write(4, mid);
			const uint32_t t0 = sdr_cycles32() + 10U * cps;
			while (!g_lfs.stop && k < 4000U) { /* 4000 steps = 128 ms at most */
				const uint32_t due = t0 + k * half;
				int32_t lt;
				while ((lt = (int32_t)(sdr_cycles32() - due)) < 0 && !g_lfs.stop) {
				}
				if (g_lfs.stop) break;
				const uint32_t w = (k & 1U) ? g_lf.wa : g_lf.wb, nx = (k & 1U) ? g_lf.wb : g_lf.wa;
				const uint32_t c0 = sdr_cycles32();
				lf_mst_write(5, w & 0xFFU);
				if (((nx >> 8) & 0xFFU) != mid) mid = (nx >> 8) & 0xFFU, lf_mst_write(4, mid);
				const uint32_t c = sdr_cycles32() - c0;
				if (c > wr_max) wr_max = c;
				if ((uint32_t)lt > cps / 4U) late++;
				if ((uint32_t)lt > late_max) late_max = (uint32_t)lt;
				k++;
			}
			lf_mst_write(4, (g_lf.w0 >> 8) & 0xFFU);
			lf_mst_write(5, g_lf.w0 & 0xFFU);
			sdr_irq_restore(ist);
		}
		g_lf.steps = k, g_lf.late = late, g_lf.late_max = late_max, g_lf.wr_max = wr_max;
		g_lf.busy = 0;
	}
}

static int16_t g_lf_c[2 * LF_PS];
static float g_lf_sr[LF_NP], g_lf_si[LF_NP], g_lf_pw[LF_NP];
static uint8_t g_lf_bad[LF_NP];
static int32_t g_lf_ar[LF_PS], g_lf_ai[LF_PS];

static void cmd_lf(double tone_khz, double half_khz, int flags, const char *cfg)
{
	int cb[LF_MAXCFG], cr[LF_MAXCFG], cv[LF_MAXCFG], old[LF_MAXCFG], nc = 0;
	if (cfg != NULL && strcmp(cfg, "-") != 0) {
		for (const char *p = cfg; *p && nc < LF_MAXCFG;) {
			unsigned b, r, v;
			if (sscanf(p, "%2x%2x%2x", &b, &r, &v) != 3) { P("lf: bad cfg at '%s'\n", p); return; }
			if (!((b >= 0x62U && b <= 0x65U) || b == 0x67U) || r > 63U) { P("lf: block %02x reg %u refused\n", b, r); return; }
			cb[nc] = (int)b, cr[nc] = (int)r, cv[nc] = (int)v, nc++;
			p += 6;
			if (*p == ',') p++;
		}
	}
	if (g_lf.task == NULL &&
	    xTaskCreatePinnedToCore(lf_task, "lf", 3072, NULL, configMAX_PRIORITIES - 2, &g_lf.task, 0) != pdPASS) {
		P("lf: no task\n");
		return;
	}
	if (!alloc_for(LF_LOG2N)) return;
	const uint32_t mhz = esp_sdr_get_freq();
	const double fs = g_fs;
	const uint32_t t_start = sdr_cycles32();
	/* configuration */
	for (int i = 0; i < nc; i++) old[i] = esp_sdr_i2c_read((unsigned)cb[i], (unsigned)cr[i]);
	for (int i = 0; i < nc; i++) (void)esp_sdr_i2c_write((unsigned)cb[i], (unsigned)cr[i], (unsigned)cv[i]);
	int rb_bad = 0;
	for (int i = 0; i < nc; i++) rb_bad += esp_sdr_i2c_read((unsigned)cb[i], (unsigned)cr[i]) != cv[i];
	if (flags & 1) { /* the eSpDR calibration restart: set bit 6, clear then set bit 5, clear bit 6 */
		const unsigned v = (unsigned)esp_sdr_i2c_read(0x62, 0);
		(void)esp_sdr_i2c_write(0x62, 0, v | 0x40U);
		(void)esp_sdr_i2c_write(0x62, 0, (v | 0x40U) & ~0x20U);
		(void)esp_sdr_i2c_write(0x62, 0, v | 0x60U);
		(void)esp_sdr_i2c_write(0x62, 0, (v | 0x20U) & ~0x40U);
	}
	sdr_busy_wait_us(2000);
	const int cap = esp_sdr_i2c_read(0x62, 5) | (esp_sdr_i2c_read(0x62, 2) & 0x10) << 4;
	const int st = (esp_sdr_i2c_read(0x62, 12) >> 2) & 3;
	g_lf.w0 = sdm_read();
	const int32_t d = sdm_words(half_khz * 1000.0);
	g_lf.wa = (uint32_t)((int32_t)g_lf.w0 - d), g_lf.wb = (uint32_t)((int32_t)g_lf.w0 + d);
	g_lf.nostep = (flags & 2) || (g_lf.wa >> 16) != (g_lf.w0 >> 16) || (g_lf.wb >> 16) != (g_lf.w0 >> 16);
	/* capture with the stepper */
	g_lfs.go = 0, g_lfs.stop = 0, g_lf.busy = 1;
	g_lfs.armed = 1;
	xTaskNotifyGive(g_lf.task);
	struct esp_sdr_rx_stream_stats sst;
	const uint32_t tm0 = sdr_cycles32();
	const int crc = capture(&sst);
	const uint32_t tm1 = sdr_cycles32();
	g_lfs.stop = 1;
	while (g_lf.busy) vTaskDelay(1);
	g_lfs.armed = 0;
	const int st2 = (esp_sdr_i2c_read(0x62, 12) >> 2) & 3;
	const int cap2 = esp_sdr_i2c_read(0x62, 5) | (esp_sdr_i2c_read(0x62, 2) & 0x10) << 4;
	for (int i = nc; i-- > 0;) if (old[i] >= 0) (void)esp_sdr_i2c_write((unsigned)cb[i], (unsigned)cr[i], (unsigned)old[i]);
	(void)esp_sdr_set_freq(mhz);
	const uint32_t tm2 = sdr_cycles32();
	if (crc != 0) { P("LF capture %d\n", crc); return; }
	const uint16_t *const x = (const uint16_t *)g.data;
	const uint32_t p0 = 49152U / LF_PS, p1 = ((1U << LF_LOG2N) - 40960U) / LF_PS;
	/* pass P: power and saturation per period; packets (power > 1.5x median) and saturated periods are left out of
	 * everything after */
	static float tmp[LF_NP];
	for (uint32_t p = p0; p < p1; p++) {
		const uint16_t *xp = x + p * LF_PS;
		int32_t pw = 0, sat = 0;
		for (uint32_t k = 0; k < LF_PS; k++) {
			const int32_t a = (int8_t)(xp[k] >> 8), b = (int8_t)(xp[k] & 0xffU);
			pw += a * a + b * b;
			sat |= (a <= -120 || a >= 120 || b <= -120 || b >= 120);
		}
		g_lf_pw[p] = (float)pw, g_lf_bad[p] = (uint8_t)sat;
	}
	const uint32_t np = p1 - p0;
	for (uint32_t p = p0; p < p1; p++) tmp[p - p0] = g_lf_pw[p];
	const float medp = select_k(tmp, np, np / 2U);
	for (uint32_t p = p0; p < p1; p++) g_lf_bad[p] |= g_lf_pw[p] > 1.5f * medp;
	const uint32_t tm3 = sdr_cycles32();
	/* pass 0: the template. The tone mixed to DC (tone_khz) and summed over 0.5 us slots (nulls at 2, 4, 6 MHz: the
	 * crystal comb lines at -2 and +6 MHz drop ~19 dB), lag-1 us products of the slots folded over the periods: the
	 * frequency profile. Its mean is the tone's offset from tone_khz, its square-wave fit the step times and size. */
	static int16_t c0[2 * (LF_PS + 16U)];
	{ /* e^(-j 2 pi f k / fs) from k = -16 by recurrence (soft-double trig is slow here) */
		const double w = -2.0 * M_PI * tone_khz * 1e3 / fs, sr = cos(w), si = sin(w);
		double cr = cos(-16.0 * w), ci = sin(-16.0 * w);
		for (uint32_t k = 0; k < LF_PS + 16U; k++) {
			c0[2 * k] = (int16_t)lrint(4096.0 * cr), c0[2 * k + 1] = (int16_t)lrint(4096.0 * ci);
			const double t = cr * sr - ci * si;
			ci = cr * si + ci * sr, cr = t;
		}
	}
	static int64_t Dr[LF_PS / 8U], Di[LF_PS / 8U];
	memset(Dr, 0, sizeof Dr), memset(Di, 0, sizeof Di);
	for (uint32_t p = p0; p < p1; p++) {
		if (g_lf_bad[p] || p % 3U) continue; /* a third of the periods: enough for the template */
		const uint16_t *xp = x + p * LF_PS;
		int32_t yr[130], yi[130];
		for (int32_t m = -2; m < (int32_t)(LF_PS / 8U); m++) {
			int32_t r = 0, i = 0;
			for (int32_t k = 8 * m; k < 8 * m + 8; k++) {
				const int32_t a = (int8_t)(xp[k] >> 8), b = (int8_t)(xp[k] & 0xffU);
				const int32_t c = c0[2 * (k + 16)], e = c0[2 * (k + 16) + 1];
				r += a * c - b * e, i += a * e + b * c;
			}
			yr[m + 2] = r >> 6, yi[m + 2] = i >> 6;
		}
		for (uint32_t m = 0; m < LF_PS / 8U; m++) {
			const int64_t ar = yr[m + 2], ai = yi[m + 2], br = yr[m], bi = yi[m];
			Dr[m] += ar * br + ai * bi, Di[m] += ai * br - ar * bi;
		}
	}
	static float q[LF_PS / 8U];
	double mr = 0, mi = 0;
	for (uint32_t m = 0; m < LF_PS / 8U; m++) mr += (double)Dr[m], mi += (double)Di[m];
	const double wm = atan2(mi, mr); /* mean phase per 1 us */
	const double cwr = cos(wm), cwi = sin(wm);
	for (uint32_t m = 0; m < LF_PS / 8U; m++) {
		const double cr = cwr, ci = cwi;
		q[m] = (float)atan2((double)Di[m] * cr - (double)Dr[m] * ci, (double)Dr[m] * cr + (double)Di[m] * ci);
	}
	uint32_t tau = 0;
	double best = -1e30;
	{ /* tau: start of the half where q > 0; running sum over a 64-slot window */
		double w = 0;
		for (uint32_t m = 0; m < LF_PS / 16U; m++) w += q[m];
		for (uint32_t t = 0; t < LF_PS / 8U; t++) {
			if (w > best) best = w, tau = t;
			w += q[(t + LF_PS / 16U) % (LF_PS / 8U)] - q[t];
		}
		tau *= 8U;
	}
	const double qamp = best / (LF_PS / 16U); /* mean q over the + half: 2 pi df 1 us, a little less (settling) */
	double hr[2] = {0, 0}, hi[2] = {0, 0}; /* the mean of the two halves' angles: free of their level difference */
	for (uint32_t m = 0; m < LF_PS / 8U; m++) {
		const int h = ((m + LF_PS / 8U - tau / 8U) % (LF_PS / 8U)) < LF_PS / 16U;
		hr[h] += (double)Dr[m], hi[h] += (double)Di[m];
	}
	double a0 = atan2(hi[0], hr[0]), a1 = atan2(hi[1], hr[1]);
	if (a1 - a0 > M_PI) a0 += 2.0 * M_PI; else if (a0 - a1 > M_PI) a1 += 2.0 * M_PI;
	const double fc = tone_khz * 1e3 + (flags & 2 ? wm : 0.5 * (a0 + a1)) / (2.0 * M_PI) * 1e6;
	const double dfs = flags & 2 ? 0.0 : qamp / (2.0 * M_PI) * 1e6;
	{
		const double wu = -2.0 * M_PI * (fc + dfs) / fs, wd = -2.0 * M_PI * (fc - dfs) / fs;
		const double ur = cos(wu), ui = sin(wu), dr = cos(wd), di = sin(wd);
		double cr = 1, ci = 0;
		for (uint32_t k = 0; k < LF_PS; k++) {
			const uint32_t r = (k + LF_PS - tau) % LF_PS;
			g_lf_c[2 * k] = (int16_t)lrint(4096.0 * cr), g_lf_c[2 * k + 1] = (int16_t)lrint(4096.0 * ci);
			const double sr = r < LF_PS / 2U ? ur : dr, si = r < LF_PS / 2U ? ui : di, t = cr * sr - ci * si;
			ci = cr * si + ci * sr, cr = t;
		}
	}
	const uint32_t tm4 = sdr_cycles32();
	/* pass 1: per-period phasor against the template, and the fold right after it (the period still in the cache),
	 * each period rotated by its own unit phasor (Q12). A weak phasor (< 0.6x median) drops the period from the
	 * phase-noise figures (the fold has it already: packets are out by power). */
	memset(g_lf_ar, 0, sizeof g_lf_ar), memset(g_lf_ai, 0, sizeof g_lf_ai);
	for (uint32_t p = p0; p < p1; p++) {
		const uint16_t *xp = x + p * LF_PS;
		int32_t sr = 0, si = 0;
		for (uint32_t k = 0; k < LF_PS; k++) {
			const int32_t a = (int8_t)(xp[k] >> 8), b = (int8_t)(xp[k] & 0xffU);
			const int32_t c = g_lf_c[2 * k], s = g_lf_c[2 * k + 1];
			sr += a * c - b * s, si += a * s + b * c;
		}
		g_lf_sr[p] = (float)sr, g_lf_si[p] = (float)si;
		if (g_lf_bad[p] || (sr == 0 && si == 0)) continue;
		const float mg = hypotf((float)sr, (float)si);
		const int32_t ur = (int32_t)lrintf(4096.0f * (float)sr / mg), ui = (int32_t)lrintf(-4096.0f * (float)si / mg);
		for (uint32_t k = 0; k < LF_PS; k++) {
			const int32_t a = (int8_t)(xp[k] >> 8), b = (int8_t)(xp[k] & 0xffU);
			g_lf_ar[k] += a * ur - b * ui, g_lf_ai[k] += a * ui + b * ur;
		}
	}
	uint32_t folded = 0;
	for (uint32_t p = p0; p < p1; p++) folded += !g_lf_bad[p];
	uint32_t ns = 0;
	for (uint32_t p = p0; p < p1; p++) if (!g_lf_bad[p]) tmp[ns++] = hypotf(g_lf_sr[p], g_lf_si[p]);
	const float meds = ns ? select_k(tmp, ns, ns / 2U) : 0.0f;
	uint32_t good = 0;
	for (uint32_t p = p0; p < p1; p++) {
		g_lf_bad[p] |= hypotf(g_lf_sr[p], g_lf_si[p]) < 0.6f * meds;
		good += !g_lf_bad[p];
	}
	/* per-period rotation (the residual tone offset) and the per-period phase noise */
	double zr = 0, zi = 0;
	for (uint32_t p = p0; p + 1 < p1; p++) {
		if (g_lf_bad[p] || g_lf_bad[p + 1]) continue;
		zr += (double)g_lf_sr[p + 1] * g_lf_sr[p] + (double)g_lf_si[p + 1] * g_lf_si[p];
		zi += (double)g_lf_si[p + 1] * g_lf_sr[p] - (double)g_lf_sr[p + 1] * g_lf_si[p];
	}
	const double th = atan2(zi, zr), dlt = th / (2.0 * M_PI) * fs / LF_PS;
	/* the tone: fc moved to the nearest frequency whose per-period rotation is th (fc must be within 7.8 kHz) */
	const double fpp = fs / LF_PS, ft = dlt + fpp * floor((fc - dlt) / fpp + 0.5);
	double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0, fd = 0, prev = 0, ph = 0, sdd = 0;
	uint32_t m = 0, md = 0;
	int have = 0;
	uint32_t pprev = 0;
	for (uint32_t p = p0; p < p1; p++) {
		if (g_lf_bad[p]) continue;
		const double a = atan2(g_lf_si[p], g_lf_sr[p]) - th * (double)(p - p0);
		if (!have) ph = a, have = 1;
		else {
			double dd = a - prev;
			dd -= 2.0 * M_PI * floor(dd / (2.0 * M_PI) + 0.5);
			ph += dd;
			if (p == pprev + 1U) fd += dd, sdd += dd * dd, md++;
		}
		prev = a, pprev = p;
		const double t = (double)(p - p0);
		sx += t, sy += ph, sxx += t * t, sxy += t * ph, syy += ph * ph, m++;
	}
	double pn = 0, fn = 0;
	if (m > 2) {
		const double vx = sxx - sx * sx / m, cxy = sxy - sx * sy / m, vy = syy - sy * sy / m;
		pn = sqrt(fmax(0, (vy - cxy * cxy / vx) / m));
	}
	if (md > 1) fn = sqrt(fmax(0, sdd / md - (fd / md) * (fd / md))) / (2.0 * M_PI) * fs / LF_PS;
	const uint32_t tm5 = sdr_cycles32();
	/* mixed down (ft), 4-sample groups */
	static float gr[256], gi[256];
	double amp = 0;
	const double wf = -2.0 * M_PI * ft / fs, wfr = cos(wf), wfi = sin(wf);
	double c = 1, s = 0;
	for (uint32_t j = 0; j < 256U; j++) {
		double r = 0, i = 0;
		for (uint32_t k = 4U * j; k < 4U * j + 4U; k++) {
			r += g_lf_ar[k] * c - g_lf_ai[k] * s, i += g_lf_ar[k] * s + g_lf_ai[k] * c;
			const double t = c * wfr - s * wfi;
			s = c * wfi + s * wfr, c = t;
		}
		gr[j] = (float)r, gi[j] = (float)i, amp += hypot(r, i) / 256.0;
	}
	const uint32_t tm6 = sdr_cycles32();
	/* per-sample tone amplitude (input LSB) and SNR */
	const double A = amp / 4.0 / (folded ? folded : 1) / 4096.0;
	const double npow = medp / LF_PS - A * A;
	P("LF f=%lu fl=%d n=%d rb=%d cap=%03x/%03x st=%d/%d per=%lu/%lu steps=%lu late=%lu max=%.1f wr=%.1f A=%.2f snr=%.1f "
	  "fc=%.1f ft=%.1f df=%.1f tau=%lu dlt=%.1f pn=%.2f fn=%.1f t=%.0f tm=%lu/%lu/%lu/%lu/%lu/%lu/%lu\n", (unsigned long)mhz, flags, nc, rb_bad, cap, cap2, st, st2, (unsigned long)good,
	  (unsigned long)np, (unsigned long)g_lf.steps, (unsigned long)g_lf.late, g_lf.late_max / 240.0, g_lf.wr_max / 240.0, A,
	  10 * log10(A * A / fmax(npow, 1e-3)), fc, ft, dfs, (unsigned long)tau, dlt, pn * 1e3, fn, (sdr_cycles32() - t_start) / 240e3,
	  (unsigned long)((tm0 - t_start) / 240000U), (unsigned long)((tm1 - tm0) / 240000U), (unsigned long)((tm2 - tm1) / 240000U),
	  (unsigned long)((tm3 - tm2) / 240000U), (unsigned long)((tm4 - tm3) / 240000U), (unsigned long)((tm5 - tm4) / 240000U),
	  (unsigned long)((tm6 - tm5) / 240000U));
	char *const line = (char *)g_lf_ar; /* reused: 4 KiB */
	for (int pass = 0; pass < 2; pass++) {
		int o = snprintf(line, 4096, pass == 0 ? "LFP" : "LFA");
		double ph0 = 0, prv = 0;
		for (uint32_t j = 0; j < 256U; j++) {
			int v;
			if (pass == 0) {
				const double a = atan2(gi[j], gr[j]);
				if (j == 0) ph0 = a;
				else {
					double dd = a - prv;
					dd -= 2.0 * M_PI * floor(dd / (2.0 * M_PI) + 0.5);
					ph0 += dd;
				}
				prv = a;
				v = (int)lrint(ph0 * 1000.0);
			} else v = (int)lrint(hypot(gr[j], gi[j]) / amp * 1000.0);
			o += snprintf(line + o, (size_t)(4096 - o), " %d", v);
		}
		line[o++] = '\n', line[o] = 0;
		sdr_console_write(line, (size_t)o);
	}
}

/* ---- digital front end (FE 0x60006000, FE2 0x60005000) and the pbus behind FE 0x60006104 ----
 * rd <addr> [n]: words; wr <addr> <val> [mask]: read-modify-write, FE/FE2 only; pbus <row> <col> [val]: ROM
 * pbus_force_test then pbus_rd. Reads are limited to FE, FE2, NRX and BB. */
extern void rom_pbus_force_test(uint8_t row, uint8_t col, uint16_t val);
extern uint16_t rom_pbus_rd(uint8_t row, uint8_t col);
extern void rom_pbus_debugmode(void);
extern void rom_pbus_workmode(void);
extern void rom_pbus_xpd_rx_on(unsigned int en);

static bool fe_wr_ok(uint32_t a)
{
	return (a & 3U) == 0U && ((a >= 0x60005000U && a < 0x60005400U) || (a >= 0x60006000U && a < 0x60006400U));
}

static bool fe_rd_ok(uint32_t a)
{
	return fe_wr_ok(a) || ((a & 3U) == 0U && ((a >= 0x6001CC00U && a < 0x6001D000U) ||
						  (a >= 0x6001D000U && a < 0x6001D400U)));
}

static void cmd_rd(uint32_t a, unsigned n)
{
	if (n == 0U || n > 256U) n = 1U;
	for (unsigned i = 0; i < n; i++, a += 4U) {
		if (!fe_rd_ok(a)) { P("\nrd: %08lx refused\n", (unsigned long)a); return; }
		if (i % 8U == 0U) P("%sR %08lx:", i ? "\n" : "", (unsigned long)a);
		P(" %08lx", (unsigned long)REG_READ(a));
	}
	P("\n");
}

static void cmd_wr(uint32_t a, uint32_t v, uint32_t mask)
{
	if (!fe_wr_ok(a)) { P("wr: %08lx refused\n", (unsigned long)a); return; }
	const uint32_t old = REG_READ(a);
	REG_WRITE(a, (old & ~mask) | (v & mask));
	P("wr %08lx: %08lx -> %08lx\n", (unsigned long)a, (unsigned long)old, (unsigned long)REG_READ(a));
}

/* rwtest <blk> <from> <to>: per register, the value, then ~value written and read back, then the value restored
 * (microseconds later) and read back: prints value, writable-bit mask (bits that followed the write) and whether the
 * restore read back equal. */
static void cmd_rwtest(unsigned blk, unsigned from, unsigned to)
{
	P("rwtest %02x:", blk);
	for (unsigned r = from; r <= to && r <= 63U; r++) {
		const int v = esp_sdr_i2c_read(blk, r);
		if (v < 0) { P(" %u=err%d", r, v); continue; }
		(void)esp_sdr_i2c_write(blk, r, (unsigned)v ^ 0xFFU);
		const int x = esp_sdr_i2c_read(blk, r);
		(void)esp_sdr_i2c_write(blk, r, (unsigned)v);
		const int y = esp_sdr_i2c_read(blk, r);
		P(" %u=%02x/w%02x%s", r, v, (unsigned)(x ^ v) & 0xFFU, y == v ? "" : "!");
	}
	P("\n");
	(void)esp_sdr_set_freq(esp_sdr_get_freq());
}

/* shape <MHz> <tone_kHz> [blk reg val [reg2 val2]]: tune, optionally write one or two registers of a block (restored
 * after, then retuned), 8 x 4096-point spectra; prints the tone's power near tone_kHz and its image near -tone_kHz (dB,
 * absolute, 3-bin sums) and the noise median (dB) in |f| bands 0.2-1, 1-2, 2-4, 4-6, 6-7.5 MHz (both sides). */
static void cmd_shape(uint32_t mhz, double tone_khz, int xb, int r1, int v1, int r2, int v2)
{
	const unsigned old_log2n = g.log2n;
	const int rc = esp_sdr_set_freq(mhz);
	const int o1 = xb > 0 ? esp_sdr_i2c_read((unsigned)xb, (unsigned)r1) : -1;
	const int o2 = xb > 0 && r2 >= 0 ? esp_sdr_i2c_read((unsigned)xb, (unsigned)r2) : -1;
	if (xb > 0) (void)esp_sdr_i2c_write((unsigned)xb, (unsigned)r1, (unsigned)v1);
	if (o2 >= 0) (void)esp_sdr_i2c_write((unsigned)xb, (unsigned)r2, (unsigned)v2);
	if (xb > 0) sdr_busy_wait_us(500);
	double med;
	const bool ok = spectrum(8, &med);
	if (o2 >= 0) (void)esp_sdr_i2c_write((unsigned)xb, (unsigned)r2, (unsigned)o2);
	if (xb > 0) (void)esp_sdr_i2c_write((unsigned)xb, (unsigned)r1, (unsigned)o1);
	(void)esp_sdr_set_freq(mhz);
	if (!ok) { P("shape: capture failed\n"); (void)alloc_for(old_log2n); return; }
	const double bk = SP_N / 16e3; /* bins a kHz */
	double tp = 0, ip = 0;
	const int kt = (int)lround(tone_khz * bk) + (int)(SP_N / 2U), ki = (int)lround(-tone_khz * bk) + (int)(SP_N / 2U);
	for (int d = -12; d <= 12; d++) { /* the strongest 3-bin sum within +-47 kHz */
		const int a = kt + d, b = ki + d;
		if (a > 0 && a + 1 < (int)SP_N) tp = fmax(tp, (double)g_sp[a - 1] + g_sp[a] + g_sp[a + 1]);
		if (b > 0 && b + 1 < (int)SP_N) ip = fmax(ip, (double)g_sp[b - 1] + g_sp[b] + g_sp[b + 1]);
	}
	static const double be[] = {200, 1000, 2000, 4000, 6000, 7500};
	P("shape %lu MHz (rc %d)%s: dc %.2f %.2f, tone %.2f dB, image %.2f dBc, bands", (unsigned long)mhz, rc,
	  xb > 0 ? " (written)" : "", g_sp_dc[0], g_sp_dc[1], 10 * log10(tp), 10 * log10(ip / tp));
	for (unsigned e = 0; e + 1 < sizeof be / sizeof be[0]; e++) {
		uint32_t n = 0;
		for (int sgn = -1; sgn <= 1; sgn += 2)
			for (int k = (int)lround(be[e] * bk); k < (int)lround(be[e + 1] * bk); k++) {
				const int q = (int)(SP_N / 2U) + sgn * k;
				if (q >= 0 && q < (int)SP_N) g_sp_tmp[n++] = g_sp[q];
			}
		P(" %.2f", n ? 10 * log10(select_k(g_sp_tmp, n, n / 2U)) : 0.0);
	}
	P("\n");
	if (xb > 0) P("  wrote %02x:%d=%02x (was %02x)%s\n", xb, r1, v1, o1, o2 >= 0 ? " and a second register" : "");
	(void)alloc_for(old_log2n);
}

/* gpio <ms>: the 433 MHz receivers' data pins (each module's two data pins on two GPIOs). Never 33-37: octal PSRAM. */
#define RX_PINS 4
static const uint8_t rx_pin[RX_PINS] = {38, 39, 47, 48};

static void cmd_gpio(uint32_t ms)
{
	static bool cfg;
	if (!cfg) {
		const gpio_config_t c = {.pin_bit_mask = BIT64(38) | BIT64(39) | BIT64(47) | BIT64(48), .mode = GPIO_MODE_INPUT,
					 .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE};
		if (gpio_config(&c) != ESP_OK) { P("gpio: config failed\n"); return; }
		cfg = true;
	}
	/* pulse widths (high and low runs) in buckets: <20 us, <100, <300, <700 (a 500 us half), <2000, longer */
	static const uint32_t edge_us[5] = {20, 100, 300, 700, 2000};
	uint32_t hist[RX_PINS][6] = {{0}}, edges[RX_PINS] = {0}, high[RX_PINS] = {0}, differ[2] = {0}, samples = 0;
	uint32_t last[RX_PINS], since[RX_PINS];
	const uint32_t cyc_us = 240U, t_end_us = ms * 1000U;
	const uint32_t c0 = esp_cpu_get_cycle_count();
	uint32_t v0 = REG_READ(GPIO_IN1_REG);
	for (int p = 0; p < RX_PINS; p++) last[p] = (v0 >> (rx_pin[p] - 32U)) & 1U, since[p] = 0;
	for (;;) {
		const uint32_t t = (esp_cpu_get_cycle_count() - c0) / cyc_us;
		if (t >= t_end_us) break;
		const uint32_t v = REG_READ(GPIO_IN1_REG);
		samples++;
		for (int p = 0; p < RX_PINS; p++) {
			const uint32_t b = (v >> (rx_pin[p] - 32U)) & 1U;
			high[p] += b;
			if (b != last[p]) {
				const uint32_t w = t - since[p];
				int k = 0;
				while (k < 5 && w >= edge_us[k]) k++;
				hist[p][k]++, edges[p]++, last[p] = b, since[p] = t;
			}
		}
		differ[0] += ((v >> 6) ^ (v >> 7)) & 1U;   /* 38 vs 39 */
		differ[1] += ((v >> 15) ^ (v >> 16)) & 1U; /* 47 vs 48 */
	}
	P("gpio %lu ms, %lu samples (%.2f MHz); pulse widths <20us <100 <300 <700 <2ms longer:\n", (unsigned long)ms,
	  (unsigned long)samples, samples / (ms * 1e3));
	for (int p = 0; p < RX_PINS; p++)
		P("  GPIO%u: high %5.1f%%, %6lu edges | %lu %lu %lu %lu %lu %lu\n", rx_pin[p], 100.0 * high[p] / samples,
		  (unsigned long)edges[p], (unsigned long)hist[p][0], (unsigned long)hist[p][1], (unsigned long)hist[p][2],
		  (unsigned long)hist[p][3], (unsigned long)hist[p][4], (unsigned long)hist[p][5]);
	P("  pairs differ: 38/39 %.2f%%, 47/48 %.2f%% of samples\n", 100.0 * differ[0] / samples, 100.0 * differ[1] / samples);
}

static bool run(char **w, int n)
{
	if (!strcmp(w[0], "tone") && n >= 2) cmd_tone((uint32_t)atoi(w[1]), n > 2 ? atoi(w[2]) : 4);
	else if (!strcmp(w[0], "sweep") && n >= 4)
		cmd_sweep(atoi(w[1]), atoi(w[2]), atoi(w[3]), n > 4 ? atoi(w[4]) : 2, n > 5 ? atoi(w[5]) : 2);
	else if (!strcmp(w[0], "valsweep") && n >= 6)
		cmd_valsweep((unsigned)strtoul(w[1], NULL, 16), (unsigned)atoi(w[2]), (unsigned)atoi(w[3]), (unsigned)atoi(w[4]),
			     (uint32_t)atoi(w[5]), n > 6 ? atoi(w[6]) : 1);
	else if (!strcmp(w[0], "adcdiv") && n >= 2) cmd_adcdiv(atoi(w[1]), n > 2 && atoi(w[2]) != 0);
	else if (!strcmp(w[0], "relock") && n >= 2) cmd_relock(atoi(w[1]), n > 2 ? atoi(w[2]) : 3);
	else if (!strcmp(w[0], "relockres")) {
		P("%s", g_relock_res[0] ? g_relock_res : "relock: no result since boot\n");
		if (g_rl_magic == RL_MAGIC)
			P("relock: last run div %lu stage %lu reached step %lu (7 = finished; 10-18 inside the re-lock)\n",
			  (unsigned long)(g_rl_arg & 15U), (unsigned long)(g_rl_arg >> 4), (unsigned long)g_rl_mark);
	}
	else if (!strcmp(w[0], "vcoext") && n >= 2) {
		esp_sdr_set_vco_ext(atoi(w[1]));
		P("vcoext %d: tune at %lu MHz %s window%s\n", atoi(w[1]), (unsigned long)esp_sdr_get_freq(),
		  esp_sdr_pll_in_window() ? "in" : "OUT of", esp_sdr_vco_ext_used() ? " (extension used)" : "");
	} else if (!strcmp(w[0], "capscan") && n >= 2)
		cmd_capscan((uint32_t)atoi(w[1]), n > 2 ? (int)strtol(w[2], NULL, 16) : -1, n > 3 ? (int)strtol(w[3], NULL, 16) : -1,
			    n > 6 ? (int)strtol(w[4], NULL, 16) : 0, n > 6 ? atoi(w[5]) : 0, n > 6 ? (int)strtol(w[6], NULL, 16) : 0);
	else if (!strcmp(w[0], "vcof") && n >= 7 && (n - 7) % 3 == 0 && n <= 19) {
		int xb[4], xr[4], xv[4], nx = (n - 7) / 3;
		for (int i = 0; i < nx; i++)
			xb[i] = (int)strtol(w[7 + 3 * i], NULL, 16), xr[i] = atoi(w[8 + 3 * i]),
			xv[i] = (int)strtol(w[9 + 3 * i], NULL, 16);
		cmd_vcof((uint32_t)atoi(w[1]), (int)strtol(w[2], NULL, 16), (int)strtol(w[3], NULL, 16), atol(w[4]), atol(w[5]),
			 atol(w[6]), xb, xr, xv, nx);
	} else if (!strcmp(w[0], "vcohold") && n >= 5 && (n - 5) % 3 == 0 && n <= 17) {
		int xb[4], xr[4], xv[4], nx = (n - 5) / 3;
		for (int i = 0; i < nx; i++)
			xb[i] = (int)strtol(w[5 + 3 * i], NULL, 16), xr[i] = atoi(w[6 + 3 * i]),
			xv[i] = (int)strtol(w[7 + 3 * i], NULL, 16);
		g_vcof_hold = true;
		cmd_vcof((uint32_t)atoi(w[1]), (int)strtol(w[2], NULL, 16), (int)strtol(w[3], NULL, 16), atol(w[4]), atol(w[4]), 1,
			 xb, xr, xv, nx);
		g_vcof_hold = false;
	} else if (!strcmp(w[0], "bpow") && n >= 2)
		cmd_bpow((unsigned)atoi(w[1]), n > 2 ? atof(w[2]) : 6.0);
	else if (!strcmp(w[0], "sdmjump") && n >= 3)
		cmd_sdmjump((uint32_t)atoi(w[1]), atol(w[2]), n > 3 ? atoi(w[3]) : 0);
	else if (!strcmp(w[0], "shape") && n >= 3)
		cmd_shape((uint32_t)atoi(w[1]), atof(w[2]), n > 5 ? (int)strtol(w[3], NULL, 16) : 0, n > 5 ? atoi(w[4]) : 0,
			  n > 5 ? (int)strtol(w[5], NULL, 16) : 0, n > 7 ? atoi(w[6]) : -1, n > 7 ? (int)strtol(w[7], NULL, 16) : 0);
	else if (!strcmp(w[0], "rwtest") && n == 4)
		cmd_rwtest((unsigned)strtol(w[1], NULL, 16), (unsigned)atoi(w[2]), (unsigned)atoi(w[3]));
	else if (!strcmp(w[0], "pn") && n >= 3)
		cmd_pn((uint32_t)atoi(w[1]), atof(w[2]), n > 5 ? (int)strtol(w[3], NULL, 16) : 0, n > 5 ? atoi(w[4]) : 0,
		       n > 5 ? (int)strtol(w[5], NULL, 16) : 0);
	else if (!strcmp(w[0], "lostep") && n >= 5)
		cmd_lostep((uint32_t)atoi(w[1]), atof(w[2]), atof(w[3]), atoi(w[4]), n > 5 ? (unsigned)atoi(w[5]) : 32U,
			   n > 8 ? (int)strtol(w[6], NULL, 16) : 0, n > 8 ? atoi(w[7]) : 0, n > 8 ? (int)strtol(w[8], NULL, 16) : 0);
	else if (!strcmp(w[0], "lf") && n >= 4) cmd_lf(atof(w[1]), atof(w[2]), atoi(w[3]), n > 4 ? w[4] : NULL);
	else if (!strcmp(w[0], "gpio")) cmd_gpio(n > 1 ? (uint32_t)atoi(w[1]) : 1000U);
	else if (!strcmp(w[0], "losplit") && n == 2) P("losplit %s: %d (split %lu MHz)\n", w[1],
		esp_sdr_set_lo_split((uint32_t)atoi(w[1])), (unsigned long)esp_sdr_get_lo_split());
	else if (!strcmp(w[0], "i2cr") && n >= 2) { /* i2cr <block_hex> [from [count]] */
		const unsigned bl = (unsigned)strtoul(w[1], NULL, 16), r0 = n > 2 ? (unsigned)atoi(w[2]) : 0U,
			       cnt = n > 3 ? (unsigned)atoi(w[3]) : 16U;
		P("i2c %02x:", bl);
		for (unsigned r = r0; r < r0 + cnt && r < 64U; r++) {
			const int v = esp_sdr_i2c_read(bl, r);
			if (v < 0) { P(" refused (%d)", v); break; }
			P(" %u=%02x", r, v);
		}
		P("\n");
	}
	else if (!strcmp(w[0], "i2cw") && n == 4)
		P("i2cw: %d\n", esp_sdr_i2c_write((unsigned)strtoul(w[1], NULL, 16), (unsigned)atoi(w[2]),
						 (unsigned)strtoul(w[3], NULL, 16)));
	else if (!strcmp(w[0], "rd") && n >= 2) cmd_rd((uint32_t)strtoul(w[1], NULL, 16), n > 2 ? (unsigned)atoi(w[2]) : 1U);
	else if (!strcmp(w[0], "wr") && n >= 3)
		cmd_wr((uint32_t)strtoul(w[1], NULL, 16), (uint32_t)strtoul(w[2], NULL, 16),
		       n > 3 ? (uint32_t)strtoul(w[3], NULL, 16) : 0xFFFFFFFFU);
	else if (!strcmp(w[0], "pbmode") && n == 2) { /* pbmode 1 = debug (forced values apply), 0 = work, 2 = xpd_rx_on */
		const int m = atoi(w[1]);
		if (m == 1) rom_pbus_debugmode();
		else if (m == 0) rom_pbus_workmode();
		else if (m == 2) rom_pbus_xpd_rx_on(0);
		P("pbmode %d: 60006104 = %08lx\n", m, (unsigned long)REG_READ(0x60006104U));
	}
	else if (!strcmp(w[0], "pbus") && n >= 3) {
		const unsigned row = (unsigned)atoi(w[1]), col = (unsigned)atoi(w[2]);
		if (row > 15U || col > 3U) P("pbus: row 0..15, col 0..3\n");
		else {
			const unsigned old = rom_pbus_rd((uint8_t)row, (uint8_t)col);
			if (n > 3) rom_pbus_force_test((uint8_t)row, (uint8_t)col, (uint16_t)(strtoul(w[3], NULL, 16) & 0x1FFU));
			P("pbus %u %u: %03x -> %03x\n", row, col, old, rom_pbus_rd((uint8_t)row, (uint8_t)col));
		}
	}
	else if (!strcmp(w[0], "ovr") && n == 2 && !strcmp(w[1], "off")) P("ovr off: %d\n", esp_sdr_rx_set_override(0, 0, 0, 0, false));
	else if (!strcmp(w[0], "ovr") && n == 5) /* ovr <block_hex> <reg> <keep_hex> <set_hex> */
		P("ovr: %d, in window %d\n", esp_sdr_rx_set_override((unsigned)strtoul(w[1], NULL, 16), (unsigned)atoi(w[2]),
			(unsigned)strtoul(w[3], NULL, 16), (unsigned)strtoul(w[4], NULL, 16), true), (int)esp_sdr_pll_in_window());
	else if (!strcmp(w[0], "stream")) cmd_stream(n > 1 ? (unsigned)atoi(w[1]) : g.log2n, n > 2 ? atoi(w[2]) : 10,
						     n > 3 ? atoi(w[3]) : 3);
	else if (!strcmp(w[0], "dirty")) cmd_dirty();
	else if (!strcmp(w[0], "live")) cmd_live(n > 1 ? atof(w[1]) : 10.0, n > 2 ? atof(w[2]) : -99.0, n > 3 ? atoi(w[3]) : 60);
	else if (!strcmp(w[0], "decresp")) cmd_decresp();
	else if (!strcmp(w[0], "decrun")) cmd_decrun(n > 1 ? atof(w[1]) : 100.0, n > 2 ? atoi(w[2]) : 60);
	else if (!strcmp(w[0], "decprof") && alloc_for(g.log2n)) { /* stage cycles over 8192 words in the dump banks */
		uint32_t *b = esp_sdr_scratch_acquire(), c[4] = {0};
		if (b == NULL) P("decprof: banks busy\n");
		else {
			dec_profile(b, (uint16_t *)g.data, c);
			esp_sdr_scratch_release();
			P("decprof per %u words: s1 %lu, s2 %lu, s3 %lu, fir %lu cycles; total %.2f cycles a word\n", DEC_PIECE,
			  (unsigned long)c[0], (unsigned long)c[1], (unsigned long)c[2], (unsigned long)c[3],
			  (double)(c[0] + c[1] + c[2] + c[3]) / DEC_PIECE);
		}
	}
	else if (!strcmp(w[0], "dectest")) P("dec: kernels %d (0 = all match the C models)\n", dec_selftest(sdr_console_printf));
	else if (!strcmp(w[0], "decgain") && n == 2) P("decgain %d\n", g_dec_gain = atoi(w[1]));
	else if (!strcmp(w[0], "mem")) { /* internal RAM: heap total / used / free / largest block, and the bigfft work */
		multi_heap_info_t hi;
		heap_caps_get_info(&hi, MALLOC_CAP_INTERNAL);
		P("mem: internal heap total %u, allocated %u, free %u, largest free block %u, blocks %u\n",
		  (unsigned)heap_caps_get_total_size(MALLOC_CAP_INTERNAL), (unsigned)hi.total_allocated_bytes,
		  (unsigned)hi.total_free_bytes, (unsigned)hi.largest_free_block, (unsigned)hi.allocated_blocks);
		P("mem: bigfft tables %u (heap), work %u (%u columns, %s), dump banks %u (reserved), corr stack unused %u\n",
		  (unsigned)bigfft_table_bytes(), (unsigned)bigfft_work_bytes(g_blk ? g_blk : BF_B), g_blk ? g_blk : BF_B,
		  g_blk ? "in the dump banks" : "own heap buffers", (unsigned)ESP_SDR_SCRATCH_BYTES,
		  (unsigned)uxTaskGetStackHighWaterMark(NULL));
	}
	else if (!strcmp(w[0], "psram")) cmd_psram();
	else if (!strcmp(w[0], "packtest")) P("pack8: %lu mismatches of 256\n", (unsigned long)pack_selftest());
	else if (!strcmp(w[0], "pietest"))
		P("pie: bigfft kernels %d (0 = all match the C models), unpack %lu mismatches\n", bigfft_kernel_selftest(),
		  (unsigned long)unpack_selftest());
	else if (!strcmp(w[0], "rateprobe")) { /* rateprobe [bits_hex [config_hex]]: dump engine rate per control bit */
		uint32_t list[24], cnt = 0;
		const uint32_t cfg = n > 2 ? (uint32_t)strtoul(w[2], NULL, 16) : 0x000c2040U;
		if (n > 1) list[cnt++] = (uint32_t)strtoul(w[1], NULL, 16);
		else {
			list[cnt++] = 0;
			list[cnt++] = 1U << 15;
			list[cnt++] = 1U << 16;
			list[cnt++] = (1U << 15) | (1U << 16);
			for (unsigned bit = 20; bit <= 30; bit++) list[cnt++] = 1U << bit;
		}
		for (uint32_t i = 0; i < cnt; i++) {
			struct esp_sdr_rx_probe pr;
			memset(&pr, 0, sizeof pr);
			const int rc = esp_sdr_rx_rate_probe(list[i], cfg, 2000, &pr);
			P("probe bits %08lx cfg %08lx: rc %d, %8.3f MS/s, ctrl read %08lx, unwritten %4lu/1024, rms %5.1f LSB, "
			  "DC %ld,%ld, words %08lx %08lx %08lx %08lx\n", (unsigned long)list[i], (unsigned long)cfg, rc,
			  pr.rate_hz / 1e6, (unsigned long)pr.ctrl_read, (unsigned long)pr.sentinels, sqrt(pr.power),
			  (long)pr.dc_i, (long)pr.dc_q, (unsigned long)pr.first[0], (unsigned long)pr.first[1],
			  (unsigned long)pr.first[2], (unsigned long)pr.first[3]);
		}
	}
	else if (!strcmp(w[0], "selprobe") && n >= 2) { /* selprobe <field 0-4> [ctrl_hex [base_cfg_hex]]: sweep a selector */
		const unsigned fld = (unsigned)atoi(w[1]);
		const uint32_t bits = n > 2 ? (uint32_t)strtoul(w[2], NULL, 16) : (1U << 15);
		const uint32_t base = n > 3 ? (uint32_t)strtoul(w[3], NULL, 16) : 0x000c2040U;
		if (fld > 4 || !alloc_for(g.log2n)) return true;
		uint32_t *const pw = g.data; /* diagnostics use the capture buffer */
		g.p8 = false, g.raw = true;
		for (uint32_t v = 0; v < 64; v++) {
			const uint32_t cfg = (base & ~(0x3fU << (6 * fld))) | (v << (6 * fld));
			struct esp_sdr_rx_probe pr;
			const struct esp_sdr_rx_probe_req rq = {.ctrl_bits = bits, .config = cfg, .us = 1000, .words = pw, .nwords = 1024};
			const int rc = esp_sdr_rx_probe_ex(&rq, &pr);
			uint32_t a = ~0U, o = 0, t = 0, sent = 0;
			double s0 = 0, s1 = 0, q0 = 0, q1 = 0;
			for (int i = 0; i < 1024; i++) {
				const uint32_t x = pw[i];
				if (x == 0xa5a0055aU) { sent++; continue; }
				a &= x, o |= x;
				if (i) t |= x ^ pw[i - 1];
				const int32_t lo = (int32_t)(x << 22) >> 22, hi = (int32_t)(x << 12) >> 22;
				s0 += lo, q0 += (double)lo * lo, s1 += hi, q1 += (double)hi * hi;
			}
			const double m = 1024.0 - sent;
			P("sel f%u=%2lu cfg %08lx rc %d %6.2f MS/s: and %08lx or %08lx toggles %08lx, [9:0] mean %7.1f sd %6.1f, [19:10] "
			  "mean %7.1f sd %6.1f, w0 %08lx%s\n", fld, (unsigned long)v, (unsigned long)cfg, rc, pr.rate_hz / 1e6,
			  (unsigned long)a, (unsigned long)o, (unsigned long)t, s0 / m, sqrt(q0 / m - (s0 / m) * (s0 / m)), s1 / m,
			  sqrt(q1 / m - (s1 / m) * (s1 / m)), (unsigned long)pw[1023], sent ? " (sentinels)" : "");
		}
	}
	else if (!strcmp(w[0], "selwords") && n >= 2) { /* selwords <cfg_hex> [ctrl_hex]: words and a histogram of byte 0 */
		const uint32_t cfg = (uint32_t)strtoul(w[1], NULL, 16);
		const uint32_t bits = n > 2 ? (uint32_t)strtoul(w[2], NULL, 16) : (1U << 15);
		static uint16_t hist[256];
		if (!alloc_for(g.log2n)) return true;
		uint32_t *const pw = g.data;
		g.p8 = false, g.raw = true;
		struct esp_sdr_rx_probe pr;
		const struct esp_sdr_rx_probe_req rq = {.ctrl_bits = bits, .config = cfg, .us = 3000, .words = pw, .nwords = 16384};
		const int rc = esp_sdr_rx_probe_ex(&rq, &pr);
		memset(hist, 0, sizeof hist);
		uint32_t runs = 0, longest = 0, cur = 1;
		for (int i = 0; i < 16384; i++) {
			hist[pw[i] & 0xffU]++;
			if (i && (pw[i] & 0xffU) != (pw[i - 1] & 0xffU)) {
				runs++;
				if (cur > longest) longest = cur;
				cur = 1;
			} else if (i) cur++;
		}
		P("selwords cfg %08lx: rc %d, %.2f MS/s; byte 0 changes %lu times in 16384 words (longest run %lu); words:\n",
		  (unsigned long)cfg, rc, pr.rate_hz / 1e6, (unsigned long)runs, (unsigned long)longest);
		for (int i = 0; i < 64; i++) P("%08lx%s", (unsigned long)pw[i], i % 8 == 7 ? "\n" : " ");
		P("byte 0 histogram (value:count):");
		for (int v = 0; v < 256; v++) if (hist[v]) P(" %02x:%u", v, hist[v]);
		P("\n");
	}
	else if (!strcmp(w[0], "selraw") && n >= 3) { /* selraw <cfg_hex> <nwords <= 16384> [ctrl_hex]: raw bus words as hex */
		const uint32_t cfg = (uint32_t)strtoul(w[1], NULL, 16);
		uint32_t nw = (uint32_t)atoi(w[2]);
		const uint32_t bits = n > 3 ? (uint32_t)strtoul(w[3], NULL, 16) : (1U << 15);
		if (nw == 0U || nw > 16384U) nw = 16384U;
		if (!alloc_for(g.log2n)) return true;
		uint32_t *const pw = g.data;
		g.p8 = false, g.raw = true;
		struct esp_sdr_rx_probe pr;
		const struct esp_sdr_rx_probe_req rq = {.ctrl_bits = bits, .config = cfg, .us = 3000, .words = pw, .nwords = nw};
		const int rc = esp_sdr_rx_probe_ex(&rq, &pr);
		P("selraw cfg %08lx: rc %d, %.3f MS/s, %lu words\n", (unsigned long)cfg, rc, pr.rate_hz / 1e6, (unsigned long)nw);
		for (uint32_t i = 0; i < nw; i += 16) {
			P("W%lu", (unsigned long)i);
			for (uint32_t j = i; j < i + 16 && j < nw; j++) P(" %08lx", (unsigned long)pw[j]);
			P("\n");
		}
	}
	else if (!strcmp(w[0], "pokeprobe") && n >= 2) { /* pokeprobe <addr_hex> [mask_hex [ctrl_hex]]: flip one bit at a time */
		const uint32_t addr = (uint32_t)strtoul(w[1], NULL, 16);
		const uint32_t mask = n > 2 ? (uint32_t)strtoul(w[2], NULL, 16) : 0xffffffffU;
		const uint32_t bits = n > 3 ? (uint32_t)strtoul(w[3], NULL, 16) : (1U << 15);
		if (!alloc_for(g.log2n)) return true;
		uint32_t *const pw = g.data;
		g.p8 = false, g.raw = true;
		struct pstat { uint32_t rate, rd, a, o, sent; double mi, mq, si, sq; int rc; } b0, x;
		const uint32_t old = REG_READ(addr);
		uint32_t wmask = 0, shown = 0;
		for (int bit = -1; bit < 32; bit++) {
			if (bit >= 0 && !(mask & (1U << bit))) continue;
			struct esp_sdr_rx_probe pr;
			memset(&pr, 0, sizeof pr);
			const struct esp_sdr_rx_probe_req rq = {.ctrl_bits = bits, .config = 0x000c2040U, .us = 1000, .words = pw,
								.nwords = 2048, .poke_addr = bit < 0 ? 0U : addr,
								.poke_val = bit < 0 ? 0U : old ^ (1U << bit)};
			struct pstat *st = bit < 0 ? &b0 : &x;
			st->rc = esp_sdr_rx_probe_ex(&rq, &pr);
			st->rate = pr.rate_hz, st->rd = pr.poke_read, st->a = ~0U, st->o = 0, st->sent = 0;
			double s0 = 0, s1 = 0, q0 = 0, q1 = 0;
			for (int i = 0; i < 2048; i++) {
				const uint32_t v = pw[i];
				if (v == 0xa5a0055aU) { st->sent++; continue; }
				st->a &= v, st->o |= v;
				const int32_t q = (int32_t)(v << 22) >> 22, ii = (int32_t)(v << 12) >> 22;
				s0 += q, q0 += (double)q * q, s1 += ii, q1 += (double)ii * ii;
			}
			const double m = st->sent < 2048U ? 2048.0 - st->sent : 1.0;
			st->mq = s0 / m, st->mi = s1 / m, st->sq = sqrt(fmax(0, q0 / m - st->mq * st->mq)), st->si = sqrt(fmax(0, q1 / m - st->mi * st->mi));
			if (bit < 0) continue;
			if (st->rd == (old ^ (1U << bit))) wmask |= 1U << bit;
			const bool diff = st->rc != 0 || fabs((double)st->rate - b0.rate) > 0.01 * b0.rate || st->sent != b0.sent ||
					  ((st->a ^ b0.a) & 0xfff00000U) || ((st->o ^ b0.o) & 0xfff00000U) ||
					  fabs(st->mi - b0.mi) > 15 || fabs(st->mq - b0.mq) > 15 ||
					  st->si > 2.0 * b0.si + 1 || st->sq > 2.0 * b0.sq + 1 || st->si < 0.5 * b0.si || st->sq < 0.5 * b0.sq;
			if (diff && shown++ < 40)
				P("  %08lx bit %2d (wrote %08lx read %08lx): rc %d %.3f MS/s, unwritten %lu, and %08lx or %08lx, "
				  "I %.1f sd %.1f, Q %.1f sd %.1f\n", (unsigned long)addr, bit, (unsigned long)(old ^ (1U << bit)),
				  (unsigned long)st->rd, st->rc, st->rate / 1e6, (unsigned long)st->sent, (unsigned long)st->a,
				  (unsigned long)st->o, st->mi, st->si, st->mq, st->sq);
		}
		P("pokeprobe %08lx = %08lx (now %08lx): writable bits %08lx, %lu bits changed the capture; baseline %.3f MS/s, "
		  "I %.1f sd %.1f, Q %.1f sd %.1f\n", (unsigned long)addr, (unsigned long)old, (unsigned long)REG_READ(addr),
		  (unsigned long)wmask, (unsigned long)shown, b0.rate / 1e6, b0.mi, b0.si, b0.mq, b0.sq);
	}
	else if (!strcmp(w[0], "regscan") && n >= 3) { /* regscan <addr_hex> <count> [ctrl_hex]: idle vs capture running */
		const uint32_t a0 = (uint32_t)strtoul(w[1], NULL, 16) & ~3U, cnt = (uint32_t)strtoul(w[2], NULL, 0);
		const uint32_t bits = n > 3 ? (uint32_t)strtoul(w[3], NULL, 16) : (1U << 15);
		if (cnt == 0 || cnt > 1024 || !alloc_for(g.log2n)) return true;
		uint32_t *const idle = g.data, *const live = g.data + 1024, *const idle2 = g.data + 2048, *const live2 = g.data + 3072;
		struct esp_sdr_rx_probe pr;
		struct esp_sdr_rx_probe_req rq = {.ctrl_bits = bits, .config = 0x000c2040U, .us = 2000,
						  .scan = (const volatile uint32_t *)a0, .nscan = cnt, .scan_idle = idle, .scan_run = live};
		int rc = esp_sdr_rx_probe_ex(&rq, &pr);
		rq.scan_idle = idle2, rq.scan_run = live2;
		rc |= esp_sdr_rx_probe_ex(&rq, &pr);
		unsigned nz = 0, chg = 0;
		for (uint32_t i = 0; i < cnt; i++) {
			const bool z = !idle[i] && !live[i] && !idle2[i] && !live2[i];
			nz += !z;
			const bool c = idle[i] != live[i] || idle[i] != idle2[i] || live[i] != live2[i];
			chg += c;
			if (!z) P("  %08lx: idle %08lx %08lx run %08lx %08lx%s\n", (unsigned long)(a0 + 4 * i), (unsigned long)idle[i],
				  (unsigned long)idle2[i], (unsigned long)live[i], (unsigned long)live2[i],
				  idle[i] != live[i] || idle2[i] != live2[i] ? (idle[i] == idle2[i] && live[i] == live2[i] ? "  RUN" : "  RUN*")
				  : idle[i] != idle2[i] ? "  VARIES" : "");
		}
		P("regscan %08lx +%lu: rc %d, %u nonzero, %u change (RUN: differs while capturing; *: also varies)\n",
		  (unsigned long)a0, (unsigned long)cnt, rc, nz, chg);
	}
	else if (!strcmp(w[0], "bandpow") && n >= 2) { /* bandpow <rate idx> [bursts]: noise spectrum in 16 bands */
		const enum esp_sdr_rate rt = (enum esp_sdr_rate)atoi(w[1]);
		const int bursts = n > 2 ? atoi(w[2]) : 16;
		const double fs = esp_sdr_rx_rate_hz(rt);
		double band[16] = {0}, tot = 0, rms = 0;
		const unsigned old_log2n = g.log2n;
		if (fs == 0 || !alloc_for(12)) return true;
		for (int k = 0; k < bursts; k++) {
			struct esp_sdr_rx_burst bu;
			if (esp_sdr_rx_capture_at(rt, 4096, &bu, 0, 1000, NULL) != 0) { P("bandpow: capture failed\n"); break; }
			int64_t si = 0, sq = 0;
			for (int i = 0; i < 4096; i++) si += (int32_t)(bu.words[i] << 12) >> 22, sq += (int32_t)(bu.words[i] << 22) >> 22;
			const int32_t mi = (int32_t)(si / 4096), mq = (int32_t)(sq / 4096);
			for (int i = 0; i < 4096; i++) {
				const int32_t a = ((int32_t)(bu.words[i] << 12) >> 22) - mi, b = ((int32_t)(bu.words[i] << 22) >> 22) - mq;
				g.data[i] = bf_word(a * 16, b * 16);
				rms += (double)(a * a + b * b) / 4096 / bursts;
			}
			g.p8 = false, g.raw = false, g.ref_ok = false;
			if (!work_begin()) break;
			bigfft_forward(&g.f);
			work_end();
			for (uint32_t q = 0; q < 4096; q++) {
				double re, im;
				bigfft_spectrum_at(&g.f, q, &re, &im);
				const uint32_t sb = ((q + 2048U) & 4095U) / 256U; /* band 0 = -fs/2 */
				band[sb] += re * re + im * im;
				tot += re * re + im * im;
			}
		}
		P("bandpow at %.0f MS/s, lpf as set, %d x 4096 samples, rms %.2f LSB (DC removed); share per band of fs/16:\n",
		  fs / 1e6, bursts, sqrt(rms));
		for (int i = 0; i < 16; i++)
			P("  %+7.2f..%+7.2f MHz %5.1f%% %s\n", (-fs / 2 + i * fs / 16) / 1e6, (-fs / 2 + (i + 1) * fs / 16) / 1e6,
			  100 * band[i] / tot, i == 8 ? "(DC bin removed by the mean)" : "");
		(void)alloc_for(old_log2n);
	}
	else if (!strcmp(w[0], "lpf") && n == 2) P("lpf %s: %d\n", w[1], esp_sdr_rx_set_lpf(atoi(w[1])));
	else if (!strcmp(w[0], "blk") && n == 2) {
		const unsigned b = (unsigned)atoi(w[1]);
		if (b == 0U || b == BF_B || b == BF_B_MAX) g_blk = b;
		P("blk: %u (%s)\n", g_blk, g_blk ? "columns per block, work in the dump banks" : "bigfft's own heap buffers");
	}
	else if (!strcmp(w[0], "rate") && n == 2) { RATE = (enum esp_sdr_rate)atoi(w[1]); P("rate %d\n", (int)RATE); }
	else if (!strcmp(w[0], "burst") && n == 2) { /* burst <rate idx>: the known-good one-bank capture, 4096 */
		struct esp_sdr_rx_burst b;
		const int rc = esp_sdr_rx_capture_at((enum esp_sdr_rate)atoi(w[1]), 4096, &b, 0, 1000, NULL);
		if (rc == 0) {
			memcpy(g.data, b.words, 4096 * 4);
			g.p8 = false, g.raw = true;
		}
		P("burst: rc %d\n", rc);
	}
	else if (!strcmp(w[0], "dump") && n == 3) { /* dump <from> <count>: samples of the last capture */
		const uint32_t from = (uint32_t)strtoul(w[1], NULL, 0), cnt = (uint32_t)strtoul(w[2], NULL, 0);
		for (uint32_t i = from; i < from + cnt && i < (1UL << g.log2n); i++) {
			int32_t a, b;
			sample_at(i, &a, &b);
			P("%ld,%ld%s", (long)a, (long)b, (i - from) % 16U == 15U ? "\n" : " ");
		}
		P("\n");
	}
	else if (!strcmp(w[0], "hexd") && n == 3) { /* hexd <from> <count>: packed capture (stream .. 3) as hex, I then Q */
		const uint32_t from = (uint32_t)strtoul(w[1], NULL, 0), cnt = (uint32_t)strtoul(w[2], NULL, 0);
		const uint32_t end = from + cnt < (1UL << g.log2n) ? from + cnt : (1UL << g.log2n);
		if (!g.p8) P("hexd: needs a packed capture (stream <log2n> 1 3)\n");
		else {
			static char line[4 * 128 + 16];
			static const char hx[] = "0123456789abcdef";
			const uint16_t *const s = (const uint16_t *)g.data;
			for (uint32_t i = from; i < end;) {
				char *o = line + sprintf(line, "H%lu ", (unsigned long)i);
				for (unsigned k = 0; k < 128U && i < end; k++, i++) {
					const uint16_t v = s[i];
					*o++ = hx[v >> 12], *o++ = hx[(v >> 8) & 15U], *o++ = hx[(v >> 4) & 15U], *o++ = hx[v & 15U];
				}
				*o++ = '\n';
				sdr_console_write(line, (size_t)(o - line));
			}
		}
	}
	else if (!strcmp(w[0], "synth") && n == 2) P("synth %d\n", g.synth = atoi(w[1]) != 0);
	else if (!strcmp(w[0], "check")) cmd_check(n > 1 ? (unsigned)atoi(w[1]) : g.log2n);
	else if (!strcmp(w[0], "bench")) cmd_bench(n > 1 ? (unsigned)atoi(w[1]) : g.log2n);
	else if (!strcmp(w[0], "flat")) cmd_flat(n > 1 ? (unsigned)atoi(w[1]) : g.log2n);
	else if (!strcmp(w[0], "size") && n == 2) {
		const unsigned l = (unsigned)atoi(w[1]);
		if (l < BF_LOG2N_MIN || l > BF_LOG2N_MAX) P("size: %u..%u\n", BF_LOG2N_MIN, BF_LOG2N_MAX);
		else if (alloc_for(l))
			P("size: 2^%u = %lu samples, %.1f ms at 16 MS/s; psram free %u, largest %u\n", l, 1UL << l,
			  (1UL << l) / FS * 1e3, (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
			  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
	} else if (!strcmp(w[0], "chirp") && n == 3) {
		g.L = (unsigned)atoi(w[1]);
		g.bw = strtof(w[2], NULL);
		g.ref_ok = false;
		P("chirp: L %u per half, sweep %.3f of fs (%.2f MHz)\n", g.L, g.bw, g.bw * FS / 1e6);
	} else if (!strcmp(w[0], "corr")) cmd_corr(n, w);
	else if (!strcmp(w[0], "run")) cmd_run(n > 1 ? atoi(w[1]) : 10, n > 2 ? atof(w[2]) : -99.0);
	else if (!strcmp(w[0], "freq") && n == 2) P("freq %s: %d\n", w[1], esp_sdr_set_freq((uint32_t)atoi(w[1])));
	else if (!strcmp(w[0], "gain") && n == 2) P("gain %s: %d\n", w[1], esp_sdr_rx_set_gain(atoi(w[1])));
	else if (!strcmp(w[0], "heap"))
		P("heap internal %u (min %u), psram %u, stack unused %u\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (unsigned)uxTaskGetStackHighWaterMark(NULL));
	else return false;
	return true;
}

static int no_sim(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_none(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }

#define DEFAULT_MHZ 2200U

static void corr_task(void *arg)
{
	(void)arg;
	P("chirp_corr %s idf %s reset=%d (receive only)\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	int32_t ppb = 0;
	(void)board_xtal_load(&ppb);
	int rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(40);
	if (rc == 0) rc = esp_sdr_set_freq(DEFAULT_MHZ);
	if (rc != 0) P("chirp_corr: radio start failed (%d)\n", rc);
	if (pack_selftest() != 0) P("chirp_corr: pack8 self-test FAILED (the capture packing is wrong)\n");
	if (unpack_selftest() != 0) P("chirp_corr: unpack self-test FAILED\n");
	if (dec_selftest(sdr_console_printf) != 0) P("chirp_corr: decimator self-test FAILED\n");
	const int kt = bigfft_kernel_selftest();
	if (kt != 0) P("chirp_corr: bigfft PIE kernel self-test FAILED (mask 0x%x)\n", kt);
	if (!alloc_for(g.log2n)) P("chirp_corr: no buffers\n");
	else { /* one capture to warm up (installs the DMA driver) */
		struct esp_sdr_rx_stream_stats st;
		(void)capture(&st);
	}
	P("chirp_corr: ready at %u MHz, crystal %ld ppb, 2^%u points; psram free %u, internal free %u\n"
	  "commands: stream [log2n [reps [mode]]], check [log2n], bench [log2n], flat [log2n], size <log2n>, chirp <L> <bw>,\n"
	  "  corr [snr_db [delay [df_hz]]], run <count> [snr_db], freq <MHz>, gain <idx>, heap\n"
	  "  live <s> [snr_db [lpf]] (40 MS/s -> 1 MS/s, correlation on core 0), decgain <log2>, decresp, dectest\n"
	  "  433 MHz: tone <MHz> [bursts], sweep <from> <to> <step> [bursts [peaks]], gpio [ms] (receivers on 38/39, 47/48)\n"
		  "  LO: losplit <MHz>, i2cr <blk> [from [n]], i2cw <blk> <reg> <hex>, ovr <blk> <reg> <keep> <set> | ovr off,\n"
		  "  FE: rd <addr> [n], wr <addr> <val> [mask] (FE/FE2 only), pbus <row> <col> [val],\n"
		  "      valsweep <blk> <reg> <from> <to> <MHz> [bursts], adcdiv <0-3> [pulse] (BBPLL ADC divider, restored),\n"
		  "      relock <0-3> [stage 0-5] (BBPLL re-locked with that DIV_ADC, measured, re-locked back), relockres,\n"
		  "      capscan <MHz> [r2 [r7 [blk reg val]]] (VCO cap code vs window status), vcoext 0|1|2 (0x62:2 bit 3 below the cap range),\n"
		  "      vcof <cal_MHz> <cap|-1> <r2|-1> <from_kHz> <to_kHz> <step_kHz> [blk reg val]x0..4 (VCO edges, crystal comb),\n"
		  "      vcohold <cal_MHz> <cap|-1> <r2|-1> <target_kHz> [blk reg val]x0..4 (vcof, left in place; freq undoes),\n"
		  "      bpow <ms> [thr_dB] (gapless power in 4 us blocks: bursts, band spectrum, OFDM lag correlation),\n"
		  "      sdmjump <cal_MHz> <target_kHz> [mode], lostep <MHz> <tone_kHz> <step_kHz> <mode> [B [blk reg val]],\n"
		  "      pn <MHz> <tone_kHz> [blk reg val] (phase noise around a tone, dBc/Hz per offset band),\n"
		  "      lf <tone_kHz> <half_kHz> <flags> [bbrrvv,...] (RX PLL step response folded over 64 us periods; flags 1 recal, 2 no steps),\n"
		  "      shape <MHz> <tone_kHz> [blk reg val [reg2 val2]] (tone, image, noise bands), rwtest <blk> <from> <to>\n"
		  "  probes: rateprobe, selprobe <field>, selwords <cfg>, regscan <addr> <n>, pokeprobe <addr> [mask], bandpow, lpf\n"
	  "  diagnostics: dump <from> <count>, burst <rate>, rate <idx>, packtest, pietest, synth 0|1, dirty, psram, mem,\n"
	  "  blk 32|16|0 (bigfft work: dump banks with 32/16-column blocks, or own heap buffers)\n"
	  "  stream modes: 3 packed DMA (default capture), 1 read only, 0 CPU convert / 2 raw copy (too slow for 16 MS/s)\n",
	  DEFAULT_MHZ, (long)ppb, g.log2n, (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
	  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	static const struct lab_shell shell = {build_stamp, no_sim, sim_none, sim_clear, run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(corr_task, "corr", 16384, NULL, 5, NULL, CORR_CORE) != pdPASS)
		P("chirp_corr: no memory for the task\n");
}
