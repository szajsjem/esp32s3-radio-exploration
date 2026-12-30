/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here.
 *
 * Stream capture (esp_sdr_rx.h): the dump engine runs as a 16384-word ring for as long as the caller wants,
 * interrupts enabled. A bank the engine owns reads back as its four-word write buffer, not the samples, so the
 * engine visits the capture bank and DAC banks 1 and 2 in turn, STREAM_UNIT (15360) words each (as span capture does),
 * and the reader hands out a visit once the engine has moved on. Each switch is a few microseconds with
 * interrupts masked; the seam is found by sentinels in windows around it. Overwrites the DAC banks.
 */

#include <errno.h>

#include "esp_sdr_priv.h"

#define DUMP_WRITE_INDEX_REG 0x60033d60U
#define RING_WORDS 16384U
#define RING_MASK  (RING_WORDS - 1U)
#define BANKS      3U
/* Words per bank visit. A visit (UNIT plus the switch's lateness) must stay under the ring. */
#define STREAM_UNIT 15360U
/* Sentinel windows around each switch: LEAD words before the nominal boundary, WIN after it. */
#define WIN  512U
#define LEAD 16U
/* Masked spin before a switch, in words; and how far the engine must be past a switch before its seam is read. */
#define APPROACH 64U
#define SETTLE   32U
#define GAIN_SETTLE_US 2000U
/* The clock-to-index estimate is fixed point over a 32-bit cycle span: keep runs well inside it. */
#define STREAM_MAX_SAMPLES (1UL << 28)

_Static_assert(STREAM_UNIT + WIN + LEAD < RING_WORDS, "a visit must not lap its own bank");
_Static_assert(STREAM_UNIT >= WIN + LEAD, "a bank's start and end windows must not overlap");

static uint32_t stream_lanes = DUMP_CONFIG_IQ;

void esp_sdr_rx_stream_set_lanes(uint32_t config)
{
	stream_lanes = config != 0U ? config : DUMP_CONFIG_IQ;
}

static uint32_t *const bank_words[BANKS] = {
	__esp_sdr_bank_start, __esp_sdr_bank1_start, __esp_sdr_bank0_start,
};
/* MAC_DUMP_USAGE one-hot bit of each: bank n of the engine is at DUMP_BANK0_ADDR + n * 64 KiB. */
static const uint8_t bank_bit[BANKS] = {2, 1, 0};

struct clock {
	uint64_t t0;
	uint64_t inv; /* samples per cycle, Q32 */
	uint32_t w0;
};

static ALWAYS_INLINE uint32_t write_index(void)
{
	return REG_READ(DUMP_WRITE_INDEX_REG) & RING_MASK;
}

/* The engine's write position as a sample count since the start: the index unwrapped by the clock. */
static ALWAYS_INLINE uint64_t position(const struct clock *c)
{
	const uint32_t wi = write_index();
	const uint64_t est = c->w0 + (((sdr_cycles64() - c->t0) * c->inv) >> 32);
	const int32_t d = (int32_t)((wi - (uint32_t)est + RING_WORDS / 2U) & RING_MASK) - (int32_t)(RING_WORDS / 2U);

	return (uint64_t)((int64_t)est + d);
}

static ALWAYS_INLINE void select_bank(uint32_t saved, unsigned int k)
{
	DUMP_USAGE_WRITE((saved & ~DUMP_USAGE_M) | (BIT(bank_bit[k]) << DUMP_USAGE_S));
}

static void mark(uint32_t *bank, uint64_t at, uint32_t count)
{
	for (uint32_t j = 0; j < count; j++) bank[(uint32_t)(at + j) & RING_MASK] = SENTINEL;
}

int esp_sdr_rx_stream(enum esp_sdr_rate rate, size_t skip, size_t total, esp_sdr_rx_stream_fn_t fn,
		      void *user, struct esp_sdr_rx_stream_stats *st)
{
	const uint32_t rate_hz = esp_sdr_rx_rate_hz(rate);
	struct esp_sdr_rx_stream_stats s = {0};
	struct clock clk;
	uint32_t bits, ctrl, saved;
	uint64_t b, from, delivered = 0;
	unsigned int cur = 0;
	int ret = 0;

	switch (rate) {
	case ESP_SDR_RATE_40MSPS:
		bits = DUMP_CTRL_40MSPS;
		break;
	case ESP_SDR_RATE_16MSPS:
		bits = DUMP_CTRL_16MSPS;
		break;
	case ESP_SDR_RATE_80MSPS:
		bits = 0U;
		break;
	default:
		return -EINVAL;
	}
	if (fn == NULL || total == 0U || (uint64_t)skip + total > STREAM_MAX_SAMPLES) return -EINVAL;
	ctrl = DUMP_CTRL_CIRCULAR | bits;
	clk.inv = ((uint64_t)rate_hz << 32) / sdr_cycles_per_sec();
	s.min_slack = UINT32_MAX;

	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	/* Re-forcing a lost gain steps the DC offset and gain: let it settle before the first sample. */
	if (esp_sdr_rx_gain_refresh()) sdr_busy_wait_us(GAIN_SETTLE_US);

	/* The first visit starts wherever the engine does: its end window is the whole bank. */
	mark(bank_words[0], 0, RING_WORDS);
	saved = DUMP_USAGE_READ();
	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(DUMP_CONFIG_REG, stream_lanes);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	select_bank(saved, 0);
	clk.t0 = sdr_cycles64();
	REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_CTRL_RUN);
	clk.w0 = write_index();
	s.t0 = clk.t0;
	from = clk.w0; /* written in this visit from here on */
	b = clk.w0;

	while (delivered < total) {
		const unsigned int next = (cur + 1U) % BANKS;
		uint32_t *const nb = bank_words[next];
		uint64_t pos, sel, seam;
		uint32_t j;
		sdr_irq_state_t key;

		/* The next bank's last visit went to fn one visit ago (fn waits for its own use of the visit before:
		 * see esp_sdr_rx.h). Mark its windows, then switch to it at the boundary. */
		b += STREAM_UNIT;
		mark(nb, b - LEAD, LEAD + WIN);
		mark(nb, b + STREAM_UNIT - LEAD, LEAD + WIN);
		pos = position(&clk);
		if (pos + APPROACH + SETTLE > b + WIN) {
			s.overruns++;
			ret = -EOVERFLOW;
			break;
		}
		if (pos < b && b - pos < s.min_slack) s.min_slack = (uint32_t)(b - pos);
		while (position(&clk) + APPROACH < b) {
		}
		key = sdr_irq_mask();
		while (position(&clk) < b) {
		}
		select_bank(saved, next);
		sel = position(&clk);
		sdr_irq_restore(key);
		s.polls++;
		if (sel + SETTLE > b + WIN) { /* held off just before the mask: the seam may be past the window */
			s.overruns++;
			ret = -EOVERFLOW;
			break;
		}
		while (position(&clk) < sel + SETTLE) {
		}

		/* The old bank is the engine's no longer: the seam is the first word of its end window left sentinel.
		 * The visit's start is checked the same way, now that its bank can be read: sentinel just before,
		 * written from there (the first visit starts wherever the engine did). */
		{
			const uint32_t *const ob = bank_words[cur];

			for (j = 0; j < LEAD + WIN && ob[(uint32_t)(b - LEAD + j) & RING_MASK] != SENTINEL; j++) {
			}
			seam = b - LEAD + j;
			if (j == 0U || j == LEAD + WIN ||
			    (s.polls > 1U && (ob[(uint32_t)from & RING_MASK] == SENTINEL ||
					      ob[(uint32_t)(from - 1U) & RING_MASK] != SENTINEL))) {
				ret = -EIO;
				break;
			}
		}
		if (seam > b && seam - b > s.max_lag) s.max_lag = (uint32_t)(seam - b);

		/* Hand out the finished visit [from, seam) of the old bank: up to two runs (the ring wraps). */
		while (from < seam && delivered < total) {
			const uint32_t at = (uint32_t)from & RING_MASK;
			uint64_t n = seam - from;

			if (n > RING_WORDS - at) n = RING_WORDS - at;
			if (skip != 0U) {
				const uint64_t k = n < skip ? n : skip;

				skip -= (size_t)k;
				from += k;
				continue;
			}
			if (n > total - delivered) n = total - delivered;
			delivered += n;
			from += n;
			if (fn(user, bank_words[cur] + at, (size_t)n) != 0) {
				ret = -ECANCELED;
				goto done;
			}
		}
		from = seam;
		cur = next;
	}
done:
	s.cycles = (uint32_t)(sdr_cycles64() - clk.t0);
	REG_WRITE(DUMP_CTRL_REG, 0);
	esp_sdr_dump_disarm(saved);
	sdr_mutex_unlock(&esp_sdr_lock);
	s.samples = (uint32_t)delivered;
	if (s.min_slack == UINT32_MAX) s.min_slack = 0;
	if (st != NULL) *st = s;
	return ret;
}

int esp_sdr_rx_probe_ex(const struct esp_sdr_rx_probe_req *rq, struct esp_sdr_rx_probe *out)
{
	const uint32_t cps = sdr_cycles_per_sec();
	uint32_t saved, last, words = 0, zeros = 0;
	uint64_t t0, t1;
	int64_t si = 0, sq = 0;
	uint64_t sp = 0;
	uint32_t poke_old = 0;
	bool scanned = false;

	if (rq == NULL || out == NULL || rq->us == 0U || rq->us > 100000U || rq->nwords > RING_WORDS ||
	    (rq->nscan != 0U && (rq->scan == NULL || rq->scan_idle == NULL || rq->scan_run == NULL)) ||
	    (rq->poke_addr != 0U && (rq->poke_addr < 0x60033d00U || rq->poke_addr > 0x60033dfcU || (rq->poke_addr & 3U) ||
				     rq->poke_addr == DAC_TRIG_REG || rq->poke_addr == DUMP_CTRL_REG)))
		return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	for (uint32_t j = 0; j < rq->nscan; j++) rq->scan_idle[j] = rq->scan[j];
	mark(bank_words[0], 0, RING_WORDS);
	saved = DUMP_USAGE_READ();
	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(DUMP_CONFIG_REG, rq->config);
	REG_WRITE(DUMP_CTRL_REG, DUMP_CTRL_CIRCULAR | rq->ctrl_bits);
	if (rq->poke_addr != 0U) {
		poke_old = REG_READ(rq->poke_addr);
		REG_WRITE(rq->poke_addr, rq->poke_val);
		out->poke_read = REG_READ(rq->poke_addr);
	}
	select_bank(saved, 0);
	REG_WRITE(DUMP_CTRL_REG, DUMP_CTRL_CIRCULAR | rq->ctrl_bits | DUMP_CTRL_RUN);
	/* Unwrapped index steps: poll often enough that a step stays below half the ring even at 80 MS/s. */
	last = write_index();
	t0 = sdr_cycles64();
	const uint64_t end = t0 + (uint64_t)rq->us * (cps / 1000000U);
	do {
		const uint32_t wi = write_index();
		words += (wi - last) & RING_MASK;
		last = wi;
		t1 = sdr_cycles64();
		if (!scanned && t1 > t0 + (end - t0) / 2U) { /* the registers once, mid-run (index steps stay small) */
			for (uint32_t j = 0; j < rq->nscan; j++) rq->scan_run[j] = rq->scan[j];
			scanned = true;
		}
	} while (t1 < end);
	out->ctrl_read = REG_READ(DUMP_CTRL_REG);
	REG_WRITE(DUMP_CTRL_REG, 0);
	if (rq->poke_addr != 0U) REG_WRITE(rq->poke_addr, poke_old);
	esp_sdr_dump_disarm(saved);
	REG_WRITE(DUMP_CONFIG_REG, DUMP_CONFIG_IQ);
	/* The bank after the run: the last words before the index (sentinels where nothing landed). */
	for (uint32_t j = 0; j < rq->nwords; j++) rq->words[j] = bank_words[0][(last - rq->nwords + j) & RING_MASK];
	for (uint32_t j = 0; j < 1024U; j++) {
		const uint32_t v = bank_words[0][(last - 1024U + j) & RING_MASK];
		if (v == SENTINEL) {
			zeros++;
			continue;
		}
		const int32_t i = (int32_t)(v << 12) >> 22, q = (int32_t)(v << 22) >> 22;
		si += i;
		sq += q;
		sp += (uint64_t)(i * i + q * q);
		if (j < 8U) out->first[j] = v;
	}
	sdr_mutex_unlock(&esp_sdr_lock);
	out->rate_hz = (uint32_t)((uint64_t)words * cps / (t1 - t0));
	out->sentinels = zeros;
	const uint32_t got = 1024U - zeros;
	out->dc_i = got ? (int32_t)(si / got) : 0;
	out->dc_q = got ? (int32_t)(sq / got) : 0;
	out->power = got ? (uint32_t)(sp / got) : 0;
	return 0;
}

int esp_sdr_rx_rate_probe(uint32_t ctrl_bits, uint32_t config, uint32_t us, struct esp_sdr_rx_probe *out)
{
	const struct esp_sdr_rx_probe_req rq = {.ctrl_bits = ctrl_bits, .config = config, .us = us};

	return esp_sdr_rx_probe_ex(&rq, out);
}
