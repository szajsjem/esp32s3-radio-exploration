/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The decimator's driver, FIR design and C models (dec.h). */
#include "dec.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"

#include "bigfft.h"

_Static_assert(offsetof(struct dec4_args, k) == 32, "dec.S reads k at 32");
_Static_assert(4U * DEC_NV >= DEC_TAPS + 3U && DEC_NV % 2U == 0U, "phase tables");
_Static_assert(DEC_PIECE % DEC_GROUP == 0U, "pieces of whole groups");

#define LANE_MASK 0x0ffc03ffU
#define LANE_FLIP 0x08000200U
static const uint32_t k1[12] __attribute__((aligned(16))) = {
	LANE_MASK, LANE_MASK, LANE_MASK, LANE_MASK, LANE_FLIP, LANE_FLIP, LANE_FLIP, LANE_FLIP,
	0x00010004U, 0x00010004U, 0x00010004U, 0x00010004U,
};
static const uint32_t k3[12] __attribute__((aligned(16))) = {
	0x00030003U, 0x00030003U, 0x00030003U, 0x00030003U, 0x00010001U, 0x00010001U, 0x00010001U, 0x00010001U,
	0x20002000U, 0x20002000U, 0x20002000U, 0x20002000U,
};

static double bessel_i0(double x)
{
	double s = 1.0, t = 1.0;
	for (int k = 1; k < 50; k++) {
		const double u = x / (2.0 * k);
		t *= u * u;
		s += t;
	}
	return s;
}

/* Kaiser-windowed sinc, cutoff 0.5 MHz at 5 MS/s, beta 5.65 (about 60 dB), Q15 with the sum exactly 32768. */
static void design(int16_t *c)
{
	const double fc = 0.1, beta = 5.65, m0 = (DEC_TAPS - 1U) / 2.0;
	double h[DEC_TAPS], sum = 0;
	for (unsigned n = 0; n < DEC_TAPS; n++) {
		const double m = n - m0, r = (n - m0) / m0;
		const double s = m == 0 ? 2.0 * fc : sin(2.0 * M_PI * fc * m) / (M_PI * m);
		h[n] = s * bessel_i0(beta * sqrt(fmax(0.0, 1.0 - r * r))) / bessel_i0(beta);
		sum += h[n];
	}
	int32_t tot = 0;
	for (unsigned n = 0; n < DEC_TAPS; n++) {
		c[n] = (int16_t)lrint(h[n] / sum * 32768.0);
		tot += c[n];
	}
	c[DEC_TAPS / 2U] += (int16_t)(32768 - tot);
}

/* Phase table r: coefficient vector lanes from the aligned sample below a window starting at phase r. */
static void tables(struct dec *d)
{
	for (unsigned r = 0; r < 4; r++)
		for (unsigned j = 0; j < 4U * (DEC_NV + 2U); j++) {
			const int t = (int)j - (int)r;
			const int16_t v = t >= 0 && t < (int)DEC_TAPS ? d->taps[t] : 0;
			d->coef[r][2U * j] = v;
			d->coef[r][2U * j + 1U] = v;
		}
}

static void set_k(struct dec *d)
{
	const int dq = (d->dc_q8[0] + 128) >> 8, di = (d->dc_q8[1] + 128) >> 8;
	for (int i = 0; i < 4; i++) {
		d->a4.k[i] = 0x00010001U;
		d->a4.k[4 + i] = (uint32_t)(uint16_t)dq | ((uint32_t)(uint16_t)di << 16);
		d->a4.k[8 + i] = 0xff80ff80U;
		d->a4.k[12 + i] = 0x007f007fU;
	}
}

void dec_reset(struct dec *d)
{
	memset(d->st1, 0, sizeof d->st1);
	memset(d->st2, 0, sizeof d->st2);
	memset(d->st3, 0, sizeof d->st3);
	memset(d->h, 0, sizeof d->h);
	d->hlen = 0, d->s = 0, d->ncarry = 0, d->aligned = false;
	d->wpos = 0, d->max_cyc = 0, d->calls = 0, d->raw = 0, d->stop = 0, d->resyncs = 0;
	d->dc_q8[0] = d->dc_q8[1] = 0;
	/* 19 = 15 (Q15 taps) + 4 (16 per LSB); dec.S shifts the last 3 after the partial sums. */
	d->a4.shift = (uint32_t)(16 - d->gain);
	d->a4.coef = &d->coef[0][0];
	d->a4.cstride = sizeof d->coef[0];
	d->a4.nv2 = DEC_NV / 2U;
	set_k(d);
}

struct dec *dec_new(uint16_t *ring, uint32_t ring_n, int gain)
{
	struct dec *d = heap_caps_aligned_alloc(16, sizeof(*d), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (d == NULL) return NULL;
	memset(d, 0, sizeof(*d));
	design(d->taps);
	tables(d);
	d->ring = ring, d->ring_n = ring_n & ~3U, d->gain = gain, d->dc_rate = 6;
	dec_reset(d);
	return d;
}

/* The FIR over the history, every whole group of 4 outputs, into the ring; then the history's consumed head goes. */
static void IRAM_ATTR run_fir(struct dec *d)
{
	if (d->hlen >= d->s + DEC_TAPS) {
		uint32_t n4 = ((d->hlen - d->s - DEC_TAPS) / 5U + 1U) / 4U;
		while (n4 != 0U) {
			const uint32_t at = d->wpos % d->ring_n, room = (d->ring_n - at) / 4U, g = n4 < room ? n4 : room;
			const uint16_t *o = d->ring + at;
			d->a4.h = d->h, d->a4.s = d->s, d->a4.n4 = g, d->a4.out = (uint8_t *)(d->ring + at);
			dec_s4(&d->a4);
			if (d->dc_rate != 0U) {
				int32_t sq = 0, si = 0;
				for (uint32_t i = 0; i < 4U * g; i += 4U) { /* every fourth sample is plenty */
					sq += (int8_t)(o[i] & 0xffU);
					si += (int8_t)(o[i] >> 8);
				}
				d->dc_q8[0] += (sq * 256 / (int32_t)g) >> d->dc_rate;
				d->dc_q8[1] += (si * 256 / (int32_t)g) >> d->dc_rate;
				set_k(d);
			}
			d->s += 20U * g;
			d->wpos += 4U * g;
			n4 -= g;
		}
	}
	const uint32_t sh = d->s & ~3U;
	if (sh != 0U) {
		memmove(d->h, d->h + sh, (d->hlen - sh) * 4U);
		d->hlen -= sh;
		d->s -= sh;
	}
}

/* nb raw words (a multiple of DEC_GROUP, at most DEC_PIECE, 16-byte aligned), in place. */
static void IRAM_ATTR run_groups(struct dec *d, uint32_t *w, uint32_t nb)
{
	dec_s1(w, w, nb / 16U, d->st1, k1);
	dec_s2(w, w, nb / 32U, d->st2);
	dec_s3(w, d->h + d->hlen, nb / 64U, d->st3, k3);
	d->hlen += nb / 8U;
	run_fir(d);
}

int IRAM_ATTR dec_feed(void *user, const uint32_t *words, size_t count)
{
	struct dec *d = user;
	const uint32_t c0 = bf_cycles();
	uint32_t *w = (uint32_t *)words, n = (uint32_t)count;
	d->raw += n;
	/* Groups start where the ring position is a multiple of DEC_GROUP (bank addresses follow the ring position). A
	 * call that does not continue the last one's phase (a new stream) drops the split group and starts over. */
	if (d->aligned && ((uintptr_t)(w + (DEC_GROUP - d->ncarry) % DEC_GROUP) & (DEC_GROUP * 4U - 1U)) != 0U) {
		d->aligned = false;
		d->resyncs++;
	}
	if (!d->aligned) {
		const uint32_t k = ((DEC_GROUP * 4U - ((uintptr_t)w & (DEC_GROUP * 4U - 1U))) & (DEC_GROUP * 4U - 1U)) / 4U;
		d->ncarry = 0;
		if (k >= n) return d->stop;
		w += k;
		n -= k;
		d->aligned = true;
	}
	if (d->ncarry != 0U) { /* a group split by the previous call's end */
		uint32_t t = DEC_GROUP - d->ncarry;
		if (t > n) t = n;
		memcpy(d->carry + d->ncarry, w, t * 4U);
		d->ncarry += t;
		w += t;
		n -= t;
		if (d->ncarry < DEC_GROUP) return d->stop;
		run_groups(d, d->carry, DEC_GROUP);
		d->ncarry = 0;
	}
	while (n >= DEC_GROUP) {
		uint32_t nb = n & ~(DEC_GROUP - 1U);
		if (nb > DEC_PIECE) nb = DEC_PIECE;
		run_groups(d, w, nb);
		w += nb;
		n -= nb;
	}
	if (n != 0U) {
		memcpy(d->carry, w, n * 4U);
		d->ncarry = n;
	}
	const uint32_t c = bf_cycles() - c0;
	if (c > d->max_cyc) d->max_cyc = c;
	d->calls++;
	return d->stop;
}

uint32_t dec_raw_word(int i, int q)
{
	const uint32_t b0 = (uint32_t)q & 0xffU, b1 = (((uint32_t)i & 0x3fU) << 2) | (((uint32_t)q >> 8) & 3U);
	const uint32_t b2 = 0x80U | (((uint32_t)i >> 6) & 0xfU);
	return b0 | (b1 << 8) | (b1 << 16) | (b2 << 24);
}

double dec_response(const struct dec *d, double f)
{
	const double c1 = cos(M_PI * f / 40e6), c2 = cos(M_PI * f / 20e6), c3 = fabs(cos(M_PI * f / 10e6));
	double re = 0, im = 0;
	for (unsigned n = 0; n < DEC_TAPS; n++) {
		re += d->taps[n] * cos(2.0 * M_PI * f / 5e6 * n);
		im -= d->taps[n] * sin(2.0 * M_PI * f / 5e6 * n);
	}
	return c1 * c1 * c2 * c2 * c3 * c3 * c3 * hypot(re, im) / 32768.0;
}

/* ---- C models, lane for lane ---- */

static inline int16_t lo(uint32_t v) { return (int16_t)(v & 0xffffU); }
static inline int16_t hi(uint32_t v) { return (int16_t)(v >> 16); }
static inline uint32_t mk(int32_t l, int32_t h) { return (uint32_t)(uint16_t)l | ((uint32_t)(uint16_t)h << 16); }
static inline int32_t sat(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }
static inline uint32_t adds(uint32_t a, uint32_t b) { return mk(sat(lo(a) + lo(b)), sat(hi(a) + hi(b))); }
static inline uint32_t subs(uint32_t a, uint32_t b) { return mk(sat(lo(a) - lo(b)), sat(hi(a) - hi(b))); }
static inline uint32_t vmul(uint32_t a, uint32_t c, unsigned sar)
{
	return mk((int16_t)(((int32_t)lo(a) * lo(c)) >> sar), (int16_t)(((int32_t)hi(a) * hi(c)) >> sar));
}

/* One halving stage over `groups` input groups of 8 samples (v: unpacked inputs), the state as dec.S keeps it. */
static void m_half(const uint32_t *v, uint32_t *out, uint32_t groups, uint32_t st[8], int kind)
{
	uint32_t E[4], O[4];
	memcpy(E, st, 16);
	memcpy(O, st + 4, 16);
	for (uint32_t g = 0; g < groups; g++) {
		const uint32_t *x = v + 8U * g;
		const uint32_t En[4] = {x[0], x[2], x[4], x[6]}, On[4] = {x[1], x[3], x[5], x[7]};
		for (int j = 0; j < 4; j++) {
			const uint32_t e1 = j < 3 ? E[j + 1] : En[0], o1 = j < 3 ? O[j + 1] : On[0];
			uint32_t y;
			if (kind == 3) {
				const uint32_t b = adds(e1, O[j]), a = adds(o1, E[j]);
				y = subs(adds(vmul(b, 0x00030003U, 3), vmul(a, 0x00010001U, 3)), 0x20002000U);
			} else {
				y = adds(adds(e1, E[j]), adds(O[j], O[j]));
				if (kind == 1) y = vmul(y, 0x00010004U, 2);
			}
			out[4U * g + (uint32_t)j] = y;
		}
		memcpy(E, En, 16);
		memcpy(O, On, 16);
	}
	memcpy(st, E, 16);
	memcpy(st + 4, O, 16);
}

static void m_s4(const struct dec *d, const uint32_t *h, uint32_t s, uint32_t n4, unsigned shift, const uint32_t *k,
		 uint8_t *out)
{
	for (uint32_t g = 0; g < n4; g++) {
		int32_t p[4][8];
		for (int kk = 0; kk < 4; kk++, s += 5U) {
			const int16_t *x = (const int16_t *)(h + (s & ~3U)), *c = d->coef[s & 3U];
			for (int l = 0; l < 8; l++) {
				int64_t acc = 0;
				for (unsigned v = 0; v < DEC_NV; v++) acc += (int32_t)x[8U * v + (unsigned)l] * c[8U * v + (unsigned)l];
				const int64_t r = acc >> shift;
				p[kk][l] = r > 32767 ? 32767 : r < -32768 ? -32768 : (int32_t)r;
			}
		}
		for (int kk = 0; kk < 4; kk++)
			for (int ln = 0; ln < 2; ln++) {
				int32_t y = sat(sat(p[kk][0 + ln] + p[kk][4 + ln]) + sat(p[kk][2 + ln] + p[kk][6 + ln]));
				y = (int16_t)y >> 3;
				y = sat(y - (ln ? hi(k[4]) : lo(k[4])));
				y = y < -128 ? -128 : y > 127 ? 127 : y;
				out[8U * g + 2U * (unsigned)kk + (unsigned)ln] = (uint8_t)y;
			}
	}
}

static uint32_t lcg_s = 1;
static uint32_t rnd32(void)
{
	lcg_s = lcg_s * 1664525U + 1013904223U;
	return lcg_s ^ (lcg_s >> 15);
}

static int cmp(int (*log)(const char *, ...), const char *what, const uint32_t *a, const uint32_t *b, unsigned n)
{
	unsigned bad = 0;
	for (unsigned i = 0; i < n; i++)
		if (a[i] != b[i] && bad++ < 3U) log("dec %s: word %u: pie %08lx model %08lx\n", what, i, (unsigned long)a[i], (unsigned long)b[i]);
	if (bad) log("dec %s: %u of %u differ\n", what, bad, n);
	return bad != 0;
}

int dec_selftest(int (*log)(const char *fmt, ...))
{
	enum { NR = 512 };
	uint32_t *const in = heap_caps_aligned_alloc(16, 4U * NR * 4U + 64U, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (in == NULL) return 16;
	uint32_t *const out = in + NR, *const mo = in + 2 * NR, *const v = in + 3 * NR, *const sp = in + 4 * NR;
	uint32_t sm[8];
	uint8_t ob[64] __attribute__((aligned(16))), mb[64];
	int fail = 0;
	lcg_s = 99;

	/* stage 1: raw words, every bit random (the mask must drop the copies and the constant) */
	for (int i = 0; i < NR; i++) in[i] = rnd32();
	for (int i = 0; i < 8; i++) sp[i] = sm[i] = rnd32() & 0x07ff07ffU;
	for (int i = 0; i < NR; i++) v[i] = (in[i] & LANE_MASK) ^ LANE_FLIP;
	m_half(v, mo, NR / 8, sm, 1);
	dec_s1(in, out, NR / 16, sp, k1);
	if (cmp(log, "s1", out, mo, NR / 2) | cmp(log, "s1 state", sp, sm, 8)) fail |= 1;

	/* stages 2 and 3: inputs over their whole range */
	for (int s = 2; s <= 3; s++) {
		const int32_t top = s == 2 ? 4092 : 16368;
		for (int i = 0; i < NR; i++) in[i] = mk((int32_t)(rnd32() % (uint32_t)(top + 1)), (int32_t)(rnd32() % (uint32_t)(top + 1)));
		for (int i = 0; i < 8; i++) sp[i] = sm[i] = in[NR - 1 - i];
		m_half(in, mo, NR / 8, sm, s);
		if (s == 2) dec_s2(in, out, NR / 16, sp);
		else dec_s3(in, out, NR / 16, sp, k3);
		if (cmp(log, s == 2 ? "s2" : "s3", out, mo, NR / 2) | cmp(log, "state", sp, sm, 8)) fail |= 1 << (s - 1);
	}

	/* stage 4: one phase per output in turn, DC and both saturations */
	struct dec *d = dec_new(NULL, 4, 3);
	if (d == NULL) {
		heap_caps_free(in);
		return 16;
	}
	/* mostly within range (+-250: outputs up to about +-125), the last windows into the saturations */
	for (int i = 0; i < 230; i++) d->h[i] = mk((int32_t)(rnd32() % 501U) - 250, (int32_t)(rnd32() % 501U) - 250);
	for (int i = 150; i < 230; i++) d->h[i] = mk((int32_t)(rnd32() % 16369U) - 8184, (int32_t)(rnd32() % 16369U) - 8184);
	d->dc_q8[0] = -7 * 256, d->dc_q8[1] = 13 * 256;
	set_k(d);
	d->a4.h = d->h, d->a4.s = 3, d->a4.n4 = 8, d->a4.out = ob;
	m_s4(d, d->h, 3, 8, d->a4.shift, d->a4.k, mb);
	dec_s4(&d->a4);
	if (cmp(log, "s4", (const uint32_t *)ob, (const uint32_t *)mb, 16)) fail |= 8;
	if (d->a4.s != 3U + 160U) {
		log("dec s4: s %lu after, want %u\n", (unsigned long)d->a4.s, 163U);
		fail |= 8;
	}
	heap_caps_free(d);
	if (fail) { /* the instructions' behaviour, for the diagnosis */
		static uint32_t io[48] __attribute__((aligned(16)));
		for (int i = 0; i < 8; i++) io[i] = mk(1000 * (2 * i + 1) + 3, -1000 * (2 * i + 2) - 5);
		dec_pie_probe(io);
		log("dec probe: a %08lx %08lx %08lx %08lx b %08lx %08lx %08lx %08lx\n", (unsigned long)io[0], (unsigned long)io[1],
		    (unsigned long)io[2], (unsigned long)io[3], (unsigned long)io[4], (unsigned long)io[5], (unsigned long)io[6],
		    (unsigned long)io[7]);
		for (int r = 0; r < 6; r++)
			log("  %s: %08lx %08lx %08lx %08lx\n",
			    (const char *[]){"src4", "src12", "srcmb0", "srcmb0 again", "srcmb1", "acc+srcmb0"}[r],
			    (unsigned long)io[16 + 4 * r], (unsigned long)io[17 + 4 * r], (unsigned long)io[18 + 4 * r],
			    (unsigned long)io[19 + 4 * r]);
	}
	heap_caps_free(in);
	return fail;
}

void dec_profile(uint32_t *buf, uint16_t *ring, uint32_t cyc[4])
{
	struct dec *d = dec_new(ring, 4096, 3);
	if (d == NULL) return;
	lcg_s = 5;
	for (uint32_t i = 0; i < DEC_PIECE; i++) buf[i] = rnd32();
	uint32_t t0 = bf_cycles();
	dec_s1(buf, buf, DEC_PIECE / 16U, d->st1, k1);
	uint32_t t1 = bf_cycles();
	dec_s2(buf, buf, DEC_PIECE / 32U, d->st2);
	uint32_t t2 = bf_cycles();
	dec_s3(buf, d->h, DEC_PIECE / 64U, d->st3, k3);
	d->hlen = DEC_PIECE / 8U;
	uint32_t t3 = bf_cycles();
	run_fir(d);
	uint32_t t4 = bf_cycles();
	cyc[0] = t1 - t0, cyc[1] = t2 - t1, cyc[2] = t3 - t2, cyc[3] = t4 - t3;
	heap_caps_free(d);
}
