/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * bigfft: the three passes (bigfft.h). Plain C, also built on the PC (host/); the kernels are in bigfft_kernel.c.
 *
 * Index maps, N = N1 * N2:  time n = N2 * n1 + n2,  frequency k = k1 + N1 * k2.
 *   pass 1, column n2:  A[k1][n2] = sum_n1 x[N2 n1 + n2] W_N1^(n1 k1)            -> row k1 (natural), column n2
 *   pass 2, row k1:     X[k1 + N1 k2] = sum_n2 W_N^(n2 k1) A[k1][n2] W_N2^(n2 k2) -> row k1, column br2(k2)
 * The kernel leaves its output bit-reversed: pass 1 scatters rows to their natural place (free: every row piece is
 * its own cache line), pass 2 keeps k2 bit-reversed (the reference spectrum is built the same way).
 * Correlation, Q = conj(X) R (= conj(X conj(R)), so a forward DFT of Q is N * conj(corr)):
 *   pass 2, row k1:     C[k1][n2] = sum_k2 Q[k1 + N1 k2] W_N2^(n2 k2)             -> row k1, column br2(n2)
 *   pass 3, column n2:  y[N2 n1 + n2] = sum_k1 W_N^(n2 k1) C[k1][n2] W_N1^(n1 k1)
 * Twiddles are geometric along the vector each one applies to (W_N^(step * t)), so the PIE rotate kernel takes
 * them as coarse[t / 16] * fine[t % 16], built per row/column from a two-level table.
 */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "bigfft.h"
#include "bigfft_port.h"

#define TW_LO 1024U

/* Work area layout for b-column blocks: blk, row, row2, r16, tmp, mul (BF_SUB_MAX words each but blk), mm. */
size_t bigfft_work_bytes(unsigned b)
{
	return (size_t)b * BF_SUB_MAX * 4U + 5U * BF_SUB_MAX * 4U + (size_t)BF_B_MAX * 32U;
}

size_t bigfft_table_bytes(void)
{
	return 2U * TW_LO * 4U + 2U * ((1U << BF_LOG2N_MAX) / TW_LO) * 4U + BF_SUB_MAX / 16U * 4U + 64U + 4U * 16U;
}

static void *bf_alloc(size_t bytes)
{
	return BF_ALLOC_INTERNAL((bytes + 15U) & ~(size_t)15U);
}

static unsigned bitrev(unsigned x, unsigned bits)
{
	unsigned r = 0;
	for (unsigned i = 0; i < bits; i++, x >>= 1) r = (r << 1) | (x & 1U);
	return r;
}

/* The tables (every transform, the largest size) and bigfft's own work area (BF_B columns, on first use). */
static struct {
	uint32_t *coarse;
	float *tw_lo, *tw_hi;
	int16_t *fine;
	unsigned tw_log2n;
	void *own_blk, *own_rest;
} g;

/* blk (b * BF_SUB_MAX words), then at rest the row buffers, mul and mm. */
static void work_layout(struct bigfft *f, void *blk, void *rest, unsigned b)
{
	f->b = b;
	f->blk = blk;
	f->row = rest;
	f->row2 = f->row + BF_SUB_MAX;
	f->r16 = f->row2 + BF_SUB_MAX;
	f->tmp = f->r16 + BF_SUB_MAX;
	f->mul = f->tmp + BF_SUB_MAX;
	f->mm = (int16_t *)(f->mul + BF_SUB_MAX);
}

int bigfft_set_work(struct bigfft *f, void *mem, size_t bytes)
{
	if (mem == NULL) {
		f->blk = NULL;
		return 0;
	}
	if (((uintptr_t)mem & 15U) != 0U || bytes < bigfft_work_bytes(BF_B)) return -1;
	const unsigned b = bytes >= bigfft_work_bytes(BF_B_MAX) ? BF_B_MAX : BF_B;
	work_layout(f, mem, (uint8_t *)mem + (size_t)b * BF_SUB_MAX * 4U, b);
	return 0;
}

int bigfft_own_work(struct bigfft *f)
{
	if (g.own_blk == NULL) g.own_blk = bf_alloc((size_t)BF_B * BF_SUB_MAX * 4U);
	if (g.own_rest == NULL) g.own_rest = bf_alloc(bigfft_work_bytes(BF_B) - (size_t)BF_B * BF_SUB_MAX * 4U);
	if (g.own_blk == NULL || g.own_rest == NULL) return -1;
	work_layout(f, g.own_blk, g.own_rest, BF_B);
	return 0;
}

/* A pass without work memory takes bigfft's own (false: no internal RAM for it, the pass does nothing). */
static bool need_work(struct bigfft *f)
{
	return f->blk != NULL || bigfft_own_work(f) == 0;
}

int bigfft_init(struct bigfft *f, unsigned log2n, uint32_t *data)
{
	if (log2n < BF_LOG2N_MIN || log2n > BF_LOG2N_MAX) return -1;
	if (g.tw_lo == NULL) {
		g.tw_lo = bf_alloc(2U * TW_LO * 4U);
		g.tw_hi = bf_alloc(2U * ((1U << BF_LOG2N_MAX) / TW_LO) * 4U);
		g.coarse = bf_alloc(BF_SUB_MAX / 16U * 4U);
		g.fine = bf_alloc(64U);
		if (!g.tw_lo || !g.tw_hi || !g.coarse || !g.fine) {
			void *all[] = {g.tw_lo, g.tw_hi, g.coarse, g.fine};
			for (unsigned i = 0; i < sizeof all / sizeof all[0]; i++) BF_FREE_INTERNAL(all[i]);
			g.tw_lo = g.tw_hi = NULL, g.coarse = NULL, g.fine = NULL;
			return -2;
		}
		bf_kernel_init();
	}
	/* keep the work area across re-inits */
	uint32_t *const blk = f->blk, *const row = f->row, *const row2 = f->row2, *const r16 = f->r16,
		       *const tmp = f->tmp, *const mul = f->mul;
	int16_t *const mm = f->mm;
	const unsigned b = f->b;
	memset(f, 0, sizeof(*f));
	f->blk = blk, f->row = row, f->row2 = row2, f->r16 = r16, f->tmp = tmp, f->mul = mul, f->mm = mm, f->b = b;
	f->log2n = log2n;
	f->log2n1 = log2n / 2U;
	f->log2n2 = log2n - f->log2n1;
	f->n1 = 1U << f->log2n1;
	f->n2 = 1U << f->log2n2;
	f->n = 1UL << log2n;
	f->data = data;
	f->sep = 8;
	f->tw_lo = g.tw_lo;
	f->tw_hi = g.tw_hi;
	f->coarse = g.coarse;
	f->fine = g.fine;
	for (unsigned i = 0; i < f->n1; i++) f->br1[i] = (uint16_t)bitrev(i, f->log2n1);
	for (unsigned i = 0; i < f->n2; i++) f->br2[i] = (uint16_t)bitrev(i, f->log2n2);
	if (g.tw_log2n != log2n) {
		/* W_N^m = lo[m % 1024] * hi[m / 1024], in double then rounded once. */
		const double w = -2.0 * M_PI / (double)f->n;
		for (unsigned i = 0; i < TW_LO; i++) {
			g.tw_lo[2 * i] = (float)cos(w * i);
			g.tw_lo[2 * i + 1] = (float)sin(w * i);
		}
		for (unsigned i = 0; i < (1U << BF_LOG2N_MAX) / TW_LO; i++) {
			g.tw_hi[2 * i] = (float)cos(w * (double)i * TW_LO);
			g.tw_hi[2 * i + 1] = (float)sin(w * (double)i * TW_LO);
		}
		g.tw_log2n = log2n;
	}
	return 0;
}

void bigfft_twiddle(const struct bigfft *f, uint32_t m, float *re, float *im)
{
	m &= f->n - 1U;
	const float *a = f->tw_lo + 2U * (m % TW_LO), *b = f->tw_hi + 2U * (m / TW_LO);
	*re = a[0] * b[0] - a[1] * b[1];
	*im = a[0] * b[1] + a[1] * b[0];
}

static inline int16_t q15(float v)
{
	float s = v * 32767.0f;
	return (int16_t)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}

/* The kernel floors at every stage: a bias that is the same in every row (column) would add up coherently in the
 * next pass's output 0. Negating pseudo-random columns (rows) before the FFT and back after spreads it as noise.
 * The pattern is a product flip(t) = fa(t % 16) ^ fb(t / 16), so the undo rides on the next pass's twiddles. */
static inline int flip_lo(unsigned i) { return (0x6b29U >> (i & 15U)) & 1U; }
static inline int flip_hi(unsigned b) { return __builtin_parity(b * 0x9e3779b1U); }
static inline int flip(unsigned i) { return flip_lo(i) ^ flip_hi(i >> 4); }

/* Twiddles W_N^(step * t) * (-1)^flip(t) if flipped, t < len (a multiple of 16), as the rotate kernel's
 * coarse/fine tables. */
static void geo(struct bigfft *f, uint32_t step, unsigned len, int flipped)
{
	float re, im;
	for (unsigned i = 0; i < 16; i++) {
		bigfft_twiddle(f, step * i, &re, &im);
		const float sg = flipped && flip_lo(i) ? -1.0f : 1.0f;
		f->fine[2 * i] = q15(sg * re);
		f->fine[2 * i + 1] = q15(sg * im);
	}
	for (unsigned b = 0; b < len / 16U; b++) {
		bigfft_twiddle(f, step * 16U * b, &re, &im);
		const float sg = flipped && flip_hi(b) ? -1.0f : 1.0f;
		f->coarse[b] = bf_word(q15(sg * re), q15(sg * im));
	}
}

/* Unit twiddles (a pure scaling). */
static void geo_unit(struct bigfft *f, unsigned len)
{
	for (unsigned i = 0; i < 16; i++) {
		f->fine[2 * i] = 32767;
		f->fine[2 * i + 1] = 0;
	}
	for (unsigned b = 0; b < len / 16U; b++) f->coarse[b] = bf_word(32767, 0);
}

/* |re| | |im| (ones' complement: same top bit as the largest magnitude, give or take -2^k). */
static inline uint32_t absor(uint32_t w)
{
	int32_t re = (int16_t)w, im = (int16_t)(w >> 16);
	return (uint32_t)((re ^ (re >> 31)) | (im ^ (im >> 31)));
}

static inline unsigned top_bit(uint32_t m)
{
	return 31U - (unsigned)__builtin_clz(m);
}

/* Left shift that brings the largest magnitude (OR of all) to 2^13..2^14 (negative: right). */
static inline int norm_shift(uint32_t m)
{
	return m == 0U ? 0 : 13 - (int)top_bit(m);
}

static inline int rshift_round(int32_t v, unsigned d)
{
	return d == 0U ? v : (v + (1 << (d - 1U))) >> d;
}

static inline int clamp16(int32_t v)
{
	return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

/* The largest |lane| of a kernel's mm (8 maxima, 8 minima), in ones' complement as absor(). */
static inline uint32_t lanes_max(const int16_t *mm)
{
	uint32_t m = 0;
	for (unsigned i = 0; i < 16; i++) {
		const int32_t v = mm[i];
		const uint32_t a = (uint32_t)(v ^ (v >> 31));
		m = a > m ? a : m;
	}
	return m;
}

/* The load multiplier for a right shift by d: x * 2^(14 - d) >> 14 (floor), 0 from d = 15. */
static inline uint32_t mul_for_shift(unsigned d)
{
	return d >= 15U ? 0U : (1U << (14U - d)) * 0x00010001U;
}


#define T0() uint32_t _t = bf_cycles()
#define TICK(p, s)                                \
	do {                                      \
		uint32_t _n = bf_cycles();        \
		f->t[p][s] += _n - _t;            \
		_t = _n;                          \
	} while (0)

void bigfft_pass1(struct bigfft *f)
{
	if (!need_work(f)) return;
	const unsigned n1 = f->n1, n2 = f->n2, b = f->b;
	uint32_t *const blk = f->blk;

	T0();
	geo_unit(f, n1);
	for (unsigned r = 0; r < n1; r++) f->mul[r] = mul_for_shift(0);
	for (unsigned cb = 0; cb < n2 / b; cb++) {
		const uint32_t *src = f->data + cb * b;

		if (f->raw10) {
			for (unsigned r = 0; r < n1; r++, src += n2) {
				int32_t di = 0, dq = 0;
				if (f->row_dc) { /* mean * 16, rounded */
					di = (f->row_dc[2 * r] * 16 + (int32_t)(n2 / 2U)) >> f->log2n2;
					dq = (f->row_dc[2 * r + 1] * 16 + (int32_t)(n2 / 2U)) >> f->log2n2;
				}
				for (unsigned j = 0; j < b; j++) {
					const uint32_t v = src[j];
					const int32_t i = (int32_t)(v << 12) >> 22, q = (int32_t)(v << 22) >> 22;
					blk[j * n1 + r] = bf_word(i * 16 - di, q * 16 - dq);
				}
			}
		} else {
			bf_gather(blk, src, n1, b, f->mul, n2 * 4U);
		}
		bf_colmax(blk, n1, b, f->mm);
		TICK(0, BF_T_LOAD);
		for (unsigned j = 0; j < b; j++) {
			const int s = norm_shift(lanes_max(f->mm + 16U * j));
			const uint32_t unit = bf_word(flip(cb * b + j) ? -32767 : 32767, 0);
			for (unsigned q = 0; q < n1 / 16U; q++) f->coarse[q] = unit;
			bf_rotate(blk + j * n1, n1, f->coarse, f->fine, (unsigned)(15 - s));
			f->col_exp[cb * b + j] = (int8_t)((int)f->log2n1 - s);
		}
		TICK(0, BF_T_ROT);
		for (unsigned j = 0; j < b; j++) bf_fft_sc16(blk + j * n1, n1);
		TICK(0, BF_T_FFT);
		bf_scatter(f->data + cb * b, blk, n1, b, f->br1, n2 * 4U);
		TICK(0, BF_T_STORE);
	}
	f->raw10 = 0; /* the data are I/Q words from here on */
	f->row_dc = NULL;
}

void bigfft_pass2(struct bigfft *f, enum bf_mode mode, int8_t *ref, int8_t *ref_exp)
{
	if (!need_work(f)) return;
	const unsigned n2 = f->n2;
	uint32_t *const row = f->row, *const row2 = f->row2;
	int e_max = -128;

	for (unsigned c = 0; c < n2; c++) e_max = f->col_exp[c] > e_max ? f->col_exp[c] : e_max;
	for (unsigned c = 0; c < n2; c++) f->mul[c] = mul_for_shift((unsigned)(e_max - f->col_exp[c]));

	T0();
	for (unsigned k1 = 0; k1 < f->n1; k1++) {
		uint32_t *src = f->data + (size_t)k1 * n2;

		bf_scale_max(row, src, f->mul, n2, f->mm); /* the columns to the common exponent */
		TICK(1, BF_T_LOAD);
		const int s = norm_shift(lanes_max(f->mm));
		geo(f, k1, n2, 1); /* undoes pass 1's column flips */
		bf_rotate(row, n2, f->coarse, f->fine, (unsigned)(15 - s));
		TICK(1, BF_T_ROT);
		bf_fft_sc16(row, n2);
		TICK(1, BF_T_FFT);
		const int ex = e_max - s + (int)f->log2n2;

		if (mode == BF_FWD) {
			memcpy(src, row, n2 * 4U);
			f->row_exp[k1] = (int8_t)ex;
			TICK(1, BF_T_STORE);
			continue;
		}
		if (mode == BF_REF) {
			int8_t *r8 = ref + (size_t)k1 * n2 * 2U;
			uint32_t mm = 0;
			for (unsigned q = 0; q < n2; q++) mm |= absor(row[q]);
			const unsigned t = mm == 0U ? 0U : (top_bit(mm) + 1U > 7U ? top_bit(mm) + 1U - 7U : 0U);
			for (unsigned q = 0; q < n2; q++) {
				int re = rshift_round(bf_re(row[q]), t), im = rshift_round(bf_im(row[q]), t);
				r8[2 * q] = (int8_t)(re > 127 ? 127 : re < -127 ? -127 : re);
				r8[2 * q + 1] = (int8_t)(im > 127 ? 127 : im < -127 ? -127 : im);
			}
			ref_exp[k1] = (int8_t)(ex + (int)t);
			TICK(1, BF_T_STORE);
			continue;
		}
		/* BF_CORR: Q = R conj(X) (R * 256, negated on flipped rows), to 2^13..2^14, back to natural k2 order,
		 * then the first inverse step. The scale comes from a trial product at a shift that cannot wrap:
		 * |Re, Im| <= 2 * 2^(top(X) + 1) * 2^15. */
		bf_ref16(f->r16, ref + (size_t)k1 * n2 * 2U, n2, flip(k1));
		bf_colmax(row, n2, 1, f->mm);
		const uint32_t mx = lanes_max(f->mm);
		int sb = 0;
		if (mx != 0U) {
			int sa = (int)top_bit(mx) + 2;
			uint32_t ma;
			for (;;) {
				bf_cmulc_max(f->r16, row, n2, (unsigned)sa, f->mm);
				ma = lanes_max(f->mm);
				if (ma >= 256U || sa < 7) break;
				sa -= 6; /* below 256 << 6: still no wrap */
			}
			/* |Q| <= (ma + 1) 2^sa: its top bit to 13 */
			sb = (int)top_bit((uint32_t)((((uint64_t)ma + 1U) << sa) - 1U)) - 13;
			sb = sb < 0 ? 0 : sb;
		}
		bf_cmulc(f->tmp, f->r16, row, n2, (unsigned)sb);
		for (unsigned q = 0; q < n2; q++) row2[f->br2[q]] = f->tmp[q];
		TICK(1, BF_T_POST);
		bf_fft_sc16(row2, n2);
		TICK(1, BF_T_FFT);
		memcpy(src, row2, n2 * 4U);
		f->row_exp[k1] = (int8_t)(ex + ref_exp[k1] + (sb - 8) + (int)f->log2n2);
		TICK(1, BF_T_STORE);
	}
}

/* Circular distance. */
static uint32_t cdist(uint32_t a, uint32_t b, uint32_t n)
{
	uint32_t d = a > b ? a - b : b - a;
	return d < n - d ? d : n - d;
}

static void peak_sort(struct bf_result *r)
{
	for (unsigned i = 1; i < r->npeaks; i++)
		for (unsigned j = i; j > 0 && r->peak[j].mag2 > r->peak[j - 1].mag2; j--) {
			struct bf_peak t = r->peak[j];
			r->peak[j] = r->peak[j - 1];
			r->peak[j - 1] = t;
		}
}

static void peak_add(struct bf_result *r, uint32_t idx, double mag2, uint32_t n, unsigned sep)
{
	for (unsigned i = 0; i < r->npeaks; i++) {
		if (cdist(r->peak[i].index, idx, n) <= sep) {
			if (mag2 > r->peak[i].mag2) {
				r->peak[i].index = idx;
				r->peak[i].mag2 = mag2;
				peak_sort(r);
			}
			return;
		}
	}
	if (r->npeaks < BF_PEAKS) {
		r->peak[r->npeaks].index = idx;
		r->peak[r->npeaks].mag2 = mag2;
		r->npeaks++;
	} else if (mag2 > r->peak[BF_PEAKS - 1].mag2) {
		r->peak[BF_PEAKS - 1].index = idx;
		r->peak[BF_PEAKS - 1].mag2 = mag2;
	} else {
		return;
	}
	peak_sort(r);
}

void bigfft_pass3(struct bigfft *f, struct bf_result *res)
{
	if (!need_work(f)) return;
	const unsigned n1 = f->n1, n2 = f->n2, b = f->b;
	uint32_t *const blk = f->blk;
	int e_max = -128;

	for (unsigned r = 0; r < n1; r++) e_max = f->row_exp[r] > e_max ? f->row_exp[r] : e_max;
	for (unsigned r = 0; r < n1; r++) f->mul[r] = mul_for_shift((unsigned)(e_max - f->row_exp[r]));
	res->npeaks = 0;
	res->sum_mag2 = 0.0;

	T0();
	for (unsigned cb = 0; cb < n2 / b; cb++) {
		bf_gather(blk, f->data + cb * b, n1, b, f->mul, n2 * 4U); /* the rows to the common exponent */
		bf_colmax(blk, n1, b, f->mm);
		TICK(2, BF_T_LOAD);
		int sj[BF_B_MAX];
		for (unsigned j = 0; j < b; j++) {
			sj[j] = norm_shift(lanes_max(f->mm + 16U * j));
			geo(f, f->br2[cb * b + j], n1, 1); /* undoes pass 2's row flips */
			bf_rotate(blk + j * n1, n1, f->coarse, f->fine, (unsigned)(15 - sj[j]));
		}
		TICK(2, BF_T_ROT);
		for (unsigned j = 0; j < b; j++) bf_fft_sc16(blk + j * n1, n1);
		TICK(2, BF_T_FFT);
		for (unsigned j = 0; j < b; j++) {
			const uint32_t *col = blk + j * n1;
			const unsigned c = cb * b + j, c_n2 = f->br2[c];
			const double scale = ldexp(1.0, 2 * (e_max - sj[j] + (int)f->log2n1));
			int16_t *mx = f->mm; /* 8 lanes of |y|^2 >> 15 (< 2^14: |y|^2 < 2^29 after the kernel's 1/n1) */
			const uint64_t sum = bf_colpow(col, n1, 15U, mx);
			res->sum_mag2 += (double)sum * scale;

			uint32_t thr = 0;
			if (res->npeaks == BF_PEAKS) {
				const double t = res->peak[BF_PEAKS - 1].mag2 / scale;
				thr = t >= 4294967295.0 ? 0xffffffffU : (uint32_t)t;
				int top = 0;
				for (unsigned i = 0; i < 8; i++) top = mx[i] > top ? mx[i] : top;
				if (((uint64_t)(unsigned)top + 1U) << 15 <= (uint64_t)thr) goto probes; /* nothing above */
			}
			for (unsigned p = 0; p < n1; p++) {
				const int32_t re = bf_re(col[p]), im = bf_im(col[p]);
				const uint32_t mag = (uint32_t)(re * re) + (uint32_t)(im * im);
				if (mag > thr) {
					peak_add(res, n2 * f->br1[p] + c_n2, mag * scale, f->n, f->sep);
					if (res->npeaks == BF_PEAKS) {
						const double t = res->peak[BF_PEAKS - 1].mag2 / scale;
						thr = t >= 4294967295.0 ? 0xffffffffU : (uint32_t)t;
					}
				}
			}
probes:
			for (unsigned i = 0; i < res->nprobe; i++) {
				const uint32_t n = res->probe_idx[i];
				if ((n & (n2 - 1U)) != c_n2) continue;
				const uint32_t w = col[f->br1[n >> f->log2n2]];
				const double sc = ldexp(1.0, e_max - sj[j] + (int)f->log2n1);
				res->probe_re[i] = bf_re(w) * sc;
				res->probe_im[i] = bf_im(w) * sc;
			}
		}
		TICK(2, BF_T_POST);
	}
}

void bigfft_forward(struct bigfft *f)
{
	bigfft_pass1(f);
	bigfft_pass2(f, BF_FWD, NULL, NULL);
}

void bigfft_spectrum_at(const struct bigfft *f, uint32_t k, double *re, double *im)
{
	k &= f->n - 1U;
	const unsigned k1 = k & (f->n1 - 1U), k2 = k >> f->log2n1;
	const uint32_t w = f->data[(size_t)k1 * f->n2 + f->br2[k2]];
	const double sc = ldexp(1.0, f->row_exp[k1]);
	*re = bf_re(w) * sc;
	*im = bf_im(w) * sc;
}

double bigfft_spectrum_energy(const struct bigfft *f)
{
	double e = 0.0;
	for (unsigned k1 = 0; k1 < f->n1; k1++) {
		const uint32_t *r = f->data + (size_t)k1 * f->n2;
		uint64_t s = 0;
		for (unsigned q = 0; q < f->n2; q++) {
			const int32_t a = bf_re(r[q]), b = bf_im(r[q]);
			s += (uint64_t)(a * a) + (uint64_t)(b * b);
		}
		e += (double)s * ldexp(1.0, 2 * f->row_exp[k1]);
	}
	return e;
}

void bigfft_corr_ref(struct bigfft *f, int8_t *ref, int8_t *ref_exp)
{
	bigfft_pass1(f);
	bigfft_pass2(f, BF_REF, ref, ref_exp);
}

void bigfft_corr(struct bigfft *f, const int8_t *ref, const int8_t *ref_exp, struct bf_result *res)
{
	bigfft_pass1(f);
	bigfft_pass2(f, BF_CORR, (int8_t *)ref, (int8_t *)ref_exp);
	bigfft_pass3(f, res);
}
