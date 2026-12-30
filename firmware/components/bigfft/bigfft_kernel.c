/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * bigfft kernels: on the S3 esp-dsp's PIE radix-2 int16 FFT (third_party/esp-dsp), the PIE rotate kernel of
 * components/lte_phy/pie_rotate.S and the pass kernels of bigfft_pie.S; on the PC plain C models of all of them
 * (the FFT and rotate: same scaling, not bit-exact rounding; the pass kernels: bit-exact).
 */
#include <math.h>
#include <string.h>

#include "bigfft.h"
#include "bigfft_port.h"

/* Twiddles of the largest sub-FFT, esp-dsp layout: cos/sin(2 pi i / 1024), i < 512, in 9-bit reversed order.
 * The first n/2 entries serve every smaller n (the reversal of a short index is the long one's prefix). */
static int16_t *w1024;

static unsigned rev(unsigned x, unsigned bits)
{
	unsigned r = 0;
	for (unsigned i = 0; i < bits; i++, x >>= 1) r = (r << 1) | (x & 1U);
	return r;
}

static void gen_table(int16_t *w, unsigned n)
{
	unsigned bits = 0;
	while ((1U << bits) < n / 2U) bits++;
	for (unsigned i = 0; i < n / 2U; i++) {
		const unsigned j = rev(i, bits);
		w[2 * i] = (int16_t)lrint(32767.0 * cos(2.0 * M_PI * j / n));
		w[2 * i + 1] = (int16_t)lrint(32767.0 * sin(2.0 * M_PI * j / n));
	}
}

size_t bigfft_flat_table_bytes(unsigned n)
{
	return (size_t)n * 2U;
}

void bigfft_flat_table(int16_t *w, unsigned n)
{
	gen_table(w, n);
}


/* ---- C models of the pass kernels (the PC build runs them; on the S3 bigfft_kernel_selftest() checks the PIE
 * ones against them). vmul/cmul: bits sar+15..sar of the product, floor, wrapping, as the PIE does. ---- */
static inline int16_t wrap16(int32_t v) { return (int16_t)(uint16_t)(uint32_t)v; }

static void lanes_minmax(int16_t mm[16], int16_t v, unsigned lane)
{
	if (v > mm[lane]) mm[lane] = v;
	if (v < mm[8 + lane]) mm[8 + lane] = v;
}

static void scale_max_model(uint32_t *dst, const uint32_t *src, const uint32_t *mul, unsigned n, unsigned sar,
			    int16_t mm[16])
{
	memset(mm, 0, 32);
	for (unsigned i = 0; i < n; i++) {
		const int32_t m = (int16_t)mul[i];
		const int16_t re = wrap16(((int32_t)(int16_t)src[i] * m) >> sar);
		const int16_t im = wrap16(((int32_t)(int16_t)(src[i] >> 16) * m) >> sar);
		dst[i] = (uint32_t)(uint16_t)re | ((uint32_t)(uint16_t)im << 16);
		lanes_minmax(mm, re, (2U * i) % 8U);
		lanes_minmax(mm, im, (2U * i + 1U) % 8U);
	}
}

static void gather_model(uint32_t *blk, const uint32_t *src, unsigned n1, unsigned b, const uint32_t *rowmul,
			 unsigned row_bytes)
{
	for (unsigned r = 0; r < n1; r++) {
		const uint32_t *s = (const uint32_t *)((const uint8_t *)src + (size_t)r * row_bytes);
		const int32_t m = (int16_t)rowmul[r];
		for (unsigned j = 0; j < b; j++) {
			const int16_t re = wrap16(((int32_t)(int16_t)s[j] * m) >> 14);
			const int16_t im = wrap16(((int32_t)(int16_t)(s[j] >> 16) * m) >> 14);
			blk[j * n1 + r] = (uint32_t)(uint16_t)re | ((uint32_t)(uint16_t)im << 16);
		}
	}
}

static void scatter_model(uint32_t *dst, const uint32_t *blk, unsigned n1, unsigned b, const uint16_t *br1,
			  unsigned row_bytes)
{
	for (unsigned p = 0; p < n1; p++) {
		uint32_t *d = (uint32_t *)((uint8_t *)dst + (size_t)br1[p] * row_bytes);
		for (unsigned j = 0; j < b; j++) d[j] = blk[j * n1 + p];
	}
}

static void colmax_model(const uint32_t *x, unsigned n, unsigned cols, int16_t *mm)
{
	for (unsigned c = 0; c < cols; c++, mm += 16) {
		memset(mm, 0, 32);
		for (unsigned i = 0; i < n; i++, x++) {
			lanes_minmax(mm, (int16_t)*x, (2U * i) % 8U);
			lanes_minmax(mm, (int16_t)(*x >> 16), (2U * i + 1U) % 8U);
		}
	}
}

static void ref16_model(uint32_t *dst, const int8_t *r8, unsigned n, int neg)
{
	for (unsigned i = 0; i < n; i++) {
		int32_t re = r8[2 * i] * 256, im = r8[2 * i + 1] * 256;
		if (neg) re = -re > 32767 ? 32767 : -re, im = -im > 32767 ? 32767 : -im; /* saturating, as the PIE */
		dst[i] = (uint32_t)(uint16_t)re | ((uint32_t)(uint16_t)im << 16);
	}
}

/* r * conj(x) >> sar */
static inline uint32_t cmulc1(uint32_t r, uint32_t x, unsigned sar)
{
	const int32_t rr = (int16_t)r, ri = (int16_t)(r >> 16), xr = (int16_t)x, xi = (int16_t)(x >> 16);
	const int16_t zr = wrap16((int32_t)((uint32_t)(rr * xr) + (uint32_t)(ri * xi)) >> sar);
	const int16_t zi = wrap16((int32_t)((uint32_t)(ri * xr) - (uint32_t)(rr * xi)) >> sar);
	return (uint32_t)(uint16_t)zr | ((uint32_t)(uint16_t)zi << 16);
}

static void cmulc_model(uint32_t *z, const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar)
{
	for (unsigned i = 0; i < n; i++) z[i] = cmulc1(r[i], x[i], sar);
}

static void cmulc_max_model(const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar, int16_t mm[16])
{
	memset(mm, 0, 32);
	for (unsigned i = 0; i < n; i++) {
		const uint32_t z = cmulc1(r[i], x[i], sar);
		lanes_minmax(mm, (int16_t)z, (2U * i) % 8U);
		lanes_minmax(mm, (int16_t)(z >> 16), (2U * i + 1U) % 8U);
	}
}

static uint64_t colpow_model(const uint32_t *x, unsigned n, unsigned sar, int16_t mx[8])
{
	uint64_t s = 0;
	memset(mx, 0, 16);
	for (unsigned i = 0; i < n; i++) {
		const int32_t re = (int16_t)x[i], im = (int16_t)(x[i] >> 16);
		const uint32_t p = (uint32_t)(re * re) + (uint32_t)(im * im);
		s += p;
		const int16_t v = wrap16((int32_t)p >> sar);
		if (v > mx[(2U * i) % 8U]) mx[(2U * i) % 8U] = v;
	}
	return s;
}

#ifdef ESP_PLATFORM
#include "esp_cpu.h"

extern int dsps_fft2r_sc16_aes3_(int16_t *data, int N, int16_t *w);
/* The two symbols esp-dsp's kernel references (components/lte_phy defines them too: never linked together). */
const uint8_t dsps_fft2r_sc16_initialized = 1;
__attribute__((visibility("hidden"))) int dsp_is_power_of_two(int x)
{
	return x > 0 && (x & (x - 1)) == 0;
}

struct pie_rotate_job {
	int16_t *x;
	uint32_t nblk;
	uint32_t tail;
	const uint32_t *coarse;
	const int16_t *fine;
	uint32_t sar;
};
extern void pie_rotate_core(const struct pie_rotate_job *job);

uint32_t bf_cycles(void)
{
	return (uint32_t)esp_cpu_get_cycle_count();
}

void bf_kernel_init(void)
{
	if (w1024 == NULL) {
		w1024 = heap_caps_aligned_alloc(16, 1024 * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
		gen_table(w1024, 1024);
	}
}

void bf_fft_sc16(uint32_t *x, unsigned n)
{
	(void)dsps_fft2r_sc16_aes3_((int16_t *)x, (int)n, w1024);
}

void bf_rotate(uint32_t *x, unsigned n, const uint32_t *coarse, const int16_t *fine, unsigned sar)
{
	const struct pie_rotate_job job = {(int16_t *)x, n / 16U, (n % 16U) / 4U, coarse, fine, sar};
	pie_rotate_core(&job);
}

void bigfft_flat_fft(uint32_t *x, unsigned n, const int16_t *w)
{
	(void)dsps_fft2r_sc16_aes3_((int16_t *)x, (int)n, (int16_t *)w);
}

extern void bf_pie_scale_max(uint32_t *dst, const uint32_t *src, const uint32_t *mul, unsigned n4, unsigned sar,
			     int16_t *mm);
extern void bf_pie_gather(uint32_t *blk, const uint32_t *src, unsigned n1, unsigned b, const uint32_t *rowmul,
			  unsigned row_bytes);
extern void bf_pie_scatter(uint32_t *dst, const uint32_t *blk, unsigned n1, unsigned b, const uint16_t *br1,
			   unsigned row_bytes);
extern void bf_pie_colmax(const uint32_t *x, unsigned n4, unsigned cols, int16_t *mm);
extern void bf_pie_ref16(uint32_t *dst, const int8_t *r8, unsigned n16, unsigned neg);
extern void bf_pie_cmulc_max(const uint32_t *r, const uint32_t *x, unsigned n4, unsigned sar, int16_t *mm);
extern void bf_pie_cmulc(uint32_t *z, const uint32_t *r, const uint32_t *x, unsigned n4, unsigned sar);
extern void bf_pie_colpow(const uint32_t *x, unsigned n4, unsigned sar, int16_t *mx, uint32_t *sum);

void bf_scale_max(uint32_t *dst, const uint32_t *src, const uint32_t *mul, unsigned n, int16_t mm[16])
{
	bf_pie_scale_max(dst, src, mul, n / 4U, 14U, mm);
}
void bf_gather(uint32_t *blk, const uint32_t *src, unsigned n1, unsigned b, const uint32_t *rowmul,
	       unsigned row_bytes)
{
	bf_pie_gather(blk, src, n1, b, rowmul, row_bytes);
}
void bf_scatter(uint32_t *dst, const uint32_t *blk, unsigned n1, unsigned b, const uint16_t *br1, unsigned row_bytes)
{
	bf_pie_scatter(dst, blk, n1, b, br1, row_bytes);
}
void bf_colmax(const uint32_t *x, unsigned n, unsigned cols, int16_t *mm)
{
	bf_pie_colmax(x, n / 4U, cols, mm);
}
void bf_ref16(uint32_t *dst, const int8_t *r8, unsigned n, int neg)
{
	bf_pie_ref16(dst, r8, n / 8U, neg ? 1U : 0U);
}
void bf_cmulc_max(const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar, int16_t mm[16])
{
	bf_pie_cmulc_max(r, x, n / 4U, sar, mm);
}
void bf_cmulc(uint32_t *z, const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar)
{
	bf_pie_cmulc(z, r, x, n / 4U, sar);
}
uint64_t bf_colpow(const uint32_t *x, unsigned n, unsigned sar, int16_t mx[8])
{
	uint32_t s[2];
	bf_pie_colpow(x, n / 4U, sar, mx, s);
	return (uint64_t)s[0] | ((uint64_t)(s[1] & 0xffU) << 32);
}

static uint32_t st_lcg = 1;
static uint32_t st_rand(void)
{
	st_lcg = st_lcg * 1664525U + 1013904223U;
	return st_lcg;
}

/* Random words with lanes up to +-2^(bits-1). */
static void st_fill(uint32_t *w, unsigned n, unsigned bits)
{
	for (unsigned i = 0; i < n; i++) {
		const uint32_t r = st_rand(), m = (1U << bits) - 1U, h = 1U << (bits - 1U);
		w[i] = (uint32_t)(uint16_t)((int32_t)(r & m) - (int32_t)h) |
		       ((uint32_t)(uint16_t)((int32_t)((r >> 16) & m) - (int32_t)h) << 16);
	}
}

int bigfft_kernel_selftest(void)
{
	enum { N = 256, R = 16, B = 16, COLS = 32, W = R * COLS };
	uint8_t *mem = BF_ALLOC_INTERNAL(6 * W * 4 + 64);
	if (mem == NULL) return -1;
	uint32_t *a = (uint32_t *)mem, *b = a + W, *c = b + W, *d = c + W, *e = d + W, *f = e + W;
	int16_t *m1 = (int16_t *)(f + W), *m2 = m1 + 16;
	int fail = 0;
	uint16_t br[R];

	/* scale_max: per-sample multipliers 2^(14-d), d 0..16 */
	st_fill(a, N, 16);
	for (unsigned i = 0; i < N; i++) {
		const unsigned sh = st_rand() % 17U;
		b[i] = sh >= 15U ? 0U : (1U << (14U - sh)) * 0x00010001U;
	}
	bf_scale_max(c, a, b, N, m1);
	scale_max_model(d, a, b, N, 14, m2);
	if (memcmp(c, d, N * 4) || memcmp(m1, m2, 32)) fail |= 1;

	/* gather: R rows of COLS words, B columns from column 4, row multipliers; scatter back with a permutation */
	st_fill(a, R * COLS, 16);
	for (unsigned r = 0; r < R; r++) b[r] = (1U << (14U - st_rand() % 3U)) * 0x00010001U;
	bf_gather(c, a + 4, R, B, b, COLS * 4);
	gather_model(d, a + 4, R, B, b, COLS * 4);
	if (memcmp(c, d, R * B * 4)) fail |= 2;
	for (unsigned r = 0; r < R; r++) br[r] = (uint16_t)((r * 7U) % R);
	memset(e, 0, W * 4);
	memset(f, 0, W * 4);
	bf_scatter(e + 8, c, R, B, br, COLS * 4);
	scatter_model(f + 8, c, R, B, br, COLS * 4);
	if (memcmp(e, f, W * 4)) fail |= 4;

	/* colmax over 2 runs */
	st_fill(a, N, 16);
	bf_colmax(a, N / 2, 2, (int16_t *)c);
	colmax_model(a, N / 2, 2, (int16_t *)d);
	if (memcmp(c, d, 64)) fail |= 8;

	/* ref16, both signs */
	for (unsigned i = 0; i < N / 2; i++) a[i] = st_rand();
	for (int neg = 0; neg < 2; neg++) {
		bf_ref16(c, (const int8_t *)a, N, neg);
		ref16_model(d, (const int8_t *)a, N, neg);
		if (memcmp(c, d, N * 4)) fail |= 16;
	}

	/* cmulc: x up to 2^14, r = int8 * 256, sar 16 (no wrap) and 9 (wraps: the model must agree anyway) */
	st_fill(a, N, 15);
	st_fill(e, N, 16);
	ref16_model(b, (const int8_t *)e, N, 0);
	for (unsigned sar = 9; sar <= 16; sar += 7) {
		bf_cmulc(c, b, a, N, sar);
		cmulc_model(d, b, a, N, sar);
		if (memcmp(c, d, N * 4)) fail |= 32;
		bf_cmulc_max(b, a, N, sar, m1);
		cmulc_max_model(b, a, N, sar, m2);
		if (memcmp(m1, m2, 32)) fail |= 64;
	}

	/* colpow */
	st_fill(a, N, 15);
	int16_t x1[8] __attribute__((aligned(16))), x2[8];
	const uint64_t s1 = bf_colpow(a, N, 15, x1), s2 = colpow_model(a, N, 15, x2);
	if (s1 != s2 || memcmp(x1, x2, 16)) fail |= 128;

	BF_FREE_INTERNAL(mem);
	return fail;
}

#else /* PC models */
#include <stdlib.h>
#include <time.h>

uint32_t bf_cycles(void)
{
	return (uint32_t)clock();
}

void bf_kernel_init(void)
{
	if (w1024 == NULL) {
		w1024 = malloc(1024 * 2);
		gen_table(w1024, 1024);
	}
}

static int sat16(int32_t v)
{
	return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

static void fft_model(int16_t *d, unsigned n, const int16_t *w)
{
	unsigned ie = 1;
	for (unsigned h = n / 2U; h > 0; h >>= 1, ie <<= 1) {
		unsigned ia = 0;
		for (unsigned j = 0; j < ie; j++) {
			const int32_t c = w[2 * j], s = w[2 * j + 1];
			for (unsigned i = 0; i < h; i++, ia++) {
				const unsigned m = ia + h;
				const int32_t re = (c * d[2 * m] + s * d[2 * m + 1] + 0x4000) >> 15;
				const int32_t im = (c * d[2 * m + 1] - s * d[2 * m] + 0x4000) >> 15;
				const int32_t ar = d[2 * ia], ai = d[2 * ia + 1];
				d[2 * m] = (int16_t)((ar - re) >> 1);
				d[2 * m + 1] = (int16_t)((ai - im) >> 1);
				d[2 * ia] = (int16_t)((ar + re) >> 1);
				d[2 * ia + 1] = (int16_t)((ai + im) >> 1);
			}
			ia += h;
		}
	}
}

void bf_fft_sc16(uint32_t *x, unsigned n)
{
	fft_model((int16_t *)x, n, w1024);
}

void bf_rotate(uint32_t *x, unsigned n, const uint32_t *coarse, const int16_t *fine, unsigned sar)
{
	int16_t *d = (int16_t *)x;
	for (unsigned t = 0; t < n; t++) {
		const int32_t cr = (int16_t)coarse[t / 16], ci = (int16_t)(coarse[t / 16] >> 16);
		const int32_t fr = fine[2 * (t % 16)], fi = fine[2 * (t % 16) + 1];
		const int32_t pr = (cr * fr - ci * fi) >> 15, pi = (cr * fi + ci * fr) >> 15;
		const int64_t xr = d[2 * t], xi = d[2 * t + 1];
		d[2 * t] = (int16_t)sat16((int32_t)((xr * pr - xi * pi) >> sar));
		d[2 * t + 1] = (int16_t)sat16((int32_t)((xr * pi + xi * pr) >> sar));
	}
}

void bigfft_flat_fft(uint32_t *x, unsigned n, const int16_t *w)
{
	fft_model((int16_t *)x, n, w);
}

void bf_scale_max(uint32_t *dst, const uint32_t *src, const uint32_t *mul, unsigned n, int16_t mm[16])
{
	scale_max_model(dst, src, mul, n, 14, mm);
}
void bf_gather(uint32_t *blk, const uint32_t *src, unsigned n1, unsigned b, const uint32_t *rowmul,
	       unsigned row_bytes)
{
	gather_model(blk, src, n1, b, rowmul, row_bytes);
}
void bf_scatter(uint32_t *dst, const uint32_t *blk, unsigned n1, unsigned b, const uint16_t *br1, unsigned row_bytes)
{
	scatter_model(dst, blk, n1, b, br1, row_bytes);
}
void bf_colmax(const uint32_t *x, unsigned n, unsigned cols, int16_t *mm)
{
	colmax_model(x, n, cols, mm);
}
void bf_ref16(uint32_t *dst, const int8_t *r8, unsigned n, int neg)
{
	ref16_model(dst, r8, n, neg);
}
void bf_cmulc_max(const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar, int16_t mm[16])
{
	cmulc_max_model(r, x, n, sar, mm);
}
void bf_cmulc(uint32_t *z, const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar)
{
	cmulc_model(z, r, x, n, sar);
}
uint64_t bf_colpow(const uint32_t *x, unsigned n, unsigned sar, int16_t mx[8])
{
	return colpow_model(x, n, sar, mx);
}
int bigfft_kernel_selftest(void)
{
	return 0;
}
#endif
