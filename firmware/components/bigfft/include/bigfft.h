/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * bigfft: cache-aware FFT and FFT correlation for transforms far larger than the S3's internal RAM (up to 2^20
 * complex points, 4 MB, in PSRAM), on one core.
 *
 * Why: a flat radix-2 FFT over PSRAM (esp-dsp's dsps_fft2r_* on a large buffer) walks the whole array once per
 * stage with strides up to N/2, so almost every butterfly misses the 32 KB data cache. Here N = N1 * N2 (four-step
 * / Bailey decomposition, N1, N2 <= 1024) and every pass touches PSRAM once, in whole cache lines:
 *   pass 1 (columns): 16 adjacent columns at a time = 64 contiguous bytes of each row, gathered into internal RAM,
 *                     N1-point FFTs there, scattered back in place;
 *   pass 2 (rows):    each row (4 KB, contiguous) loaded once, twiddled, N2-point FFT; for a correlation the
 *                     product with the reference spectrum and the first inverse step run on the same row before it
 *                     goes back (forward pass 2 + multiply + inverse pass 1 fused);
 *   pass 3 (columns): column blocks again, last inverse step; peaks are found on the fly, nothing is written.
 * The sub-FFTs are esp-dsp's PIE int16 kernel (in internal RAM, 16-byte aligned), twiddles the PIE rotate kernel;
 * the loads, transposes, reference product and peak pre-check are PIE too (bigfft_pie.S).
 * Work memory: one column block plus row buffers in internal RAM, either the caller's (bigfft_set_work(), e.g. the
 * radio's dump banks between captures: 32-column blocks) or allocated on first use (16 columns).
 *
 * Numbers: int16 I/Q in PSRAM with a power-of-two exponent per column (after pass 1) or per row (after pass 2):
 * every sub-FFT input is normalised to 2^13..2^14 first (block floating point), so precision does not depend on
 * the signal level. The output of a forward transform is in "transposed" order (bigfft_spectrum_at()).
 */
#ifndef BIGFFT_H_
#define BIGFFT_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BF_LOG2N_MIN 12
#define BF_LOG2N_MAX 20
#define BF_SUB_MAX   1024U /* largest sub-FFT (N1, N2) */
#define BF_B         16U   /* columns per block in the column passes: 64 bytes of each row (own work memory) */
#define BF_B_MAX     32U   /* the widest block, with a caller's work area of bigfft_work_bytes(BF_B_MAX) */
#define BF_PEAKS     8U
#define BF_PROBES    16U

/* A sample: I (re) in bits 15:0, Q (im) in 31:16. */
static inline uint32_t bf_word(int re, int im)
{
	return (uint32_t)(uint16_t)re | ((uint32_t)(uint16_t)im << 16);
}
static inline int bf_re(uint32_t w) { return (int16_t)w; }
static inline int bf_im(uint32_t w) { return (int16_t)(w >> 16); }

/* Cycle counters per pass (0..2) and step. */
enum bf_step { BF_T_LOAD, BF_T_ROT, BF_T_FFT, BF_T_POST, BF_T_STORE, BF_T_N };

struct bf_peak {
	uint32_t index;
	double mag2;   /* |y|^2, true scale */
};

/* What pass 3 of a correlation found. y[n] = N * conj(corr[n]), corr[n] = sum_m x[m + n] conj(r[m]) (circular). */
struct bf_result {
	struct bf_peak peak[BF_PEAKS]; /* strongest first, at least `sep` apart */
	unsigned npeaks;
	double sum_mag2;               /* sum of |y|^2 over every lag */
	unsigned nprobe;               /* in: lags to read back (bigfft_corr_probe) */
	uint32_t probe_idx[BF_PROBES];
	double probe_re[BF_PROBES], probe_im[BF_PROBES];
};

struct bigfft {
	unsigned log2n, log2n1, log2n2, n1, n2;
	uint32_t n;
	uint32_t *data;  /* N samples, any RAM (PSRAM) */
	unsigned sep;    /* peak separation in samples (default 8) */
	int raw10;       /* pass 1 input is raw receive words (esp_sdr_rx.h: Q 9:0, I 19:10), taken as I/Q << 4 */
	const int32_t *row_dc; /* with raw10, optional: per row (N2 consecutive samples) the sums of I and Q
				* (raw units, 2 per row): the row's mean is subtracted (DC removal) */
	uint32_t t[3][BF_T_N];
	unsigned b;      /* columns per block of the column passes (set by bigfft_set_work()) */
	/* internal */
	int8_t col_exp[BF_SUB_MAX], row_exp[BF_SUB_MAX];
	uint16_t br1[BF_SUB_MAX], br2[BF_SUB_MAX];
	uint32_t *blk;   /* b * N1 words, internal RAM */
	uint32_t *row, *row2;
	uint32_t *r16, *tmp; /* a reference row as int16, the product before its bit reversal */
	uint32_t *mul;   /* per column (pass 2) or row (passes 1, 3): the load scaling, 2^(14 - shift) in both halves */
	int16_t *mm;     /* lane extremes, 16 per column of a block */
	float *tw_lo, *tw_hi;
	uint32_t *coarse; /* BF_SUB_MAX / 16 words */
	int16_t *fine;    /* 32 int16 */
};

/* Internal RAM of the work buffers for b-column blocks (any transform size), and of the tables bigfft_init()
 * allocates once. */
size_t bigfft_work_bytes(unsigned b);
size_t bigfft_table_bytes(void);

/* Set up an N = 2^log2n transform on data (N words, 4-byte aligned). 0, -1 (size), -2 (no internal RAM). */
int bigfft_init(struct bigfft *f, unsigned log2n, uint32_t *data);
/* Work buffers for the next passes: mem (internal RAM, 16-byte aligned) of bytes, the widest block that fits
 * (BF_B_MAX or BF_B). NULL: none (a pass then takes bigfft's own, BF_B columns, allocated on first use and kept).
 * 0, -1 (too small or misaligned). */
int bigfft_set_work(struct bigfft *f, void *mem, size_t bytes);
/* bigfft's own work buffers (two heap blocks, BF_B columns; allocated once, kept): 0, -1 (no internal RAM). */
int bigfft_own_work(struct bigfft *f);

/* Forward transform in place: natural-order samples in, spectrum out (bigfft_spectrum_at()). */
void bigfft_forward(struct bigfft *f);
/* X[k] of the last bigfft_forward(), true scale. */
void bigfft_spectrum_at(const struct bigfft *f, uint32_t k, double *re, double *im);
/* sum |X[k]|^2 of the last bigfft_forward(), true scale. */
double bigfft_spectrum_energy(const struct bigfft *f);

/* Reference spectrum for bigfft_corr(): transforms data (destroyed) into ref (2 * N int8, any RAM) and ref_exp
 * (N1 exponents). */
void bigfft_corr_ref(struct bigfft *f, int8_t *ref, int8_t *ref_exp);
/* Circular cross-correlation of data (destroyed) with the reference: peaks, energy and the probe lags. */
void bigfft_corr(struct bigfft *f, const int8_t *ref, const int8_t *ref_exp, struct bf_result *res);

/* The pieces (bigfft_forward() = pass1 + pass2 FWD). */
enum bf_mode { BF_FWD, BF_REF, BF_CORR };
void bigfft_pass1(struct bigfft *f);
void bigfft_pass2(struct bigfft *f, enum bf_mode mode, int8_t *ref, int8_t *ref_exp);
void bigfft_pass3(struct bigfft *f, struct bf_result *res);

/* W_N^m = exp(-2 pi i m / N) from the two-level table. */
void bigfft_twiddle(const struct bigfft *f, uint32_t m, float *re, float *im);

/* Kernels (bigfft_kernel.c): forward FFT of n <= 1024 points in place, 16-byte aligned, output bit-reversed and
 * scaled by 1/n; x[t] = x[t] * coarse[t / 16] * fine[t % 16] >> sar (Q15 twiddles), n a multiple of 16. */
void bf_kernel_init(void);
void bf_fft_sc16(uint32_t *x, unsigned n);
void bf_rotate(uint32_t *x, unsigned n, const uint32_t *coarse, const int16_t *fine, unsigned sar);
/* Pass kernels (bigfft_pie.S; bit-exact C models on the PC). n: samples, a multiple of 4 (ref16: of 8); mm: lane
 * maxima then minima (of 0 and the values), 8 + 8 int16; vmul/cmul keep bits sar+15..sar of the product (floor,
 * wrapping). */
void bf_scale_max(uint32_t *dst, const uint32_t *src, const uint32_t *mul, unsigned n, int16_t mm[16]); /* sar 14 */
void bf_gather(uint32_t *blk, const uint32_t *src, unsigned n1, unsigned b, const uint32_t *rowmul,
	       unsigned row_bytes); /* blk[j n1 + r] = src row r word j * rowmul[r] >> 14, j < b, r < n1 */
void bf_scatter(uint32_t *dst, const uint32_t *blk, unsigned n1, unsigned b, const uint16_t *br1,
		unsigned row_bytes); /* dst row br1[p] word j = blk[j n1 + p] */
void bf_colmax(const uint32_t *x, unsigned n, unsigned cols, int16_t *mm); /* cols runs of n, 16 int16 each */
void bf_ref16(uint32_t *dst, const int8_t *r8, unsigned n, int neg); /* int8 pairs * 256, negated if neg */
void bf_cmulc_max(const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar, int16_t mm[16]);
void bf_cmulc(uint32_t *z, const uint32_t *r, const uint32_t *x, unsigned n, unsigned sar); /* r conj(x) >> sar */
uint64_t bf_colpow(const uint32_t *x, unsigned n, unsigned sar, int16_t mx[8]); /* sum |x|^2; lane max >> sar */
/* The PIE kernels against the C models: 0, a bit mask of the failing kernels, -1 (no memory). */
int bigfft_kernel_selftest(void);
/* esp-dsp's radix-2 kernel on a whole array of any size, with its own table (bigfft_flat_table()): the
 * cache-unaware comparison. */
size_t bigfft_flat_table_bytes(unsigned n);
void bigfft_flat_table(int16_t *w, unsigned n);
void bigfft_flat_fft(uint32_t *x, unsigned n, const int16_t *w);
/* Cycle counter of the platform (0 on the PC build without one). */
uint32_t bf_cycles(void);

#ifdef __cplusplus
}
#endif

#endif /* BIGFFT_H_ */
