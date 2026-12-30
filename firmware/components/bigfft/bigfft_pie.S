/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * bigfft: ESP32-S3 PIE kernels for the passes (bigfft_kernel.c wraps them; C models of the same arithmetic there).
 * A word is one sample: I (re) in bits 15:0, Q (im) in 31:16. Every pointer 16-byte aligned, every count of
 * vectors (4 samples) nonzero unless said otherwise. ee.vmul.s16 / ee.cmul.s16 keep bits SAR+15..SAR of the
 * product (floor, wrapping): the callers pick SAR so that nothing wraps. ee.cmul.s16 modes 2/3 give
 * conj(first) * second; ee.vsubs.s16 saturates.
 *
 * void bf_pie_scale_max(uint32_t *dst, const uint32_t *src, const uint32_t *mul, unsigned n4, unsigned sar,
 *                       int16_t mm[16]);
 *   dst = src * mul >> sar per 16-bit lane; mm[0..7] lane maxima, mm[8..15] lane minima (of 0 and the outputs).
 * void bf_pie_gather(uint32_t *blk, const uint32_t *src, unsigned n1, unsigned b, const uint32_t *rowmul,
 *                    unsigned row_bytes);
 *   Column block in: for rows r < n1 (step 4), columns j < b (step 4): blk[j * n1 + r] = src[r * row + j] *
 *   rowmul[r] >> 14 (rowmul: the same int16 multiplier in both halves). 4x4 word transposes with ee.vzip.32.
 * void bf_pie_scatter(uint32_t *dst, const uint32_t *blk, unsigned n1, unsigned b, const uint16_t *br1,
 *                     unsigned row_bytes);
 *   Column block out: dst[br1[p] * row + j] = blk[j * n1 + p].
 * void bf_pie_colmax(const uint32_t *x, unsigned n4, unsigned cols, int16_t *mm);
 *   Per run of n4 vectors (cols of them, back to back): 16 int16 as bf_pie_scale_max's mm.
 * void bf_pie_ref16(uint32_t *dst, const int8_t *r8, unsigned n16, unsigned neg);
 *   int8 I/Q pairs to int16 * 256 (negated if neg), n16 vectors of 16 bytes in, 2 n16 out.
 * void bf_pie_cmulc_max(const uint32_t *r, const uint32_t *x, unsigned n4, unsigned sar, int16_t mm[16]);
 * void bf_pie_cmulc(uint32_t *z, const uint32_t *r, const uint32_t *x, unsigned n4, unsigned sar);
 *   z = r * conj(x) >> sar: only the lane extremes (mm), or the products.
 * void bf_pie_colpow(const uint32_t *x, unsigned n4, unsigned sar, int16_t mx[8], uint32_t sum[2]);
 *   mx: lane maxima of |x|^2 >> sar (in the I lanes); sum: the exact sum of |x|^2 (40 bits, low word first).
 * All clobber q0..q7, SAR; colpow the accumulator.
 */

	.text

	.align	4
	.global	bf_pie_scale_max
	.type	bf_pie_scale_max, @function
bf_pie_scale_max:
	entry	a1, 32
	wsr.sar	a6
	ee.zero.q	q6
	ee.zero.q	q7
	loopnez	a5, .Lsm_end
	ee.vld.128.ip	q0, a3, 16
	ee.vld.128.ip	q1, a4, 16
	ee.vmul.s16	q0, q0, q1
	ee.vmax.s16	q6, q6, q0
	ee.vmin.s16	q7, q7, q0
	ee.vst.128.ip	q0, a2, 16
.Lsm_end:
	ee.vst.128.ip	q6, a7, 16
	ee.vst.128.ip	q7, a7, 0
	retw.n
	.size	bf_pie_scale_max, . - bf_pie_scale_max

/* a2 blk, a3 src, a4 n1 -> row groups, a5 b -> column groups, a6 rowmul, a7 row bytes S.
 * a8 load pointer, a9 store pointer, a11 16 - 3 S, a12 column stride (n1 * 4), a13 4 S, a14 store start. */
	.align	4
	.global	bf_pie_gather
	.type	bf_pie_gather, @function
bf_pie_gather:
	entry	a1, 32
	movi.n	a8, 14
	wsr.sar	a8
	srli	a5, a5, 2
	slli	a12, a4, 2
	addx2	a11, a7, a7
	neg	a11, a11
	addi	a11, a11, 16
	srli	a4, a4, 2
	slli	a13, a7, 2
	mov.n	a14, a2
.Lg_rows:
	ee.vldbc.32.ip	q4, a6, 4
	ee.vldbc.32.ip	q5, a6, 4
	ee.vldbc.32.ip	q6, a6, 4
	ee.vldbc.32.ip	q7, a6, 4
	mov.n	a8, a3
	mov.n	a9, a14
	loopnez	a5, .Lg_cols
	ee.vld.128.xp	q0, a8, a7
	ee.vld.128.xp	q1, a8, a7
	ee.vld.128.xp	q2, a8, a7
	ee.vld.128.xp	q3, a8, a11
	ee.vmul.s16	q0, q0, q4
	ee.vmul.s16	q1, q1, q5
	ee.vmul.s16	q2, q2, q6
	ee.vmul.s16	q3, q3, q7
	ee.vzip.32	q0, q2
	ee.vzip.32	q1, q3
	ee.vzip.32	q0, q1
	ee.vzip.32	q2, q3
	ee.vst.128.xp	q0, a9, a12
	ee.vst.128.xp	q1, a9, a12
	ee.vst.128.xp	q2, a9, a12
	ee.vst.128.xp	q3, a9, a12
.Lg_cols:
	add.n	a3, a3, a13
	addi.n	a14, a14, 16
	addi.n	a4, a4, -1
	bnez.n	a4, .Lg_rows
	retw.n
	.size	bf_pie_gather, . - bf_pie_gather

/* a2 dst, a3 blk, a4 n1 -> row groups, a5 b -> column groups, a6 br1, a7 row bytes.
 * a8..a11 the four row pointers, a12 load pointer, a13 column stride, a14 load start. */
	.align	4
	.global	bf_pie_scatter
	.type	bf_pie_scatter, @function
bf_pie_scatter:
	entry	a1, 32
	srli	a5, a5, 2
	slli	a13, a4, 2
	srli	a4, a4, 2
	mov.n	a14, a3
.Ls_rows:
	l16ui	a8, a6, 0
	l16ui	a9, a6, 2
	l16ui	a10, a6, 4
	l16ui	a11, a6, 6
	addi.n	a6, a6, 8
	mull	a8, a8, a7
	mull	a9, a9, a7
	mull	a10, a10, a7
	mull	a11, a11, a7
	add.n	a8, a8, a2
	add.n	a9, a9, a2
	add.n	a10, a10, a2
	add.n	a11, a11, a2
	mov.n	a12, a14
	loopnez	a5, .Ls_cols
	ee.vld.128.xp	q0, a12, a13
	ee.vld.128.xp	q1, a12, a13
	ee.vld.128.xp	q2, a12, a13
	ee.vld.128.xp	q3, a12, a13
	ee.vzip.32	q0, q2
	ee.vzip.32	q1, q3
	ee.vzip.32	q0, q1
	ee.vzip.32	q2, q3
	ee.vst.128.ip	q0, a8, 16
	ee.vst.128.ip	q1, a9, 16
	ee.vst.128.ip	q2, a10, 16
	ee.vst.128.ip	q3, a11, 16
.Ls_cols:
	addi.n	a14, a14, 16
	addi.n	a4, a4, -1
	bnez.n	a4, .Ls_rows
	retw.n
	.size	bf_pie_scatter, . - bf_pie_scatter

	.align	4
	.global	bf_pie_colmax
	.type	bf_pie_colmax, @function
bf_pie_colmax:
	entry	a1, 32
.Lc_col:
	ee.zero.q	q6
	ee.zero.q	q7
	loopnez	a3, .Lc_end
	ee.vld.128.ip	q0, a2, 16
	ee.vmax.s16	q6, q6, q0
	ee.vmin.s16	q7, q7, q0
.Lc_end:
	ee.vst.128.ip	q6, a5, 16
	ee.vst.128.ip	q7, a5, 16
	addi.n	a4, a4, -1
	bnez.n	a4, .Lc_col
	retw.n
	.size	bf_pie_colmax, . - bf_pie_colmax

	.align	4
	.global	bf_pie_ref16
	.type	bf_pie_ref16, @function
bf_pie_ref16:
	entry	a1, 32
	ee.zero.q	q7
	beqz.n	a5, .Lr_pos
	loopnez	a4, .Lr_neg_end
	ee.zero.q	q0
	ee.vld.128.ip	q1, a3, 16
	ee.vzip.8	q0, q1
	ee.vsubs.s16	q0, q7, q0
	ee.vsubs.s16	q1, q7, q1
	ee.vst.128.ip	q0, a2, 16
	ee.vst.128.ip	q1, a2, 16
.Lr_neg_end:
	retw.n
.Lr_pos:
	loopnez	a4, .Lr_pos_end
	ee.zero.q	q0
	ee.vld.128.ip	q1, a3, 16
	ee.vzip.8	q0, q1
	ee.vst.128.ip	q0, a2, 16
	ee.vst.128.ip	q1, a2, 16
.Lr_pos_end:
	retw.n
	.size	bf_pie_ref16, . - bf_pie_ref16

	.align	4
	.global	bf_pie_cmulc_max
	.type	bf_pie_cmulc_max, @function
bf_pie_cmulc_max:
	entry	a1, 32
	wsr.sar	a5
	ee.zero.q	q6
	ee.zero.q	q7
	loopnez	a4, .Lm_end
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q1, a3, 16
	ee.cmul.s16	q2, q1, q0, 2
	ee.cmul.s16	q2, q1, q0, 3
	ee.vmax.s16	q6, q6, q2
	ee.vmin.s16	q7, q7, q2
.Lm_end:
	ee.vst.128.ip	q6, a6, 16
	ee.vst.128.ip	q7, a6, 0
	retw.n
	.size	bf_pie_cmulc_max, . - bf_pie_cmulc_max

	.align	4
	.global	bf_pie_cmulc
	.type	bf_pie_cmulc, @function
bf_pie_cmulc:
	entry	a1, 32
	wsr.sar	a6
	loopnez	a5, .Lz_end
	ee.vld.128.ip	q0, a3, 16
	ee.vld.128.ip	q1, a4, 16
	ee.cmul.s16	q2, q1, q0, 2
	ee.cmul.s16	q2, q1, q0, 3
	ee.vst.128.ip	q2, a2, 16
.Lz_end:
	retw.n
	.size	bf_pie_cmulc, . - bf_pie_cmulc

	.align	4
	.global	bf_pie_colpow
	.type	bf_pie_colpow, @function
bf_pie_colpow:
	entry	a1, 32
	wsr.sar	a4
	ee.zero.q	q1
	ee.zero.accx
	loopnez	a3, .Lp_end
	ee.vld.128.ip	q0, a2, 16
	ee.cmul.s16	q2, q0, q0, 2
	ee.cmul.s16	q2, q0, q0, 3
	ee.vmax.s16	q1, q1, q2
	ee.vmulas.s16.accx	q0, q0
.Lp_end:
	ee.vst.128.ip	q1, a5, 0
	rur.accx_0	a8
	rur.accx_1	a9
	s32i.n	a8, a6, 0
	s32i.n	a9, a6, 4
	retw.n
	.size	bf_pie_colpow, . - bf_pie_colpow
