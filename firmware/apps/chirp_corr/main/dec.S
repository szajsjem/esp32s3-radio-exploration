/*
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * 40 MS/s raw receive words to 1 MS/s, with the S3's PIE (dec.c drives it; dec.h has the layout and the scaling).
 * Lanes: one complex sample per 32-bit lane, Q in the low 16 bits, I in the high 16 bits. In memory order, so a
 * vector holds four consecutive samples.
 *
 * Halving stages, each (1, 2, 1) or (1, 3, 3, 1) then keep every other sample. Each takes two input vectors per
 * output vector. vunzip.32 splits them into even samples E and odd samples O. The stages look one sample ahead
 * (E1 = E shifted by one sample, src.q with SAR_BYTE 4 over this vector and the next). So each keeps the last
 * vector pair in st[8] between calls and puts out the vector before the newest. Every loop is unrolled twice, so
 * the current and next pairs swap registers instead of moving.
 *
 * void dec_s1(const uint32_t *raw, uint32_t *out, uint32_t it, uint32_t st[8], const uint32_t k[12]);
 *   16 raw words in, 8 samples out per iteration (out may be raw). k: lane mask, sign flip, (4, 1) multipliers.
 *   Unpack: word & mask ^ flip gives Q + 512 (low) and 4 (I + 512) (high) (dump lanes 0,1,1,2, dec.h).
 *   y = E + E1 + 2 O, then Q * 4 >> 2 and I * 1 >> 2: both lanes are sum (x + 512) over the 4 taps.
 * void dec_s2(const uint32_t *in, uint32_t *out, uint32_t it, uint32_t st[8]);
 *   16 samples in, 8 out per iteration (out may be in): y = E + E1 + 2 O.
 * void dec_s3(const uint32_t *in, uint32_t *out, uint32_t it, uint32_t st[8], const uint32_t k[12]);
 *   16 samples in, 8 out: y = (3 (O + E1)) >> 3 + (E + O1) >> 3 - 8192 (k: 3s, 1s, 8192s).
 * void dec_s4(struct dec4_args *a);
 *   The 5:1 FIR, 4 outputs per group: for each, QACC = sum of NV vectors of the history from the aligned sample
 *   below its window start times the coefficient table of that phase, srcmb >> shift. The four results are
 *   transposed (vzip.32) and their four partial sums added. Then >> 3, minus DC, clamp to int8, low bytes packed:
 *   Q low byte, I high byte per sample, 8 bytes per group.
 * void dec_pie_probe(uint32_t io[48]);
 *   Instruction semantics for the self-test's diagnosis: src.q at SAR_BYTE 4 and 12, srcmb after one vmulas.
 */

	.section .iram1.dec, "ax"

/* Software pipelined: each half-iteration unpacks the pair loaded during the half before, puts out the current
 * vector, and loads the pair after next into the registers just freed (fused .ld.incp). The prologue loads one pair,
 * so the loop reads 32 bytes past its input (discarded). */
	.align	4
	.global	dec_s1
	.type	dec_s1, @function
dec_s1:
	entry	a1, 32
	ee.vld.128.ip	q7, a6, 16	/* mask */
	ee.vld.128.ip	q6, a6, 16	/* sign flip */
	ee.vld.128.ip	q5, a6, 16	/* lane multipliers */
	movi.n	a8, 2
	wsr.sar	a8
	movi.n	a8, 4
	wur.sar_byte	a8
	mov.n	a9, a5
	ee.vld.128.ip	q0, a9, 16
	ee.vld.128.ip	q1, a9, 16
	ee.vld.128.ip	q2, a2, 16
	ee.vld.128.ip	q3, a2, 16
	loopnez	a4, .Ls1_end
	ee.andq	q2, q2, q7
	ee.andq	q3, q3, q7
	ee.xorq	q2, q2, q6
	ee.xorq	q3, q3, q6
	ee.vunzip.32	q2, q3
	ee.src.q	q4, q0, q2
	ee.vadds.s16	q4, q4, q0
	ee.vadds.s16.ld.incp	q0, a2, q1, q1, q1
	ee.vadds.s16	q4, q4, q1
	ee.vmul.s16.ld.incp	q1, a2, q4, q4, q5
	ee.vst.128.ip	q4, a3, 16
	ee.andq	q0, q0, q7
	ee.andq	q1, q1, q7
	ee.xorq	q0, q0, q6
	ee.xorq	q1, q1, q6
	ee.vunzip.32	q0, q1
	ee.src.q	q4, q2, q0
	ee.vadds.s16	q4, q4, q2
	ee.vadds.s16.ld.incp	q2, a2, q3, q3, q3
	ee.vadds.s16	q4, q4, q3
	ee.vmul.s16.ld.incp	q3, a2, q4, q4, q5
	ee.vst.128.ip	q4, a3, 16
.Ls1_end:
	ee.vst.128.ip	q0, a5, 16
	ee.vst.128.ip	q1, a5, 16
	retw.n
	.size	dec_s1, . - dec_s1

	.align	4
	.global	dec_s2
	.type	dec_s2, @function
dec_s2:
	entry	a1, 32
	movi.n	a8, 4
	wur.sar_byte	a8
	mov.n	a9, a5
	ee.vld.128.ip	q0, a9, 16
	ee.vld.128.ip	q1, a9, 16
	ee.vld.128.ip	q2, a2, 16
	ee.vld.128.ip	q3, a2, 16
	loopnez	a4, .Ls2_end
	ee.vunzip.32	q2, q3
	ee.src.q	q4, q0, q2
	ee.vadds.s16	q4, q4, q0
	ee.vadds.s16.ld.incp	q0, a2, q5, q1, q1
	ee.vadds.s16.ld.incp	q1, a2, q4, q4, q5
	ee.vst.128.ip	q4, a3, 16
	ee.vunzip.32	q0, q1
	ee.src.q	q4, q2, q0
	ee.vadds.s16	q4, q4, q2
	ee.vadds.s16.ld.incp	q2, a2, q5, q3, q3
	ee.vadds.s16.ld.incp	q3, a2, q4, q4, q5
	ee.vst.128.ip	q4, a3, 16
.Ls2_end:
	ee.vst.128.ip	q0, a5, 16
	ee.vst.128.ip	q1, a5, 16
	retw.n
	.size	dec_s2, . - dec_s2

	.align	4
	.global	dec_s3
	.type	dec_s3, @function
dec_s3:
	entry	a1, 32
	ee.vld.128.ip	q7, a6, 16	/* 3 */
	ee.vld.128.ip	q6, a6, 16	/* 1 */
	ee.vld.128.ip	q5, a6, 16	/* 8192 */
	movi.n	a8, 3
	wsr.sar	a8
	movi.n	a8, 4
	wur.sar_byte	a8
	mov.n	a9, a5
	ee.vld.128.ip	q0, a9, 16
	ee.vld.128.ip	q1, a9, 16
	ee.vld.128.ip	q2, a2, 16
	ee.vld.128.ip	q3, a2, 16
	loopnez	a4, .Ls3_end
	ee.vunzip.32	q2, q3
	ee.src.q	q4, q0, q2	/* E1 */
	ee.vadds.s16	q4, q4, q1	/* b = O + E1 */
	ee.src.q	q1, q1, q3	/* O1 */
	ee.vadds.s16	q1, q1, q0	/* a = E + O1 */
	ee.vmul.s16.ld.incp	q0, a2, q4, q4, q7
	ee.vmul.s16	q1, q1, q6
	ee.vadds.s16	q4, q4, q1
	ee.vsubs.s16.ld.incp	q1, a2, q4, q4, q5
	ee.vst.128.ip	q4, a3, 16
	ee.vunzip.32	q0, q1
	ee.src.q	q4, q2, q0
	ee.vadds.s16	q4, q4, q3
	ee.src.q	q3, q3, q1
	ee.vadds.s16	q3, q3, q2
	ee.vmul.s16.ld.incp	q2, a2, q4, q4, q7
	ee.vmul.s16	q3, q3, q6
	ee.vadds.s16	q4, q4, q3
	ee.vsubs.s16.ld.incp	q3, a2, q4, q4, q5
	ee.vst.128.ip	q4, a3, 16
.Ls3_end:
	ee.vst.128.ip	q0, a5, 16
	ee.vst.128.ip	q1, a5, 16
	retw.n
	.size	dec_s3, . - dec_s3

/* struct dec4_args: h 0, s 4, n4 8, coef 12, cstride 16, nv2 20, out 24, shift 28, k[16] at 32 (ones, dc, -128,
 * 127). Registers: a8 h, a9 s, a10 groups left, a11 coef, a12 cstride, a13 nv2, a14 out, a15 shift. The MAC loop
 * loads two vectors ahead (reads two vectors of history and table past the taps: dec.c pads both). */
	.macro	DEC_OUT qd
	ee.zero.qacc
	ee.vld.128.ip	q0, a4, 16
	ee.vld.128.ip	q1, a5, 16
	ee.vld.128.ip	q2, a4, 16
	ee.vld.128.ip	q3, a5, 16
	loopnez	a13, 1f
	ee.vmulas.s16.qacc.ld.ip	q0, a4, 16, q0, q1
	ee.vld.128.ip	q1, a5, 16
	ee.vmulas.s16.qacc.ld.ip	q2, a4, 16, q2, q3
	ee.vld.128.ip	q3, a5, 16
1:
	addi.n	a9, a9, 5	/* the next output's pointers, while the accumulator settles */
	DEC_PTRS
	ee.srcmb.s16.qacc	\qd, a15, 0
	.endm

/* a4: history at the aligned sample below window start a9; a5: that phase's table. */
	.macro	DEC_PTRS
	extui	a3, a9, 0, 2
	srli	a4, a9, 2
	slli	a4, a4, 4
	mull	a5, a3, a12
	add.n	a4, a4, a8
	add.n	a5, a5, a11
	.endm

	.align	4
	.global	dec_s4
	.type	dec_s4, @function
dec_s4:
	entry	a1, 32
	l32i	a8, a2, 0
	l32i	a9, a2, 4
	l32i	a10, a2, 8
	l32i	a11, a2, 12
	l32i	a12, a2, 16
	l32i	a13, a2, 20
	l32i	a14, a2, 24
	l32i	a15, a2, 28
	movi.n	a3, 3
	wsr.sar	a3
	beqz	a10, .L4_done
	DEC_PTRS
.L4_group:
	DEC_OUT	q4
	DEC_OUT	q5
	DEC_OUT	q6
	DEC_OUT	q7
	ee.vzip.32	q4, q6
	ee.vzip.32	q5, q7
	ee.vadds.s16	q4, q4, q6
	ee.vadds.s16	q5, q5, q7
	ee.vzip.32	q4, q5
	addi	a3, a2, 32
	ee.vadds.s16.ld.incp	q0, a3, q4, q4, q5
	ee.vld.128.ip	q1, a3, 16
	ee.vld.128.ip	q2, a3, 16
	ee.vld.128.ip	q3, a3, 16
	ee.vmul.s16	q4, q4, q0
	ee.vsubs.s16	q4, q4, q1
	ee.vmax.s16	q4, q4, q2
	ee.vmin.s16	q4, q4, q3
	ee.vunzip.8	q4, q5
	ee.vst.l.64.ip	q4, a14, 8
	addi.n	a10, a10, -1
	bnez	a10, .L4_group
	s32i	a9, a2, 4
	s32i	a14, a2, 24
.L4_done:
	retw.n
	.size	dec_s4, . - dec_s4

	.align	4
	.global	dec_pie_probe
	.type	dec_pie_probe, @function
dec_pie_probe:
	entry	a1, 32
	mov.n	a3, a2
	ee.vld.128.ip	q0, a3, 16
	ee.vld.128.ip	q1, a3, 16
	addi	a3, a2, 64
	movi.n	a8, 4
	wur.sar_byte	a8
	ee.src.q	q2, q0, q1
	ee.vst.128.ip	q2, a3, 16
	movi.n	a8, 12
	wur.sar_byte	a8
	ee.src.q	q2, q0, q1
	ee.vst.128.ip	q2, a3, 16
	ee.zero.qacc
	ee.vmulas.s16.qacc	q0, q1
	movi.n	a8, 4
	ee.srcmb.s16.qacc	q2, a8, 0
	ee.vst.128.ip	q2, a3, 16
	ee.srcmb.s16.qacc	q2, a8, 0
	ee.vst.128.ip	q2, a3, 16
	ee.zero.qacc
	ee.vmulas.s16.qacc	q0, q1
	ee.srcmb.s16.qacc	q2, a8, 1
	ee.vst.128.ip	q2, a3, 16
	ee.vmulas.s16.qacc	q0, q1
	ee.srcmb.s16.qacc	q2, a8, 0
	ee.vst.128.ip	q2, a3, 16
	retw.n
	.size	dec_pie_probe, . - dec_pie_probe
