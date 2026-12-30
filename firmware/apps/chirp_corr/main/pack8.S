/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Raw receive words (Q 9:0, I 19:10, other bits above) to packed samples, 8 at a time with the S3's PIE:
 * per sample one 16-bit word, Q saturated to int8 in the low byte, I in the high byte.
 *
 * void chirp_pack8(const uint32_t *in, uint32_t *out, uint32_t groups, const uint32_t consts[16]);
 *   in, out: 16-byte aligned; out may be in (each 16-byte store goes over input already loaded).
 *   groups: 8 samples each. consts: 0xffff0000 x4, 1 x8 (s16), -128 x8, 127 x8.
 *
 * Per 32-bit lane: X = v << 6 has Q << 6 in its low half; Z = X << 6 = v << 12 has I << 6 in its high half.
 * Y = X ^ ((X ^ Z) & 0xffff0000) takes the low half of X and the high half of Z. vmul.s16 by 1 shifts right by
 * SAR (6) in 16-bit lanes, arithmetic: Q and I sign-extended. vmax/vmin saturate, vunzip.8 keeps the low bytes.
 *
 * void chirp_rowsum8(const uint16_t *pk, uint32_t n16, const uint32_t masks[8], int32_t sums[2]);
 *   Sums of I and Q over n16 * 8 packed samples (masks: 0x01000100 x4 picks I, 0x00010001 x4 picks Q).
 * void chirp_unpack8(uint32_t *dst_last, const uint16_t *src_last, uint32_t n16, const uint32_t k[8]);
 *   Packed samples to bigfft words, I << 4 - di in bits 15:0, Q << 4 - dq in 31:16 (saturating), from the last
 *   vector down (dst_last / src_last: the last 16 bytes of each), so dst may be the input's own start: every store
 *   goes over packed bytes already read. k: 0x00010001 x4, then the word di | dq << 16 x4.
 */

	.text
	.align	4
	.global	chirp_pack8
	.type	chirp_pack8, @function
chirp_pack8:
	entry	a1, 32
	beqz	a4, .Ldone
	ee.vld.128.ip	q0, a5, 16	/* high-half mask */
	ee.vld.128.ip	q1, a5, 16	/* ones */
	ee.vld.128.ip	q2, a5, 16	/* -128 */
	ee.vld.128.ip	q3, a5, 16	/* 127 */
	movi.n	a6, 6
	wsr.sar	a6
	loopnez	a4, .Ldone
	ee.vld.128.ip	q4, a2, 16
	ee.vld.128.ip	q6, a2, 16
	ee.vsl.32	q4, q4
	ee.vsl.32	q6, q6
	ee.vsl.32	q5, q4
	ee.vsl.32	q7, q6
	ee.xorq	q5, q5, q4
	ee.xorq	q7, q7, q6
	ee.andq	q5, q5, q0
	ee.andq	q7, q7, q0
	ee.xorq	q4, q4, q5
	ee.xorq	q6, q6, q7
	ee.vmul.s16	q4, q4, q1
	ee.vmul.s16	q6, q6, q1
	ee.vmax.s16	q4, q4, q2
	ee.vmax.s16	q6, q6, q2
	ee.vmin.s16	q4, q4, q3
	ee.vmin.s16	q6, q6, q3
	ee.vunzip.8	q4, q6
	ee.vst.128.ip	q4, a3, 16
.Ldone:
	retw.n
	.size	chirp_pack8, . - chirp_pack8

	.align	4
	.global	chirp_rowsum8
	.type	chirp_rowsum8, @function
chirp_rowsum8:
	entry	a1, 32
	ee.vld.128.ip	q6, a4, 16	/* I bytes */
	ee.vld.128.ip	q7, a4, 16	/* Q bytes */
	mov.n	a8, a2
	ee.zero.accx
	loopnez	a3, .Lrs_i
	ee.vld.128.ip	q0, a2, 16
	ee.vmulas.s8.accx	q0, q6
.Lrs_i:
	rur.accx_0	a9
	s32i.n	a9, a5, 0
	ee.zero.accx
	loopnez	a3, .Lrs_q
	ee.vld.128.ip	q0, a8, 16
	ee.vmulas.s8.accx	q0, q7
.Lrs_q:
	rur.accx_0	a9
	s32i.n	a9, a5, 4
	retw.n
	.size	chirp_rowsum8, . - chirp_rowsum8

/* zip with zeros: lanes Q0 I0 Q1 I1 .. << 8; unzip.16: Q0..Q7 | I0..I7; zip.16 the other way round: I0 Q0 I1 Q1 ..;
 * vmul by 1 >> 4: << 4. */
	.align	4
	.global	chirp_unpack8
	.type	chirp_unpack8, @function
chirp_unpack8:
	entry	a1, 32
	ee.vld.128.ip	q6, a5, 16	/* ones */
	ee.vld.128.ip	q7, a5, 16	/* DC */
	movi.n	a8, 4
	wsr.sar	a8
	loopnez	a4, .Lu_end
	ee.zero.q	q0
	ee.vld.128.ip	q1, a3, -16
	ee.vzip.8	q0, q1
	ee.vunzip.16	q0, q1
	ee.vzip.16	q1, q0
	ee.vmul.s16	q1, q1, q6
	ee.vmul.s16	q0, q0, q6
	ee.vsubs.s16	q1, q1, q7
	ee.vsubs.s16	q0, q0, q7
	ee.vst.128.ip	q0, a2, -16
	ee.vst.128.ip	q1, a2, -16
.Lu_end:
	retw.n
	.size	chirp_unpack8, . - chirp_unpack8
