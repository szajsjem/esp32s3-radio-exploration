/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Decimator: raw receive words at 40 MS/s to packed int8 I/Q at 1 MS/s, in the stream's sink (dec.S kernels).
 *
 * Input: the dump engine with lanes DEC_LANES, bus bytes 0, 1, 1, 2 (byte 0 = Q[7:0], 1 = I[5:0] Q[9:8],
 * 2 = 0x8 I[9:6]). In 16-bit lanes: low = I[5:0] Q, high = 0x8 I Q[9:8] (I at bits 11:2). A mask and a sign flip give Q + 512
 * and 4 (I + 512) without shifts.
 * Chain: three halvings, (1,2,1) 40->20, (1,2,1) 20->10, (1,3,3,1)/8 10->5, then a 61-tap FIR (Kaiser, 0.35 MHz
 * passband, 0.65 MHz stopband, about 60 dB) keeping every fifth sample: 1 MS/s. All in int16 lanes. After stage 3 a
 * sample is 16 times the input LSB, offset removed.
 * Output: 2 bytes per sample (Q low byte, I high byte, as pack8.S), LSB = 2^-gain input LSB, DC tracked and removed,
 * into a ring in PSRAM.
 */
#ifndef CHIRP_DEC_H_
#define CHIRP_DEC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DEC_LANES  0x00081040U
#define DEC_IN_HZ  40000000U
#define DEC_OUT_HZ 1000000U
#define DEC_GROUP  64U   /* raw words per group: three halvings, each unrolled twice */
#define DEC_PIECE  8192U /* raw words per run of the stages */
#define DEC_TAPS   61U
#define DEC_NV     16U   /* coefficient vectors per phase table: 4 DEC_NV >= DEC_TAPS + 3 */
#define DEC_HCAP   (DEC_PIECE / 8U + DEC_TAPS + 64U)

struct dec4_args {
	const uint32_t *h;
	uint32_t s, n4;
	const int16_t *coef;
	uint32_t cstride, nv2;
	uint8_t *out;
	uint32_t shift;
	uint32_t k[16]; /* ones, DC, -128, 127 (16-bit lanes) */
} __attribute__((aligned(16)));

struct dec {
	uint32_t st1[8] __attribute__((aligned(16)));
	uint32_t st2[8] __attribute__((aligned(16)));
	uint32_t st3[8] __attribute__((aligned(16)));
	uint32_t carry[DEC_GROUP] __attribute__((aligned(16)));
	struct dec4_args a4;
	uint32_t h[DEC_HCAP + 16] __attribute__((aligned(16)));
	int16_t coef[4][(DEC_NV + 2U) * 8U] __attribute__((aligned(16))); /* two vectors of padding (dec.S reads ahead) */
	int16_t taps[DEC_TAPS];
	uint32_t hlen, s, ncarry;
	bool aligned;
	uint16_t *ring;
	uint32_t ring_n;        /* samples, a multiple of 4 */
	volatile uint32_t wpos; /* samples written since dec_reset() */
	int32_t dc_q8[2];       /* Q, I: DC subtracted, output LSB / 256 */
	unsigned dc_rate;       /* DC tracking: each call moves the estimate 2^-dc_rate of the way; 0: off */
	int gain;               /* output LSB = 2^-gain input LSB */
	uint32_t max_cyc, calls, resyncs;
	uint64_t raw;
	volatile int stop;
} __attribute__((aligned(16)));

/* Allocate (internal RAM) and design; ring: ring_n samples (a multiple of 4). NULL if no memory. */
struct dec *dec_new(uint16_t *ring, uint32_t ring_n, int gain);
void dec_reset(struct dec *d);
/* The stream sink (esp_sdr_rx_stream_fn_t): user is the struct dec. Works in place on the words. */
int dec_feed(void *user, const uint32_t *words, size_t count);
/* Bit-exact checks of the four kernels against C: 0, or a mask of the failing ones (1, 2, 4, 8). */
int dec_selftest(int (*log)(const char *fmt, ...));
/* The design's gain at input frequency f (Hz, -20 MHz..20 MHz), DC = 1. */
double dec_response(const struct dec *d, double f_hz);
/* A raw word in DEC_LANES layout. */
uint32_t dec_raw_word(int i, int q);

void dec_s1(const uint32_t *raw, uint32_t *out, uint32_t it, uint32_t st[8], const uint32_t k[12]);
void dec_s2(const uint32_t *in, uint32_t *out, uint32_t it, uint32_t st[8]);
void dec_s3(const uint32_t *in, uint32_t *out, uint32_t it, uint32_t st[8], const uint32_t k[12]);
void dec_s4(struct dec4_args *a);
void dec_pie_probe(uint32_t io[48]);
/* Cycles of each stage over DEC_PIECE random words in buf (internal RAM, 16-byte aligned). */
void dec_profile(uint32_t *buf, uint16_t *ring, uint32_t cyc[4]);

#endif
