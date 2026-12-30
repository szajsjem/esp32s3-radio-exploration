/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * PC check of bigfft (C kernel models): bf_host <log2n> <outdir>
 * Writes x.bin (input, int16 I/Q), spec.bin (forward spectrum, natural order, complex double), r.bin (reference),
 * c.bin (|y| peaks and probes as text in c.txt) for host/check.py to compare against numpy.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bigfft.h"

static uint32_t lcg = 12345;
static int rnd(int amp)
{
	lcg = lcg * 1664525U + 1013904223U;
	return (int)((lcg >> 8) % (2U * amp + 1U)) - amp;
}

static void save(const char *dir, const char *name, const void *p, size_t bytes)
{
	char path[512];
	snprintf(path, sizeof path, "%s/%s", dir, name);
	FILE *fp = fopen(path, "wb");
	fwrite(p, 1, bytes, fp);
	fclose(fp);
}

int main(int argc, char **argv)
{
	const unsigned log2n = argc > 1 ? (unsigned)atoi(argv[1]) : 16;
	const char *dir = argc > 2 ? argv[2] : ".";
	const uint32_t n = 1UL << log2n;
	uint32_t *x = malloc(n * 4), *x0 = malloc(n * 4);
	struct bigfft f;

	/* forward: noise + a tone */
	for (uint32_t i = 0; i < n; i++) {
		double ph = 2 * M_PI * 1234.5 * i / n;
		x[i] = bf_word(rnd(300) + (int)(2000 * cos(ph)), rnd(300) + (int)(2000 * sin(ph)));
	}
	memcpy(x0, x, n * 4);
	save(dir, "x.bin", x0, n * 4);
	if (bigfft_init(&f, log2n, x) != 0) return 1;
	bigfft_forward(&f);
	double *X = malloc(n * 16);
	for (uint32_t k = 0; k < n; k++) bigfft_spectrum_at(&f, k, &X[2 * k], &X[2 * k + 1]);
	save(dir, "spec.bin", X, n * 16);
	printf("energy %.6e\n", bigfft_spectrum_energy(&f));

	/* correlation: reference = up chirp then down chirp (L each), signal = noise + reference at a delay with a
	 * frequency offset */
	const unsigned L = 2048;
	const uint32_t delay = n / 3 + 17;
	const double nu = 3e-4; /* cycles/sample */
	int8_t *ref = malloc(n * 2), ref_exp[BF_SUB_MAX];
	memset(x, 0, n * 4);
	for (unsigned m = 0; m < 2 * L; m++) {
		const double t = m % L, ph = M_PI * 0.5 * (t * t / L - t); /* sweep -fs/4 .. fs/4 */
		const double s = m < L ? 1.0 : -1.0;
		x[m] = bf_word((int)lrint(8000 * cos(ph)), (int)lrint(8000 * s * sin(ph)));
	}
	save(dir, "r.bin", x, 2 * L * 4);
	bigfft_init(&f, log2n, x);
	bigfft_corr_ref(&f, ref, ref_exp);

	for (uint32_t i = 0; i < n; i++) x[i] = bf_word(rnd(400), rnd(400));
	for (unsigned m = 0; m < 2 * L; m++) {
		const double t = m % L, ph = M_PI * 0.5 * (t * t / L - t);
		const double s = m < L ? 1.0 : -1.0;
		const double fo = 2 * M_PI * nu * m;
		const double a = 40;
		const uint32_t i = (delay + m) % n;
		x[i] = bf_word(bf_re(x[i]) + (int)lrint(a * cos(s * ph + fo)), bf_im(x[i]) + (int)lrint(a * sin(s * ph + fo)));
	}
	save(dir, "xc.bin", x, n * 4);
	struct bf_result res;
	memset(&res, 0, sizeof res);
	const uint32_t probes[] = {delay, delay + 1, delay - 3, 0, 5, n / 2, n - 1, delay + 25};
	res.nprobe = sizeof probes / sizeof probes[0];
	memcpy(res.probe_idx, probes, sizeof probes);
	bigfft_init(&f, log2n, x);
	bigfft_corr(&f, ref, ref_exp, &res);
	char path[512];
	snprintf(path, sizeof path, "%s/c.txt", dir);
	FILE *fp = fopen(path, "w");
	fprintf(fp, "%u %u %.6e\n", log2n, L, res.sum_mag2);
	for (unsigned i = 0; i < res.npeaks; i++) fprintf(fp, "P %u %.6e\n", res.peak[i].index, res.peak[i].mag2);
	for (unsigned i = 0; i < res.nprobe; i++)
		fprintf(fp, "Q %u %.6e %.6e\n", res.probe_idx[i], res.probe_re[i], res.probe_im[i]);
	fclose(fp);
	printf("done\n");
	return 0;
}
