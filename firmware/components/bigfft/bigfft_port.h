/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* bigfft: the platform (ESP-IDF on the S3, or the PC build in host/). */
#ifndef BIGFFT_PORT_H_
#define BIGFFT_PORT_H_

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define BF_ALLOC_INTERNAL(bytes) heap_caps_aligned_alloc(16, (bytes), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#define BF_FREE_INTERNAL(p) heap_caps_free(p)
#else
#include <stdlib.h>
#define BF_ALLOC_INTERNAL(bytes) _bf_host_alloc(bytes)
#ifdef _WIN32
#define BF_FREE_INTERNAL(p) _aligned_free(p)
#else
#define BF_FREE_INTERNAL(p) free(p)
#endif
static inline void *_bf_host_alloc(size_t bytes)
{
#ifdef _WIN32
	return _aligned_malloc(bytes, 16);
#else
	return aligned_alloc(16, bytes);
#endif
}
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#endif
