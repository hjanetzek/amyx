/* kernels.h -- reference kernels for the host/ESP speed calibration (amyx-dsp bench).
 *
 * Plain C99, float only, no platform headers: the same file is meant to be compiled into the
 * native firmware, which measures cycles per call there (esp_cpu_get_cycle_count()) for
 * n = 32. The host measures ns per call; the per-kernel ratio turns host timings of a plugin
 * into an ESP estimate (an estimate: caches, PSRAM and IRAM placement differ).
 * Each kernel processes one block of n samples in place on buf (n <= AMYX_KERNEL_MAX_N),
 * state is AMYX_KERNEL_STATE_BYTES zeroed bytes, 16-byte aligned. */
#ifndef AMYX_DSP_KERNELS_H
#define AMYX_DSP_KERNELS_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define AMYX_KERNEL_MAX_N 1024u
#define AMYX_KERNEL_STATE_BYTES 40960u

typedef struct {
    const char *name;
    const char *what;
    void (*run)(float *buf, uint32_t n, void *state);
} amyx_kernel_t;

extern const amyx_kernel_t amyx_kernels[];
extern const uint32_t amyx_num_kernels;

#ifdef __cplusplus
}
#endif
#endif
