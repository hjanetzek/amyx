// dsp_kbench.c -- cycles per call of the host agent's calibration kernels
// (kernels.c, amyx-dsp bench --calib) on the ESP32-S3: n = 32, warm cache,
// random input refilled before each call (not timed), interrupts off on this
// core during each call, mean and min over many calls; IRAM and flash copies.
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "kernels.h"

extern const amyx_kernel_t amyx_kernels_iram[], amyx_kernels_flash[];
extern const uint32_t amyx_num_kernels_iram, amyx_num_kernels_flash;

static void bench(const amyx_kernel_t *k, void *state, float *buf, uint32_t n, uint32_t calls,
                  uint32_t *mean, uint32_t *min) {
    uint32_t r = 12345;
    uint64_t sum = 0;
    uint32_t lo = UINT32_MAX;
    memset(state, 0, AMYX_KERNEL_STATE_BYTES);
    for (uint32_t c = 0; c < calls + 16; c++) {
        for (uint32_t i = 0; i < n; i++) {
            r = r * 1664525u + 1013904223u;
            buf[i] = (float)(int32_t)r * (1.0f / 2147483648.0f);
        }
        portDISABLE_INTERRUPTS();
        uint32_t c0 = esp_cpu_get_cycle_count();
        k->run(buf, n, state);
        uint32_t dc = esp_cpu_get_cycle_count() - c0;
        portENABLE_INTERRUPTS();
        if (c >= 16) {   // first 16: warm-up
            sum += dc;
            if (dc < lo) lo = dc;
        }
    }
    *mean = (uint32_t)(sum / calls);
    *min = lo;
}

// "D Q [n] [calls]": "<kernel> iram=<mean>/<min> flash=<mean>/<min>" per kernel.
int amyx_dsp_kbench(uint32_t n, uint32_t calls, char *out, size_t outlen) {
    if (n == 0 || n > 256) n = 32;
    if (calls == 0 || calls > 5000) calls = 500;
    void *state = heap_caps_aligned_alloc(16, AMYX_KERNEL_STATE_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    float *buf = heap_caps_aligned_alloc(16, 256 * sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!state || !buf) {
        heap_caps_free(state);
        heap_caps_free(buf);
        snprintf(out, outlen, "error: no memory");
        return -1;
    }
    size_t len = 0;
    len += snprintf(out + len, outlen - len, "n=%lu;calls=%lu", (unsigned long)n, (unsigned long)calls);
    for (uint32_t i = 0; i < amyx_num_kernels_iram && len < outlen; i++) {
        uint32_t mi, ni, mf, nf;
        bench(&amyx_kernels_iram[i], state, buf, n, calls, &mi, &ni);
        bench(&amyx_kernels_flash[i], state, buf, n, calls, &mf, &nf);
        len += snprintf(out + len, outlen - len, ";%s=iram:%lu/%lu,flash:%lu/%lu", amyx_kernels_iram[i].name,
                        (unsigned long)mi, (unsigned long)ni, (unsigned long)mf, (unsigned long)nf);
    }
    heap_caps_free(state);
    heap_caps_free(buf);
    return 0;
}
