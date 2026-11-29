/* count_shim.h -- force-included (-include) into the "counted" plugin builds
 * (amyx_dsp_cnt_<name>.so): libm transcendentals become counting wrappers defined in the
 * harness (count_rt.c), so `amyx-dsp check` can report calls per block. Only for analysis:
 * the counted .so is never used for timing. 64-bit div/mod can't be counted this way on the
 * host (hardware instructions); the static ESP cross-check (tools/esp_lint.sh) reports those. */
#ifndef AMYX_COUNT_SHIM_H
#define AMYX_COUNT_SHIM_H
#include <math.h>
#ifdef __cplusplus
extern "C" {
#endif
float amyx_cnt_powf(float, float);
float amyx_cnt_expf(float);
float amyx_cnt_exp2f(float);
float amyx_cnt_logf(float);
float amyx_cnt_log2f(float);
float amyx_cnt_log10f(float);
float amyx_cnt_sinf(float);
float amyx_cnt_cosf(float);
float amyx_cnt_tanf(float);
float amyx_cnt_tanhf(float);
float amyx_cnt_atan2f(float, float);
float amyx_cnt_fmodf(float, float);
float amyx_cnt_sqrtf(float);
#ifdef __cplusplus
}
#endif
#define powf(a, b) amyx_cnt_powf(a, b)
#define expf(a) amyx_cnt_expf(a)
#define exp2f(a) amyx_cnt_exp2f(a)
#define logf(a) amyx_cnt_logf(a)
#define log2f(a) amyx_cnt_log2f(a)
#define log10f(a) amyx_cnt_log10f(a)
#define sinf(a) amyx_cnt_sinf(a)
#define cosf(a) amyx_cnt_cosf(a)
#define tanf(a) amyx_cnt_tanf(a)
#define tanhf(a) amyx_cnt_tanhf(a)
#define atan2f(a, b) amyx_cnt_atan2f(a, b)
#define fmodf(a, b) amyx_cnt_fmodf(a, b)
#define sqrtf(a) amyx_cnt_sqrtf(a)
#endif
