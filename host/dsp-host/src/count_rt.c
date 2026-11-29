/* count_rt.c -- the counters behind count_shim.h (exported by the harness executables) */
#include <math.h>

#define AMYX_CNT_N 13
unsigned long long amyx_cnt[AMYX_CNT_N];
const char *const amyx_cnt_names[AMYX_CNT_N] = {"powf", "expf", "exp2f", "logf", "log2f", "log10f", "sinf",
                                                "cosf", "tanf", "tanhf", "atan2f", "fmodf", "sqrtf"};
#define C1(i, name) float amyx_cnt_##name(float a) { amyx_cnt[i]++; return name(a); }
#define C2(i, name) float amyx_cnt_##name(float a, float b) { amyx_cnt[i]++; return name(a, b); }
C2(0, powf)
C1(1, expf)
C1(2, exp2f)
C1(3, logf)
C1(4, log2f)
C1(5, log10f)
C1(6, sinf)
C1(7, cosf)
C1(8, tanf)
C1(9, tanhf)
C2(10, atan2f)
C2(11, fmodf)
C1(12, sqrtf)
