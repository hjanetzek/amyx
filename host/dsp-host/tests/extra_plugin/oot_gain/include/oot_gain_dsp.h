/* oot_gain_dsp.h -- the C++ kernel of the out-of-tree test plugin, called from C. Lives in
 * include/ (added by oot_gain.cmake: AMYX_PLUGIN_INCLUDE_DIRS). */
#ifndef OOT_GAIN_DSP_H
#define OOT_GAIN_DSP_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* one-pole smoothed gain, in place on nbuf buffers of n samples; returns the new current gain */
float oot_gain_run(float cur, float target, float k, float *const *buf, uint32_t nbuf, uint32_t n);
#ifdef __cplusplus
}
#endif
#endif
