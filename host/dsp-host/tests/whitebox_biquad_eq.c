/* whitebox_biquad_eq.c -- the plugin source compiled once more with its descriptor renamed, so
 * the tests can look at the private state: smoothed params must equal their targets exactly. */
#define amyx_dsp_plugin_biquad_eq wb_desc_biquad_eq
#include "../../../../tulip/amyboard/dsp/plugins/biquad_eq/biquad_eq.c"
const amyx_dsp_plugin_t *wb_biquad_eq(void) { return &wb_desc_biquad_eq; }
int wb_biquad_eq_settled(const void *mem)
{
    const st_t *s = (const st_t *)mem;
    if (s->moving)
        return 0;
    for (uint32_t i = 0; i < NP; i++)
        if (s->cur[i] != s->target[i])
            return 0;
    return 1;
}
