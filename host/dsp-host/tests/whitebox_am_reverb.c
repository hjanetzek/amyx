/* whitebox_am_reverb.c -- see whitebox_biquad_eq.c */
#define amyx_dsp_plugin_am_reverb wb_desc_am_reverb
#include "../../../../tulip/amyboard/dsp/plugins/am_reverb/am_reverb.c"
const amyx_dsp_plugin_t *wb_am_reverb(void) { return &wb_desc_am_reverb; }
int wb_am_reverb_settled(const void *mem)
{
    const st_t *s = (const st_t *)mem;
    if (s->moving)
        return 0;
    for (int i = 0; i < NP; i++)
        if (s->cur[i] != s->target[i])
            return 0;
    return 1;
}
