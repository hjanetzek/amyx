/* whitebox_mi_reverb.c -- see whitebox_biquad_eq.c */
#define amyx_dsp_plugin_mi_reverb wb_desc_mi_reverb
#include "../../../../tulip/amyboard/dsp/plugins/mi_reverb/mi_reverb.c"
const amyx_dsp_plugin_t *wb_mi_reverb(void) { return &wb_desc_mi_reverb; }
int wb_mi_reverb_settled(const void *mem)
{
    const st_t *s = (const st_t *)mem;
    if (s->moving)
        return 0;
    for (int i = 0; i < NP; i++)
        if (s->cur[i] != s->target[i])
            return 0;
    return 1;
}
