/* logue_probe.c -- build-time host probe of a logue unit (linked with the unit's unprefixed
 * host objects, the logue runtime and logue_adapter.c). Prints what logue_gen.py needs: the
 * header, the module, the sample rate the unit accepts (44100, else 48000 = forced), its SDRAM
 * need and which optional callbacks it defines. SPDX-License-Identifier: MIT */
#include <stdio.h>
#include <string.h>

#include "logue_adapter.h"

#define W __attribute__((weak))
extern const unit_header_t unit_header W;
int8_t unit_init(const unit_runtime_desc_t *) W;
void unit_teardown(void) W;
void unit_reset(void) W;
void unit_resume(void) W;
void unit_render(const float *, float *, uint32_t) W;
const char *unit_get_param_str_value(uint8_t, int32_t) W;
void unit_set_param_value(uint8_t, int32_t) W;
void unit_set_tempo(uint32_t) W;
void unit_note_on(uint8_t, uint8_t) W;
void unit_note_off(uint8_t) W;
void unit_gate_on(uint8_t) W;
void unit_gate_off(void) W;
void unit_all_note_off(void) W;

static void jstr(const char *s)
{
    putchar('"');
    for (; *s; s++)
        if (*s == '"' || *s == '\\') printf("\\%c", *s);
        else if ((unsigned char)*s >= 32) putchar(*s);
    putchar('"');
}

int main(void)
{
    if (!&unit_header || !unit_init || !unit_render) {
        fprintf(stderr, "logue_probe: no unit_header/unit_init/unit_render\n");
        return 2;
    }
    amyx_logue_unit_t u;
    memset(&u, 0, sizeof u);
    u.header = &unit_header;
    u.init = unit_init;
    u.teardown = unit_teardown;
    u.module = unit_header.target & UNIT_TARGET_MODULE_MASK;
    u.in_ch = 2;
    u.out_ch = u.module == k_unit_module_osc ? 1 : 2;
    uint32_t bytes = 0, sr = 44100;
    int e = amyx_logue_probe(&u, 44100, &bytes);
    if (e == k_unit_err_samplerate) {
        sr = 48000;
        e = amyx_logue_probe(&u, 48000, &bytes);
    }
    if (e != k_unit_err_none) {
        fprintf(stderr, "logue_probe: unit_init() = %d\n", e);
        return 3;
    }
    if (sr == 44100) {   /* a 48 kHz host runs it at 48000: the SDRAM need is the larger one */
        uint32_t b48 = 0;
        if (amyx_logue_probe(&u, 48000, &b48) == k_unit_err_none && b48 > bytes)
            bytes = b48;
    }
    unsigned np = unit_header.num_params < AMYX_LOGUE_MAX_PARAMS ? unit_header.num_params : AMYX_LOGUE_MAX_PARAMS;
    printf("{\"name\": ");
    jstr(unit_header.name);
    printf(", \"target\": %u, \"module\": %u, \"api\": %u, \"version\": %u, \"dev_id\": %u, \"unit_id\": %u,",
           (unsigned)unit_header.target, (unsigned)u.module, (unsigned)unit_header.api, (unsigned)unit_header.version,
           (unsigned)unit_header.dev_id, (unsigned)unit_header.unit_id);
    printf(" \"in_ch\": %u, \"out_ch\": %u, \"run_sr\": %u, \"forced_48k\": %d, \"sdram\": %u,", (unsigned)u.in_ch,
           (unsigned)u.out_ch, (unsigned)sr, sr == 48000, (unsigned)bytes);
    printf(" \"callbacks\": [");
    const char *cb[] = {"teardown", "reset", "resume", "get_param_str_value", "set_param_value", "set_tempo", "note_on",
                        "note_off", "gate_on", "gate_off", "all_note_off"};
    const void *fp[] = {(void *)unit_teardown, (void *)unit_reset, (void *)unit_resume, (void *)unit_get_param_str_value,
                        (void *)unit_set_param_value, (void *)unit_set_tempo, (void *)unit_note_on, (void *)unit_note_off,
                        (void *)unit_gate_on, (void *)unit_gate_off, (void *)unit_all_note_off};
    int first = 1;
    for (unsigned i = 0; i < sizeof cb / sizeof cb[0]; i++)
        if (fp[i]) {
            printf("%s\"%s\"", first ? "" : ", ", cb[i]);
            first = 0;
        }
    printf("], \"params\": [");
    for (unsigned i = 0; i < np; i++) {
        const unit_param_t *p = &unit_header.params[i];
        printf("%s{\"name\": ", i ? ", " : "");
        jstr(p->name);
        printf(", \"min\": %d, \"max\": %d, \"init\": %d, \"type\": %u, \"frac\": %u, \"frac_mode\": %u}", p->min, p->max,
               p->init, (unsigned)p->type, (unsigned)p->frac, (unsigned)p->frac_mode);
    }
    printf("]}\n");
    return 0;
}
