// lv2gen_main.cpp -- amyx-lv2gen: the LV2 TTL generator on its own (4h), linked against the core
// DSP library only (no RtAudio/RtMidi/ALSA/libamyx): `amyx-lv2gen --out DIR [PLUGIN...]`.
// Same output as `amyx-dsp lv2`.
// SPDX-License-Identifier: MIT
#include "lv2gen.hpp"

#include <cstdio>
#include <cstring>
#include <exception>
#include <string>
#include <vector>

int main(int argc, char **argv)
{
    std::string out;
    std::vector<std::string> names;
    bool cv_params = true;
    for (int i = 1; i < argc; i++) {
        if ((!strcmp(argv[i], "--out") || !strcmp(argv[i], "-o")) && i + 1 < argc)
            out = argv[++i];
        else if (!strcmp(argv[i], "--cv-params"))
            cv_params = true;
        else if (!strcmp(argv[i], "--no-cv-params"))
            cv_params = false;
        else if (!strcmp(argv[i], "-p") && i + 1 < argc)
            names.push_back(argv[++i]);
        else if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
            printf("usage: amyx-lv2gen --out DIR [--cv-params|--no-cv-params] [PLUGIN...]   (default: every registry plugin, --cv-params)\n");
            return 0;
        } else
            names.push_back(argv[i]);
    }
    try {
        return amyx_dsp::cmd_lv2(names, out, cv_params);
    } catch (const std::exception &e) {
        fprintf(stderr, "amyx-lv2gen: %s\n", e.what());
        return 1;
    }
}
