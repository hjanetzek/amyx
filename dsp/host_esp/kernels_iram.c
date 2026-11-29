// The host agent's calibration kernels (tools/amyboard-usbif/dsp-host/src/kernels.c,
// read-only here), compiled a second time under other names so one copy runs
// from IRAM (this one, linker.lf) and one from flash (kernels_flash.c).
#define amyx_kernels amyx_kernels_iram
#define amyx_num_kernels amyx_num_kernels_iram
#include "../../../../tools/amyboard-usbif/dsp-host/src/kernels.c"
