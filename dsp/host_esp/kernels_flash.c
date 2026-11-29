// See kernels_iram.c: the flash (XIP) copy of the calibration kernels.
#define amyx_kernels amyx_kernels_flash
#define amyx_num_kernels amyx_num_kernels_flash
#include "../../../../tools/amyboard-usbif/dsp-host/src/kernels.c"
