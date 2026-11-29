// dwc2_esp32.h -- native AMYboard firmware override of TinyUSB 0.17's
// portable/synopsys/dwc2/dwc2_esp32.h (micropython/lib/tinyusb). Found first
// on the include path (main/CMakeLists.txt), so the shared usb_dcd_dwc2.c is
// unchanged. Only difference: the USB interrupt can be IRAM-safe
// (AMYX_USB_IRAM=1, ESP_INTR_FLAG_IRAM; the ISR path is placed in IRAM by
// main/linker.lf), and it's pinned to the core that calls tusb_init().
#ifndef _DWC2_ESP32_H_
#define _DWC2_ESP32_H_

#ifdef __cplusplus
 extern "C" {
#endif

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "soc/periph_defs.h"
#include "soc/usb_wrap_struct.h"

#define DWC2_REG_BASE       0x60080000UL
#define DWC2_EP_MAX         6             // USB_OUT_EP_NUM. TODO ESP32Sx only has 5 tx fifo (5 endpoint IN)

static const dwc2_controller_t _dwc2_controller[] = {
  { .reg_base = DWC2_REG_BASE, .irqnum = 0, .ep_count = DWC2_EP_MAX, .ep_fifo_size = 1024 }
};

#ifndef AMYX_USB_IRAM
#define AMYX_USB_IRAM 1
#endif

static intr_handle_t usb_ih;

static void IRAM_ATTR dcd_int_handler_wrap(void* arg) {
  (void)arg;
  dcd_int_handler(0);
}

TU_ATTR_ALWAYS_INLINE static inline void dwc2_dcd_int_enable(uint8_t rhport) {
  (void)rhport;
  esp_intr_alloc(ETS_USB_INTR_SOURCE, ESP_INTR_FLAG_LOWMED | (AMYX_USB_IRAM ? ESP_INTR_FLAG_IRAM : 0),
                 dcd_int_handler_wrap, NULL, &usb_ih);
}

TU_ATTR_ALWAYS_INLINE static inline void dwc2_dcd_int_disable(uint8_t rhport) {
  (void)rhport;
  esp_intr_free(usb_ih);
}

TU_ATTR_ALWAYS_INLINE static inline void dwc2_remote_wakeup_delay(void) {
  vTaskDelay(pdMS_TO_TICKS(1));
}

TU_ATTR_ALWAYS_INLINE static inline void dwc2_phy_init(dwc2_regs_t* dwc2, uint8_t hs_phy_type) {
  (void)dwc2;
  (void)hs_phy_type;
}

TU_ATTR_ALWAYS_INLINE static inline void dwc2_phy_update(dwc2_regs_t* dwc2, uint8_t hs_phy_type) {
  (void)dwc2;
  (void)hs_phy_type;
}

#ifdef __cplusplus
}
#endif

#endif
