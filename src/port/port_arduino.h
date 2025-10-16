#pragma once
#include <Arduino.h>
#include <SPI.h>
extern "C" {
  #include "qorvo/deca_interface.h"  // for struct dwt_spi_s, dwt_probe_s
}

#ifndef DW_CS_PIN
  #define DW_CS_PIN 10
#endif
#ifndef DW_IRQ_PIN
  #define DW_IRQ_PIN 2
#endif
#ifndef DW_RST_PIN
  #define DW_RST_PIN 9
#endif

// Reasonable defaults; driver will call setslowrate/setfastrate
#ifndef DW_SPI_HZ_SLOW
  #define DW_SPI_HZ_SLOW 2000000UL
#endif
#ifndef DW_SPI_HZ_FAST
  #define DW_SPI_HZ_FAST 16000000UL
#endif

void dw_port_init();            // sets pin modes
void dw_port_reset_pulse();     // toggles RSTn
void dw_wakeup_device_with_io();// CS wake pulse per probe->wakeup_device_with_io()
void dw_port_attach_irq(void (*handler)());
void dw_port_detach_irq();

// Return the vtable pointer the driver expects
struct dwt_spi_s* dw_get_spi_port();
