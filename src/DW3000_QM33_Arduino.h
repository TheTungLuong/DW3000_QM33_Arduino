#pragma once

// Qorvo C API
extern "C" {
  #include "qorvo/deca_device_api.h"
  #include "qorvo/deca_interface.h"
  #include "qorvo/deca_types.h"
}

// Arduino port glue (pins, SPI vtable, wake/reset helpers)
#include "port/port_arduino.h"

