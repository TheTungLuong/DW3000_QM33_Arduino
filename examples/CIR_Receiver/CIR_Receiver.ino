// Minimal CIR dumper for DW3000 on ESP32/Arduino
#include <Arduino.h>
#include <SPI.h>
#include <DW3000_QM33_Arduino.h>   // <-- one header to rule them all

// Qorvo driver headers from src/qorvo/
extern "C" {
  #include "qorvo/deca_device_api.h"
  #include "qorvo/deca_types.h"
}

static const uint8_t CHAN = 5;  // 6.5 GHz; use 9 for 8.0 GHz
// Configure other PHY params to match your TX (preamble length, PRF, SFD, data rate).
// See your SDK example ex_02k_simple_rx_cir for working values.

static void irq_handler() {
  // If you use interrupt-driven RX, call the driver's ISR hook here.
  // Otherwise, skip and poll status in loop().
}

void setup() {
  Serial.begin(115200);
  while(!Serial) {}

  dw_port_init();
  dw_spi_begin();
  dw_port_reset_pulse();

  // Init DW3000 (driver call names follow Qorvo API; check deca_device_api.h)
  if (dwt_initialise(DWT_DW_INIT) != DWT_SUCCESS) {
    Serial.println("DW init failed"); for(;;);
  }

  // Basic RX config — copy values from ex_02k_simple_rx_cir in your SDK.
  dwt_config_t cfg = {0};
  cfg.chan = CHAN;
  // cfg.txPreambLength = DWT_PLEN_128;  // example
  // cfg.rxPAC = DWT_PAC8;               // example
  // cfg.prf = DWT_PRF_64M;              // example (DW3000 maps to 62.4 MHz)
  // cfg.dataRate = DWT_BR_6M8;          // example
  // cfg.sfdType  = DWT_SFD_STAND;       // example
  // cfg.phrMode = DWT_PHRMODE_STD;      // example
  // cfg.preambleCode = 9;               // must match transmitter
  dwt_configure(&cfg);

  dwt_setrxtimeout(0); // no timeout (continuous)
  dwt_rxenable(DWT_START_RX_IMMEDIATE);

  Serial.println("# Ready. Printing CIR magnitude per sample.");
  Serial.println("# Format: idx magnitude (Serial Plotter friendly)");
}

void loop() {
  // Poll RX status (or drive with IRQ). API names may vary slightly; consult your header.
  // Typical flow: wait for RX good frame, then pull diagnostics/CIR.

  uint32_t status = dwt_read32bitreg(SYS_STATUS_ID); // DW3000 status reg id
  if (status & SYS_STATUS_RXFCG_BIT_MASK) {          // good frame received
    // Clear flag
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

    // 1) OPTIONAL: read diagnostics (FP index etc.) to know CIR window
    // dwt_rxdiag_t diag; dwt_readdiagnostics(&diag);

    // 2) Read ACC_MEM (CIR) in chunks. ACC_MEM register file = 0x15, 12,288 bytes.
    const uint32_t ACC_LEN = 12288; // bytes
    const uint16_t CHUNK   = 256;   // keep RAM low
    uint8_t buf[CHUNK];

    for (uint32_t off = 0, idx = 0; off < ACC_LEN; off += CHUNK) {
      uint16_t n = (off + CHUNK <= ACC_LEN) ? CHUNK : (ACC_LEN - off);
      // Driver helper to read from device: (reg, subaddr, len, buffer)
      dwt_readfromdevice(0x15, off, n, buf);   // 0x15 = ACC_MEM per DW3000 UM

      // ACC_MEM is interleaved I/Q 16-bit signed: [I0_lo,I0_hi,Q0_lo,Q0_hi,...]
      for (uint16_t i = 0; i + 3 < n; i += 4) {
        int16_t I = (int16_t)((uint16_t)buf[i] | ((uint16_t)buf[i+1] << 8));
        int16_t Q = (int16_t)((uint16_t)buf[i+2] | ((uint16_t)buf[i+3] << 8));
        // Simple magnitude; avoid sqrt to keep it fast
        uint32_t mag2 = (uint32_t)I*I + (uint32_t)Q*Q;
        // Print index and "magnitude" (you can log I and Q separately if you prefer)
        Serial.print(idx++);
        Serial.print('\t');
        Serial.println((unsigned long)mag2);
      }
      // Give USB a breath on slow hosts
      delay(1);
    }

    // Re-arm RX
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  }
}

