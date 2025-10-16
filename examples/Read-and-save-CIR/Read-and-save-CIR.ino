#include <DW3000_QM33_Arduino.h>
#define DW_CS_PIN       5      // matches table above
#define DW_IRQ_PIN      27
#define DW_RST_PIN      26

#define DW_SPI_HZ_SLOW  2000000UL
#define DW_SPI_HZ_FAST  16000000UL
extern "C" { extern const struct dwt_driver_s dw3000_driver; }

/* ---- RDB-only helpers (match your SDK) ---- */
static inline uint8_t dws_read_rdb_status() {
  return dwt_readrdbstatus();
}

// Clear “events” in both RX buffers using the symbols your SDK actually defines
static inline void dws_clear_rdb_events() {
  uint8_t mask = 0;

  #ifdef DWT_RDB_STATUS_CP_ERR0_BIT_MASK
    mask |= DWT_RDB_STATUS_CP_ERR0_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_CIADONE0_BIT_MASK
    mask |= DWT_RDB_STATUS_CIADONE0_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_RXFR0_BIT_MASK
    mask |= DWT_RDB_STATUS_RXFR0_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_RXFCG0_BIT_MASK
    mask |= DWT_RDB_STATUS_RXFCG0_BIT_MASK;
  #endif

  #ifdef DWT_RDB_STATUS_CP_ERR1_BIT_MASK
    mask |= DWT_RDB_STATUS_CP_ERR1_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_CIADONE1_BIT_MASK
    mask |= DWT_RDB_STATUS_CIADONE1_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_RXFR1_BIT_MASK
    mask |= DWT_RDB_STATUS_RXFR1_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_RXFCG1_BIT_MASK
    mask |= DWT_RDB_STATUS_RXFCG1_BIT_MASK;
  #endif

  dwt_writerdbstatus(mask);
}

static inline uint8_t dws_rx_good_mask() {
  uint8_t m = 0;
  #ifdef DWT_RDB_STATUS_RXFCG0_BIT_MASK
    m |= DWT_RDB_STATUS_RXFCG0_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_RXFCG1_BIT_MASK
    m |= DWT_RDB_STATUS_RXFCG1_BIT_MASK;
  #endif
  return m;
}


// Read N 48-bit (I24,Q24) CIR samples at 'off' into 'buf'
static inline bool dws_read_cir48(uint16_t off, uint16_t n, uint8_t *buf) {
  return dwt_readcir_48b(buf, DWT_ACC_IDX_IP_M, off, n) == DWT_SUCCESS;
}
/* ------------------------------------------ */

void setup() {
  Serial.begin(115200);
  while(!Serial) {}

  // SPI + pins
  dw_port_init();
  dw_port_reset_pulse();

  // Probe & select DW3000 driver
  const struct dwt_driver_s* drivers[] = { &dw3000_driver };
  struct dwt_probe_s probe = {};
  probe.spi = (void*)dw_get_spi_port();
  probe.wakeup_device_with_io = &dw_wakeup_device_with_io;
  probe.driver_list = (struct dwt_driver_s**)drivers;
  probe.dw_driver_num = 1;

  if (dwt_probe(&probe) != DWT_SUCCESS) { Serial.println("Probe failed"); for(;;); }
  if (dwt_initialise(DWT_DW_INIT) != DWT_SUCCESS) { Serial.println("Init failed"); for(;;); }

  // TODO: configure to match your transmitter before enabling RX
  // dwt_config_t cfg = {0};
  // cfg.chan = 5; cfg.prf = DWT_PRF_64M; cfg.txPreambLength = DWT_PLEN_128;
  // cfg.rxPAC = DWT_PAC8; cfg.sfdType = DWT_SFD_STAND;
  // cfg.dataRate = DWT_BR_6M8; cfg.preambleCode = 9;
  // dwt_configure(&cfg);

  dwt_setrxtimeout(0);
  dwt_rxenable(DWT_START_RX_IMMEDIATE);

  Serial.println("# Ready. Will print CIR magnitude^2 for Serial Plotter.");
}

void loop() {
  const uint8_t s = dwt_readrdbstatus();
  const uint8_t RX_GOOD = dws_rx_good_mask();

  if (s & RX_GOOD) {
    dws_clear_rdb_events();
    // ... your CIR read/print logic ...
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  }
    // Read/print first 512 samples, chunked (6 bytes/sample)
    const uint16_t N = 64;
    static uint8_t cir[N * 6];
    static uint32_t idx = 0;

    for (uint16_t off = 0; off < 512; off += N) {
      if (!dws_read_cir48(off, N, cir)) break;

      for (uint16_t k = 0; k < N; k++) {
        uint8_t *p = &cir[k*6];
        int32_t I = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16));
        if (I & 0x00800000) I |= 0xFF000000;  // sign-extend 24->32
        int32_t Q = (int32_t)((uint32_t)p[3] | ((uint32_t)p[4]<<8) | ((uint32_t)p[5]<<16));
        if (Q & 0x00800000) Q |= 0xFF000000;

        uint32_t mag2 = (uint32_t)((int64_t)I*I + (int64_t)Q*Q);
        Serial.print(idx++); Serial.print('\t'); Serial.println((unsigned long)mag2);
      }
      delay(1); // keep USB happy
    }

    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  
}
