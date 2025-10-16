// ===============================================================
// DWS3000 (DW3000) + ESP32 CIR Receiver + Wiring Self-Test
// Board: ESP32 Dev Module (ESP32 Arduino core)
// Tools -> PSRAM: Disabled
// Serial Monitor/Plotter: 115200 baud
// ===============================================================

// ---------- Pin map for ESP32 VSPI (adjust if needed) ----------
#define DW_CS_PIN        5        // DWS3000 CS  -> ESP32 GPIO5
#define DW_IRQ_PIN       27       // DWS3000 IRQ -> ESP32 GPIO27 (interrupt-capable)
#define DW_RSTN_PIN      26       // DWS3000 RSTn-> ESP32 GPIO26 (ACTIVE-LOW)
// Provide legacy alias used inside the port (if any)
#ifndef DW_RST_PIN
#define DW_RST_PIN       DW_RSTN_PIN
#endif

// SPI speeds for the port vtable
#define DW_SPI_HZ_SLOW   2000000UL
#define DW_SPI_HZ_FAST   16000000UL
// ---------------------------------------------------------------

#include <DW3000_QM33_Arduino.h>
extern "C" { extern const struct dwt_driver_s dw3000_driver; }

#ifndef DWT_PHRMODE_EXT
  #define DWT_PHRMODE_EXT DWT_PHRMODE_STD
#endif

// ------------- RDB helpers (match DW3000 SDK) ------------------
static inline uint8_t rdb_status() { return dwt_readrdbstatus(); }

static inline uint8_t rx_good_mask() {
  uint8_t m = 0;
  #ifdef DWT_RDB_STATUS_RXFCG0_BIT_MASK
    m |= DWT_RDB_STATUS_RXFCG0_BIT_MASK;
  #endif
  #ifdef DWT_RDB_STATUS_RXFCG1_BIT_MASK
    m |= DWT_RDB_STATUS_RXFCG1_BIT_MASK;
  #endif
  return m;
}

static inline void clear_rdb_events() {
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
  if (mask) dwt_writerdbstatus(mask);
}

// Read N 48-bit (I24,Q24) CIR samples starting at 'off'
static inline bool read_cir48(uint16_t off, uint16_t n, uint8_t *buf) {
  return dwt_readcir_48b(buf, DWT_ACC_IDX_IP_M, off, n) == DWT_SUCCESS;
}
// ---------------------------------------------------------------

// --- Optional: prove RSTn (active-low) behaves correctly -------
void test_rstn_active_low() {
  Serial.println("[RSTn test] Asserting LOW...");
  pinMode(DW_RSTN_PIN, OUTPUT);
  digitalWrite(DW_RSTN_PIN, LOW);    // assert reset
  deca_usleep(1000);                 // ~1 ms in reset

  uint32_t id_low = dwt_readdevid();
  Serial.printf("  devid while LOW:  0x%08lX\n", (unsigned long)id_low);

  Serial.println("[RSTn test] Releasing HIGH...");
  digitalWrite(DW_RSTN_PIN, HIGH);   // deassert reset
  deca_usleep(5000);                 // wait for DW3000 to boot

  uint32_t id_high = dwt_readdevid();
  Serial.printf("  devid after HIGH: 0x%08lX\n", (unsigned long)id_high);

  bool ok_low  = (id_low == 0x00000000UL) || (id_low == 0xFFFFFFFFUL);
  bool ok_high = (id_high != 0x00000000UL) && (id_high != 0xFFFFFFFFUL);

  if (ok_low && ok_high) Serial.println("[OK] RSTn wiring is correct (active-low).");
  else {
    Serial.println("[FAIL] RSTn behaviour unexpected:");
    if (!ok_low)  Serial.println("  • While LOW, device still responded → RSTn not pulling low.");
    if (!ok_high) Serial.println("  • After HIGH, device ID invalid → line stuck low or not released.");
  }
}
// ---------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  while(!Serial) {}
  Serial.setDebugOutput(true);
  delay(100);

  Serial.println("\n=== DW3000 ESP32 CIR Receiver ===");
  Serial.printf("Pins: CS=%d IRQ=%d RSTn=%d (VSPI SCK=18 MISO=19 MOSI=23)\n",
                DW_CS_PIN, DW_IRQ_PIN, DW_RSTN_PIN);

  // 1) Basic port init and reset pulse
  dw_port_init();          // sets SPI + pins (uses DW_* defines above)
  dw_port_reset_pulse();   // LOW then HIGH on RSTn

  // 2) Probe/select DW3000 driver via SPI vtable
  const struct dwt_driver_s* drivers[] = { &dw3000_driver };
  struct dwt_probe_s probe = {};
  probe.spi = (void*)dw_get_spi_port();
  probe.wakeup_device_with_io = &dw_wakeup_device_with_io;
  probe.driver_list = (struct dwt_driver_s**)drivers;
  probe.dw_driver_num = 1;

  if (dwt_probe(&probe) != DWT_SUCCESS) {
    Serial.println("[FAIL] Probe failed (check CS/SCK/MOSI/MISO and power).");
    for(;;);
  }
  Serial.println("[OK] Probe");

  if (dwt_initialise(DWT_DW_INIT) != DWT_SUCCESS) {
    Serial.println("[FAIL] dwt_initialise() failed (check RSTn/power).");
    for(;;);
  }
  Serial.println("[OK] Initialise");

  uint32_t devid = dwt_readdevid();
  Serial.printf("Device ID: 0x%08lX\n", (unsigned long)devid);

  // Optional: confirm RSTn behaviour
  test_rstn_active_low();

  // 3) Configure DW3000 RX (MUST match your transmitter settings)
  dwt_config_t cfg = {0};
  cfg.chan            = 5;                        // 6.5 GHz
  cfg.txPreambLength  = DWT_PLEN_128;             // preamble length (TX)
  cfg.rxPAC           = DWT_PAC8;                 // PAC (RX)
  cfg.txCode          = 9;                        // preamble code (TX)
  cfg.rxCode          = 9;                        // preamble code (RX)
  cfg.sfdType         = (dwt_sfd_type_e)DWT_SFD_LEN8; // standard 8-symbol SFD
  cfg.dataRate        = DWT_BR_6M8;               // 6.8 Mbps
  cfg.phrMode         = DWT_PHRMODE_EXT;          // or DWT_PHRMODE_STD if needed
  cfg.sfdTO           = (129 + 8 - 8);            // SFD timeout for PLEN=128
  dwt_configure(&cfg);

  // 4) Start continuous RX
  dwt_setrxtimeout(0);
  dwt_rxenable(DWT_START_RX_IMMEDIATE);

  Serial.println("# Ready. Open Serial Plotter @115200. "
                 "Will print 'idx\\tmag2' for CIR samples after each RX frame.");
}

void loop() {
  const uint8_t RX_GOOD = rx_good_mask();
  if (!RX_GOOD) return;

  const uint8_t s = rdb_status();
  if (!(s & RX_GOOD)) return;  // no new good frame

  // Clear status flags first
  clear_rdb_events();

  // Stream first 512 samples in blocks of 64 (6 bytes/sample: I24,Q24)
  const uint16_t N = 64;
  static uint8_t  cir[N * 6];
  static uint32_t idx = 0;

  for (uint16_t off = 0; off < 512; off += N) {
    if (!read_cir48(off, N, cir)) break;

    for (uint16_t k = 0; k < N; k++) {
      uint8_t *p = &cir[k*6];
      int32_t I = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16));
      if (I & 0x00800000) I |= 0xFF000000;  // sign-extend 24->32
      int32_t Q = (int32_t)((uint32_t)p[3] | ((uint32_t)p[4] << 8) | ((uint32_t)p[5] << 16));
      if (Q & 0x00800000) Q |= 0xFF000000;

      uint32_t mag2 = (uint32_t)((int64_t)I * I + (int64_t)Q * Q);
      Serial.print(idx++);
      Serial.print('\t');
      Serial.println((unsigned long)mag2);
    }
    delay(1); // keep USB happy
  }

  // Re-arm RX for the next frame AFTER reading CIR
  dwt_rxenable(DWT_START_RX_IMMEDIATE);
}
