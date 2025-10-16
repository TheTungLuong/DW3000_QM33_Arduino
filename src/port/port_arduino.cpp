#include "port/port_arduino.h"

extern "C" {
  #include "qorvo/deca_interface.h"  // for decaIrqStatus_t prototype
}

// ---- Qorvo platform hooks (C linkage) ----
extern "C" void deca_sleep(unsigned int ms) {
  delay(ms);
}

extern "C" void deca_usleep(uint32_t us) {
  // Arduino’s delayMicroseconds is fine up to large values; it yields as needed on ESP32
  if (us) delayMicroseconds(us);
}

// Simple critical section using global interrupt disable/enable.
// The SDK calls these around short register updates; this is sufficient on Arduino.
extern "C" decaIrqStatus_t decamutexon(void) {
  noInterrupts();
  return 0;               // we’re not tracking prior state; SDK doesn’t require it here
}

extern "C" void decamutexoff(decaIrqStatus_t /*s*/) {
  interrupts();
}
// -------------------------------------------


static uint32_t g_spi_hz = DW_SPI_HZ_SLOW;
static SPISettings g_settings(DW_SPI_HZ_SLOW, MSBFIRST, SPI_MODE0);

static inline void cs_low()  { digitalWrite(DW_CS_PIN, LOW);  }
static inline void cs_high() { digitalWrite(DW_CS_PIN, HIGH); }

void dw_port_init() {
  pinMode(DW_CS_PIN, OUTPUT); cs_high();
  pinMode(DW_RST_PIN, OUTPUT); digitalWrite(DW_RST_PIN, HIGH);
  pinMode(DW_IRQ_PIN, INPUT);
  SPI.begin();
}

void dw_port_reset_pulse() {
  digitalWrite(DW_RST_PIN, LOW);  delay(2);
  digitalWrite(DW_RST_PIN, HIGH); delay(2);
}

// Wake by IO toggle (simple CS pulse as allowed by the SDK docs)
void dw_wakeup_device_with_io() {
  cs_low();  delayMicroseconds(600);  // >500us is typical for DW3xxx wake by IO
  cs_high(); delay(5);                 // settle
}

// --- dwt_spi_s functions (the vtable the driver will use) ---
static int32_t arduino_readfromspi(uint16_t headerLength, /*const*/ uint8_t *headerBuffer,
                                   uint16_t readLength, uint8_t *readBuffer)
{
  SPI.beginTransaction(g_settings);
  cs_low();
  for (uint16_t i = 0; i < headerLength; i++) {
    (void)SPI.transfer(headerBuffer[i]); // clock out header
  }
  for (uint16_t i = 0; i < readLength; i++) {
    readBuffer[i] = SPI.transfer(0x00);  // read data
  }
  cs_high();
  SPI.endTransaction();
  return 0; // DWT_SUCCESS
}

static int32_t arduino_writetospi(uint16_t headerLength, const uint8_t *headerBuffer,
                                  uint16_t bodyLength,   const uint8_t *bodyBuffer)
{
  SPI.beginTransaction(g_settings);
  cs_low();
  for (uint16_t i = 0; i < headerLength; i++) {
    (void)SPI.transfer(headerBuffer[i]);
  }
  for (uint16_t i = 0; i < bodyLength; i++) {
    (void)SPI.transfer(bodyBuffer[i]);
  }
  cs_high();
  SPI.endTransaction();
  return 0; // DWT_SUCCESS
}

// Same as write, then send CRC8 at end (driver passes crc8 in)
static int32_t arduino_writetospiwithcrc(uint16_t headerLength, const uint8_t *headerBuffer,
                                         uint16_t bodyLength,   const uint8_t *bodyBuffer,
                                         uint8_t crc8)
{
  SPI.beginTransaction(g_settings);
  cs_low();
  for (uint16_t i = 0; i < headerLength; i++) (void)SPI.transfer(headerBuffer[i]);
  for (uint16_t i = 0; i < bodyLength;   i++) (void)SPI.transfer(bodyBuffer[i]);
  (void)SPI.transfer(crc8);
  cs_high();
  SPI.endTransaction();
  return 0; // DWT_SUCCESS
}

static void arduino_setslowrate(void) {
  g_spi_hz = DW_SPI_HZ_SLOW;
  g_settings = SPISettings(g_spi_hz, MSBFIRST, SPI_MODE0);
}
static void arduino_setfastrate(void) {
  g_spi_hz = DW_SPI_HZ_FAST;
  g_settings = SPISettings(g_spi_hz, MSBFIRST, SPI_MODE0);
}

// The actual vtable instance the driver will use
static struct dwt_spi_s g_dw_spi = {
  /* .readfromspi      = */ arduino_readfromspi,
  /* .writetospi       = */ arduino_writetospi,
  /* .writetospiwithcrc= */ arduino_writetospiwithcrc,
  /* .setslowrate      = */ arduino_setslowrate,
  /* .setfastrate      = */ arduino_setfastrate
};

struct dwt_spi_s* dw_get_spi_port() { return &g_dw_spi; }
