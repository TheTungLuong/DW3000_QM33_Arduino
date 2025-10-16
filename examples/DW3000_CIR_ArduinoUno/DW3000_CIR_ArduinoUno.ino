/* 
  DW3000_CIR_ArduinoUno.ino
  Purpose: Minimal, AVR-optimized sketch for Arduino UNO + Qorvo DWS3000/DWM3000EVB 
  to dump a small window of Channel Impulse Response (CIR) samples over Serial.
  
  Notes & constraints (read carefully):
  - This sketch is intentionally tiny to fit ATmega328P (32 KB flash / 2 KB RAM).
  - It does NOT implement the full DW3xxx driver. It only does enough SPI transactions
    to (a) reset / sanity check the chip ID, and (b) read a block from the Accumulator
    CIR memory (Register file 0x15).
  - You must ensure the DW3000 is receiving frames (another UWB transmitter nearby).
    Dumping CIR immediately after a valid RX gives meaningful data.
  - On DW3xxx parts, reading the accumulator often requires discarding the first byte
    of each SPI read transaction. We implement a special read for ACC_MEM that drops
    the first returned byte.
  - UNO pin map assumes DWM3000EVB (a.k.a. DWS3000 shield):
      * CS (SS)  : D10
      * IRQ      : D2  (external interrupt 0)
      * RSTn     : D7
      * SPI SCK  : D13
      * SPI MISO : D12
      * SPI MOSI : D11
    If your shield/board uses different pins, change the #defines below.
  - SPI clock kept conservative (4 MHz) for signal integrity on UNO.
  - Data format printed: "i,<index>,<I>,<Q>" per complex sample, CSV.
  - Start a capture by sending 'g' over serial. By default reads 128 complex samples from offset 0.
  - Use the provided "tools/cir_logger.py" to save to text on your PC.
*/

#include <Arduino.h>
#include <SPI.h>

// -------------------- Pin mapping --------------------
static const uint8_t PIN_SS   = 10; // SPI chip-select for DW3000
static const uint8_t PIN_IRQ  = 2;  // DW3000 IRQ (connects to UNO INT0)
static const uint8_t PIN_RST  = 7;  // DW3000 RSTn (active-low)

// -------------------- Constants --------------------
static const uint32_t BAUD = 115200;

// DW3000 register file IDs (5-bit IDs).
// DEV_ID at 0x00 (read 4 bytes).
// ACCUMULATOR (CIR) memory at 0x15.
static const uint8_t REG_DEV_ID   = 0x00;
static const uint8_t REG_ACC_MEM  = 0x15;

// How many complex samples to read per 'g' command:
#ifndef CIR_SAMPLES
#define CIR_SAMPLES 128
#endif

// Where to start reading (complex sample index):
#ifndef CIR_OFFSET
#define CIR_OFFSET 0
#endif

// SPI speed (UNO max 8MHz). Use 4MHz for robustness.
static const uint32_t SPI_HZ = 4000000;

// -------------------- Utilities --------------------
static inline void cs_select()   { digitalWrite(PIN_SS, LOW);  }
static inline void cs_deselect() { digitalWrite(PIN_SS, HIGH); }

// Build DW3000-compatible SPI header (DW1000-style) for READ/WRITE with optional subaddress.
// This follows the widely used format: 
//   First header byte: [bit7 RW][bit6 sub][bits5..0 reg_id]
//   If sub=1, second byte: [bit7 ext][bits6..0 subaddr low 7b]
//   If ext=1, third byte: full subaddr high byte (8 bits)
// Here we support up to 15-bit subaddress (per docs).
// Returns header length in *hdr_len.
static void build_spi_header(uint8_t reg_id, uint16_t subaddr, bool has_sub, bool is_read,
                             uint8_t* hdr, uint8_t* hdr_len)
{
  uint8_t i = 0;
  uint8_t first = (is_read ? 0x80 : 0x00);
  if (has_sub) first |= 0x40;               // sub-addressing present
  first |= (reg_id & 0x1F);                 // 5-bit register id
  hdr[i++] = first;

  if (has_sub) {
    // Use "extended subaddress" if subaddr > 0x7F
    bool ext = (subaddr > 0x7F);
    uint8_t second = (ext ? 0x80 : 0x00) | (uint8_t)(subaddr & 0x7F);
    hdr[i++] = second;
    if (ext) {
      // supply the high bits in a third header byte
      hdr[i++] = (uint8_t)(subaddr >> 7);
    }
  }
  *hdr_len = i;
}

// Generic read into buf. DOES NOT discard the first data byte.
// Use for normal registers (e.g., DEV_ID).
static void dw_read(uint8_t reg_id, uint16_t subaddr, bool has_sub, uint8_t* buf, uint16_t len)
{
  uint8_t hdr[3]; uint8_t hlen = 0;
  build_spi_header(reg_id, subaddr, has_sub, /*is_read=*/true, hdr, &hlen);

  cs_select();
  for (uint8_t i = 0; i < hlen; ++i) { SPI.transfer(hdr[i]); }
  for (uint16_t i = 0; i < len; ++i) { buf[i] = SPI.transfer(0x00); }
  cs_deselect();
}

// Special accumulator reader that discards the first returned byte as advised by multiple field notes.
// It performs one SPI transaction per block, reading (len+1) bytes and dropping the first.
static void dw_read_accumulator_block(uint16_t byte_offset, uint8_t* buf, uint16_t len)
{
  // Subaddress is the byte offset within ACC_MEM block
  uint8_t hdr[3]; uint8_t hlen = 0;
  build_spi_header(REG_ACC_MEM, byte_offset, /*has_sub=*/true, /*is_read=*/true, hdr, &hlen);

  cs_select();
  for (uint8_t i = 0; i < hlen; ++i) { SPI.transfer(hdr[i]); }
  // Dummy + data
  (void)SPI.transfer(0x00); // discard first returned byte
  for (uint16_t i = 0; i < len; ++i) { buf[i] = SPI.transfer(0x00); }
  cs_deselect();
}

// Read DevID (4 bytes) into out32 (little-endian on wire per datasheet: lowest-addressed byte first).
static uint32_t dw_read_devid()
{
  uint8_t b[4];
  dw_read(REG_DEV_ID, 0, false, b, 4);
  // assemble little-endian
  return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

// Toggle RSTn (active-low). Keep low for a little, then high, then delay for crystal to start.
static void dw_hard_reset()
{
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, LOW);
  delay(5);
  digitalWrite(PIN_RST, HIGH);
  delay(5);
}

// Minimal init: SPI, pins, basic sanity check.
static void dw_minimal_init()
{
  pinMode(PIN_SS, OUTPUT);
  cs_deselect();

  pinMode(PIN_IRQ, INPUT_PULLUP); // IRQ usually active-low; confirm on your board

  // SPI: MODE0 is typical; confirm with your module's OTP/SPIMODE.
  SPI.begin();
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));

  dw_hard_reset();       // hard reset
  delay(10);             // allow DW3000 clocks to settle
}

// Convert 8 bytes [I0 I1 I2 I3 Q0 Q1 Q2 Q3] (little-endian per value) to int32_t I/Q
static void parse_iq(const uint8_t* b, int32_t* I, int32_t* Q)
{
  int32_t i = (int32_t)((uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24));
  int32_t q = (int32_t)((uint32_t)b[4] | ((uint32_t)b[5] << 8) | ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 24));
  *I = i; *Q = q;
}

// Read N complex samples starting at complex sample offset (each complex sample is 8 bytes: I32,Q32)
// To conserve RAM, we stream one sample at a time.
static void read_cir_stream(uint16_t complex_offset, uint16_t n_complex)
{
  // Each complex sample is 8 bytes, so the byte offset is complex_offset*8
  uint32_t byte_off = (uint32_t)complex_offset * 8u;

  Serial.println(F("#CIR_BEGIN,index,I,Q"));
  uint8_t b[8];
  int32_t I, Q;

  for (uint16_t k = 0; k < n_complex; ++k)
  {
    uint32_t this_off = byte_off + (uint32_t)k * 8u;
    dw_read_accumulator_block((uint16_t)this_off, b, 8);
    parse_iq(b, &I, &Q);
    // CSV line: i,<index>,<I>,<Q>
    Serial.print(F("i,"));
    Serial.print((unsigned long)(complex_offset + k));
    Serial.print(F(","));
    Serial.print(I);
    Serial.print(F(","));
    Serial.println(Q);
  }
  Serial.println(F("#CIR_END"));
}

volatile bool rx_irq_seen = false;
void irq_isr() {
  rx_irq_seen = true;
}

void setup()
{
  // Serial first
  Serial.begin(BAUD);
  while (!Serial) { ; }

  // Bring DW3000 up
  dw_minimal_init();

  // Try to read DevID (for sanity check)
  uint32_t id = dw_read_devid();
  Serial.print(F("#DEV_ID=0x"));
  // print hex without malloc
  for (int i = 7; i >= 0; --i) {
    uint8_t nib = (id >> (i*4)) & 0xF;
    Serial.print((char)(nib < 10 ? ('0'+nib) : ('A'+nib-10)));
  }
  Serial.println();

  // IRQ handler (optional). If wired, we'll see pulses on packet events.
  attachInterrupt(digitalPinToInterrupt(PIN_IRQ), irq_isr, FALLING);

  Serial.println(F("#READY send 'g' to dump CIR"));
}

void loop()
{
  if (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'g') {
      // Optional: wait for an IRQ pulse indicating RX event (timeout after ~200ms)
      uint32_t t0 = millis();
      rx_irq_seen = false;
      while (!rx_irq_seen && (millis() - t0) < 200) {
        // spin
      }
      // Dump a small window
      read_cir_stream(CIR_OFFSET, CIR_SAMPLES);
      Serial.println(F("#DONE"));
    }
  }
}
