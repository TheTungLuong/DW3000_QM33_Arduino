DW3000_CIR_ArduinoUno
======================

What this is
------------
A **minimal** Arduino UNO sketch that reads a small block of **Channel Impulse Response (CIR)** samples from a Qorvo **DWS3000 / DWM3000EVB** (DW3110/DW3000) and streams them over Serial as CSV. A tiny Python helper saves the stream into a text file.

Why minimal?
------------
The official DW3xxx driver is far too large for an ATmega328P (UNO). This sketch avoids the full stack and only performs the essential SPI reads:
- sanity‐check **DEV_ID** (reg file `0x00`)
- dump **Accumulator CIR memory** (reg file `0x15`) with per‐byte subaddressing

Pins (Arduino UNO defaults)
---------------------------
- CS    = D10  
- IRQ   = D2 (INT0, falling edge)  
- RSTn  = D7  
- SPI   = Hardware SPI (D11/D12/D13)

Edit these at the top of `DW3000_CIR_ArduinoUno.ino` if your board is wired differently.

Build & Run
-----------
1) Open `DW3000_CIR_ArduinoUno.ino` in Arduino IDE. Select **Arduino/Genuino UNO**, 115200 baud.  
2) Upload the sketch. Open Serial Monitor at **115200**. You should see `#DEV_ID=...` and `#READY`.  
3) Connect another UWB transmitter (to ensure the accumulator has fresh data).  
4) Send a single character: `g`  
   The sketch prints CSV lines:  
   ` i,<index>,<I>,<Q>` (128 rows by default)  
5) On your PC, save to file using the helper:  
   ```bash
   python3 tools/cir_logger.py --port /dev/ttyACM0 --baud 115200 --out cir_capture.txt
   ```

Tuning
------
- Number of complex samples: edit `#define CIR_SAMPLES` (default 128).  
- Starting sample offset: edit `#define CIR_OFFSET` (default 0).  
- If your SPI mode differs, adjust `SPI_MODE0` in the sketch.  
- If your IRQ polarity differs, change `attachInterrupt(..., FALLING)` or pull-ups.

Limitations & Tips
------------------
- This does **not** configure the radio; it only *reads* from the accumulator window. Read immediately after an RX event for meaningful data. The sketch optionally waits up to 200 ms for an IRQ pulse before dumping.
- On DW3xxx parts, field notes indicate the **first byte** of accumulator reads over SPI is a **dummy**. The sketch's `dw_read_accumulator_block()` discards it.
- Each complex sample is treated as **I32, Q32** (8 bytes per tap), little-endian per value. This matches Qorvo PC tooling docs.
- UNO RAM is only 2 KB — the sketch **streams** samples one-by-one to avoid buffering large arrays.

References (helpful when you need more)
---------------------------------------
- DW3000 User Manual: Accumulator **CIR memory at register file 0x15**; SPI transaction formats.  
- Qorvo forum notes: *first byte dummy* on CIR read, read after RX is complete, `dwt_readaccdata()` semantics.
- DW3000 Datasheet: SPI interface, per-byte sub-addressing.

Generated
---------
2025-10-16T06:02:24.302116Z
