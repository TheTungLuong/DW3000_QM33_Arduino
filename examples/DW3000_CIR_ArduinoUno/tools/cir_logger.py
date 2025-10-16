# tools/cir_logger.py
"""
Simple serial logger to save CIR lines from Arduino UNO to a text file.
Usage:
  python3 cir_logger.py --port /dev/ttyACM0 --baud 115200 --out cir_capture.txt

It sends 'g' to the UNO to trigger a capture, then writes the CSV lines between
#CIR_BEGIN and #CIR_END (inclusive) into the output file.
"""
import argparse, sys, time
import serial

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="Serial port (e.g. COM3 or /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="cir_capture.txt")
    args = ap.parse_args()

    with serial.Serial(args.port, args.baud, timeout=1) as ser, open(args.out, "w") as f:
        # Give Arduino time to reset on open
        time.sleep(2.0)
        # Flush any old lines
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        # Ask Arduino to capture
        ser.write(b"g")
        ser.flush()

        started = False
        print("Waiting for #CIR_BEGIN ...")
        t0 = time.time()
        while True:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not line:
                if time.time() - t0 > 5:
                    print("Timeout waiting for data. Exiting.")
                    return 1
                continue
            print(line)
            if line.startswith("#CIR_BEGIN"):
                started = True
            if started:
                f.write(line + "\n")
            if line.startswith("#CIR_END"):
                print(f"Saved CIR to {args.out}")
                break
        return 0

if __name__ == "__main__":
    raise SystemExit(main())
