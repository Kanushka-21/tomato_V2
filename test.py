"""
Interactive tester for the TomatoSorter ESP32 over Bluetooth SPP.

Pair with the "TomatoSorter" Bluetooth device first -- Windows then exposes
it as a normal COM port, which this script talks to just like a serial port.

Usage:
    pip install pyserial
    python test.py COM7
    python test.py COM5 115200

Then type any of the firmware's commands and press Enter, e.g:
    ang 90 120 19 23
    on 1 2 3
    class3
    noclass
    set gateOnAngle 90
    set speedAdaptive 0
    get motor speed
"""

import sys
import threading

import serial


def reader_thread(ser: serial.Serial) -> None:
    while True:
        line = ser.readline()
        if line:
            print(f"[ESP32] {line.decode(errors='replace').strip()}")


def main() -> None:
    if len(sys.argv) < 2:
        print("Usage: python test.py <COM_PORT> [baud]")
        sys.exit(1)

    port = sys.argv[1]
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    ser = serial.Serial(port, baud, timeout=1)
    print(f"Connected to {port} @ {baud}. Type a command and press Enter (Ctrl+C to quit).")

    threading.Thread(target=reader_thread, args=(ser,), daemon=True).start()

    try:
        while True:
            command = input("> ").strip()
            if not command:
                continue
            ser.write((command + "\n").encode())
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()
