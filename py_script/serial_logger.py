"""Save all output from the ESP32 on COM3 to a timestamped text file."""

from datetime import datetime
from pathlib import Path

import serial


PORT = "COM3"
BAUD_RATE = 115200
LOG_DIRECTORY = Path(__file__).resolve().parent / "serial_logs"


def main() -> None:
    LOG_DIRECTORY.mkdir(exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = LOG_DIRECTORY / f"serial_{PORT}_{timestamp}.txt"

    try:
        with serial.Serial(PORT, BAUD_RATE, timeout=0.5) as device:
            print(f"Reading {PORT} at {BAUD_RATE} baud.")
            print(f"Saving serial output to: {log_path}")
            print("Press Ctrl+C to stop.")                             

            with log_path.open("w", encoding="utf-8", errors="replace", newline="") as log_file:
                while True:
                    data = device.readline()
                    if data:
                        text = data.decode("utf-8", errors="replace")
                        print(text, end="", flush=True)
                        log_file.write(text)
                        log_file.flush()
    except KeyboardInterrupt:
        print(f"\nStopped. Log saved to: {log_path}")
    except serial.SerialException as error:
        print(f"Could not open/read {PORT}: {error}")
        print("Check that the ESP32 is connected and no other program is using the port.")


if __name__ == "__main__":
    main()