
import serial
import time

PORT = "/dev/ttyACM0"
BAUD = 115200

esp32 = None

try:
    esp32 = serial.Serial(PORT, BAUD, timeout=1)
    print("ESP32 connected successfully!")

    time.sleep(2)

    esp32.write(b"S\n")
    esp32.flush()

    print("Stop command sent.")
    print("Listening for ESP32 messages... Press Ctrl+C to exit.")

    while True:
        message = esp32.readline().decode(
            "utf-8", errors="replace"
        ).strip()

        if message:
            print("ESP32:", message)

except KeyboardInterrupt:
    print("\nTest stopped by user.")

except serial.SerialException as e:
    print("Serial error:", e)

finally:
    if esp32 is not None and esp32.is_open:
        try:
            esp32.cancel_read()
            esp32.cancel_write()
            esp32.close()
        except serial.SerialException:
            pass

    print("Serial connection closed.")
