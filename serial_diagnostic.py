import serial
import time

PORT = "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:B5:DA:44-if00"

try:
    esp = serial.Serial(
        PORT,
        115200,
        timeout=1,
        write_timeout=2
    )

    print("Port opened:", esp.is_open)

    time.sleep(2)

    # Read any startup message from the ESP32
    print("ESP32 startup:", esp.read_all())

    commands = [
        b"S\n",
        b"M,0,0,0,0\n",
        b"S\n",
        b"M,0,0,0,0\n",
        b"S\n"
    ]

    for command in commands:
        print("Sending:", command)

        written = esp.write(command)
        print("Bytes written:", written)

        esp.flush()
        print("Write completed")

        time.sleep(0.5)

    esp.close()
    print("Diagnostic completed successfully")

except Exception as e:
    print("SERIAL ERROR:", repr(e))
