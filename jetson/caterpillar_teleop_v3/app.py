
from __future__ import annotations

import atexit
import math
import threading
import time
from typing import Optional

import cv2
import numpy as np
import pyrealsense2 as rs
import serial
from flask import Flask, Response, jsonify, render_template, request

app = Flask(__name__)

# ---------------- CONFIGURATION ----------------

SERIAL_PORT = (
    "/dev/serial/by-id/"
    "usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:B5:DA:44-if00"
)

BAUD_RATE = 115200

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30

STREAM_FPS = 20
JPEG_QUALITY = 70

SERVER_WATCHDOG_SECONDS = 0.80
MOTOR_COUNT = 4

SERIAL_READ_TIMEOUT = 0.10
SERIAL_WRITE_TIMEOUT = 0.20

# ---------------- SHARED STATE ----------------

serial_lock = threading.Lock()
command_lock = threading.Lock()
state_lock = threading.Lock()
camera_lock = threading.Lock()

esp32: Optional[serial.Serial] = None
pipeline = None

last_command_time = time.monotonic()
last_speeds = [0, 0, 0, 0]

watchdog_tripped = True
shutdown_requested = False
last_client_seq = -1

last_ack = None
last_battery = None
last_serial_rx_time = None
serial_error = None

latest_frame = None
latest_frame_id = 0

camera_running = False
camera_error = None


# ---------------- SERIAL INITIALIZATION ----------------

def initialize_serial():

    global esp32, serial_error

    try:

        esp32 = serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=SERIAL_READ_TIMEOUT,
            write_timeout=SERIAL_WRITE_TIMEOUT
        )

        time.sleep(2)

        esp32.reset_input_buffer()

        serial_error = None

        print("[SERIAL] Connected:", SERIAL_PORT)

        return True

    except Exception as exc:

        esp32 = None
        serial_error = str(exc)

        print("[SERIAL] Connection failed:", exc)

        return False


def write_serial(message):

    device = esp32

    if device is None or not device.is_open:
        raise RuntimeError("ESP32 serial unavailable")

    payload = message.encode("ascii")

    with serial_lock:
        device.write(payload)


# ---------------- SERIAL READER ----------------

def serial_reader():

    global last_ack
    global last_battery
    global last_serial_rx_time
    global serial_error

    print("[SERIAL] Reader started")

    while not shutdown_requested:

        device = esp32

        if device is None or not device.is_open:
            time.sleep(0.2)
            continue

        try:

            raw = device.readline()

            if not raw:
                continue

            line = raw.decode(
                "ascii",
                errors="replace"
            ).strip()

            if not line:
                continue

            now = time.monotonic()

            with state_lock:

                last_serial_rx_time = now

                if line.startswith("ACK,"):
                    last_ack = line

                elif line.startswith("BATT,"):
                    last_battery = line

            if not line.startswith(("ACK,", "BATT,")):
                print("[SERIAL]", line)

        except Exception as exc:

            serial_error = str(exc)

            print("[SERIAL] Reader error:", exc)

            time.sleep(0.2)


# ---------------- MOTOR VALIDATION ----------------

def validate_speeds(raw_speeds):

    if not isinstance(raw_speeds, list):
        raise ValueError("Speeds must be a list")

    if len(raw_speeds) != MOTOR_COUNT:
        raise ValueError("Exactly four motor speeds required")

    result = []

    for value in raw_speeds:

        if isinstance(value, bool):
            raise ValueError("Invalid motor speed")

        if not isinstance(value, (int, float)):
            raise ValueError("Motor speeds must be numeric")

        if not math.isfinite(value):
            raise ValueError("Invalid motor speed")

        if value < -100 or value > 100:
            raise ValueError(
                "Motor speed must be between -100 and 100"
            )

        result.append(round(value))

    return result


def validate_sequence(raw_seq):

    if raw_seq is None:
        return None

    if isinstance(raw_seq, bool):
        raise ValueError("Invalid command sequence")

    if not isinstance(raw_seq, int) or raw_seq < 0:
        raise ValueError("Invalid command sequence")

    return raw_seq


# ---------------- MOTOR COMMANDS ----------------

def send_motors(raw_speeds, raw_seq):

    global last_command_time
    global last_speeds
    global watchdog_tripped
    global last_client_seq

    speeds = validate_speeds(raw_speeds)
    seq = validate_sequence(raw_seq)

    with command_lock:

        if seq is None:
            seq = last_client_seq + 1

        if seq <= last_client_seq:
            raise RuntimeError("stale_command")

        message = "M," + ",".join(
            str(v) for v in speeds
        ) + "\n"

        write_serial(message)

        last_client_seq = seq

        with state_lock:

            last_command_time = time.monotonic()
            last_speeds = speeds[:]
            watchdog_tripped = False

    return speeds


def stop_motors(raw_seq):

    global last_command_time
    global last_speeds
    global watchdog_tripped
    global last_client_seq

    seq = validate_sequence(raw_seq)

    with command_lock:

        if seq is None:
            seq = last_client_seq + 1

        if seq <= last_client_seq:
            raise RuntimeError("stale_command")

        write_serial("M,0,0,0,0\n")

        last_client_seq = seq

        with state_lock:

            last_speeds = [0, 0, 0, 0]
            last_command_time = time.monotonic()
            watchdog_tripped = True


def latch_estop(raw_seq):

    global last_command_time
    global last_speeds
    global watchdog_tripped
    global last_client_seq

    seq = validate_sequence(raw_seq)

    with command_lock:

        if seq is None:
            seq = last_client_seq + 1

        if seq <= last_client_seq:
            raise RuntimeError("stale_command")

        write_serial("E\n")

        last_client_seq = seq

        with state_lock:

            last_speeds = [0, 0, 0, 0]
            last_command_time = time.monotonic()
            watchdog_tripped = True


def reset_estop(raw_seq):

    global last_command_time
    global last_speeds
    global watchdog_tripped
    global last_client_seq

    seq = validate_sequence(raw_seq)

    with command_lock:

        if seq is None:
            seq = last_client_seq + 1

        if seq <= last_client_seq:
            raise RuntimeError("stale_command")

        write_serial("R\n")

        last_client_seq = seq

        with state_lock:

            last_speeds = [0, 0, 0, 0]
            last_command_time = time.monotonic()
            watchdog_tripped = True


# ---------------- AUXILIARY MOTOR COMMANDS ----------------

def send_auxiliary_command(message):

    with command_lock:
        write_serial(message)


# ---------------- SERVER WATCHDOG ----------------

def server_watchdog():

    global watchdog_tripped
    global last_speeds

    print("[WATCHDOG] Started")

    while not shutdown_requested:

        time.sleep(0.05)

        should_stop = False

        with state_lock:

            expired = (
                time.monotonic() - last_command_time
                > SERVER_WATCHDOG_SECONDS
            )

            if expired and not watchdog_tripped:

                watchdog_tripped = True
                should_stop = True

        if should_stop:

            print("[WATCHDOG] Heartbeat lost. Stopping motors.")

            try:

                with command_lock:
                    write_serial("M,0,0,0,0\n")

            except Exception as exc:

                print("[WATCHDOG] Stop failed:", exc)

            with state_lock:
                last_speeds = [0, 0, 0, 0]


# ---------------- REALSENSE CAMERA ----------------

def initialize_camera():

    global pipeline
    global camera_running
    global camera_error

    try:

        pipe = rs.pipeline()
        config = rs.config()

        config.enable_stream(
            rs.stream.color,
            CAMERA_WIDTH,
            CAMERA_HEIGHT,
            rs.format.bgr8,
            CAMERA_FPS
        )

        pipe.start(config)

        pipeline = pipe
        camera_running = True
        camera_error = None

        print("[CAMERA] Started")

        return True

    except Exception as exc:

        camera_running = False
        camera_error = str(exc)

        print("[CAMERA] Initialization failed:", exc)

        return False


def camera_worker():

    global latest_frame
    global latest_frame_id
    global camera_running
    global camera_error

    print("[CAMERA] Worker started")

    while not shutdown_requested and camera_running:

        try:

            frames = pipeline.wait_for_frames(1000)

            color = frames.get_color_frame()

            if not color:
                continue

            bgr = np.asanyarray(color.get_data())

            ok, encoded = cv2.imencode(
                ".jpg",
                bgr,
                [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
            )

            if not ok:
                continue

            with camera_lock:

                latest_frame = encoded.tobytes()
                latest_frame_id += 1

        except Exception as exc:

            if shutdown_requested:
                break

            camera_error = str(exc)
            camera_running = False

            print("[CAMERA] Error:", exc)

            break


def generate_video():

    last_sent_id = -1

    frame_interval = 1.0 / STREAM_FPS

    while not shutdown_requested:

        if not camera_running:
            break

        started = time.monotonic()

        with camera_lock:

            frame = latest_frame
            frame_id = latest_frame_id

        if frame is None or frame_id == last_sent_id:

            time.sleep(0.01)
            continue

        last_sent_id = frame_id

        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n"
            b"Content-Length: "
            + str(len(frame)).encode("ascii")
            + b"\r\n\r\n"
            + frame
            + b"\r\n"
        )

        delay = frame_interval - (
            time.monotonic() - started
        )

        if delay > 0:
            time.sleep(delay)


# ---------------- FLASK ROUTES ----------------

@app.get("/")
def index():

    return render_template("index.html")


@app.get("/video")
def video():

    if not camera_running:

        return jsonify(
            success=False,
            error="Camera unavailable",
            details=camera_error
        ), 503

    return Response(
        generate_video(),
        mimetype="multipart/x-mixed-replace; boundary=frame"
    )


@app.post("/command")
def command():

    try:

        data = request.get_json(silent=True)

        if not isinstance(data, dict):
            return jsonify(
                success=False,
                error="Invalid JSON"
            ), 400

        speeds = send_motors(
            data.get("speeds"),
            data.get("seq")
        )

        return jsonify(
            success=True,
            speeds=speeds
        )

    except ValueError as exc:

        return jsonify(
            success=False,
            error=str(exc)
        ), 400

    except Exception as exc:

        return api_error(exc)


@app.post("/stop")
def stop():

    try:

        data = request.get_json(silent=True) or {}

        stop_motors(data.get("seq"))

        return jsonify(
            success=True,
            message="Motors ramping to stop"
        )

    except ValueError as exc:

        return jsonify(
            success=False,
            error=str(exc)
        ), 400

    except Exception as exc:

        return api_error(exc)


# Conveyor — ESP32 command C
@app.post("/aux/conveyor")
def auxiliary_conveyor():

    try:

        send_auxiliary_command("C\n")

        return jsonify(
            success=True,
            message="Conveyor command sent"
        )

    except Exception as exc:

        return api_error(exc)


# Motor 6 — ESP32 command Z
@app.post("/aux/motor6")
def auxiliary_motor6():

    try:

        send_auxiliary_command("Z\n")

        return jsonify(
            success=True,
            message="Motor 6 command sent"
        )

    except Exception as exc:

        return api_error(exc)


@app.post("/estop")
def estop():

    try:

        data = request.get_json(silent=True) or {}

        latch_estop(data.get("seq"))

        return jsonify(
            success=True,
            message="E-stop latched"
        )

    except ValueError as exc:

        return jsonify(
            success=False,
            error=str(exc)
        ), 400

    except Exception as exc:

        return api_error(exc)


@app.post("/reset-estop")
def reset_estop_route():

    try:

        data = request.get_json(silent=True) or {}

        reset_estop(data.get("seq"))

        return jsonify(
            success=True,
            message="E-stop reset"
        )

    except ValueError as exc:

        return jsonify(
            success=False,
            error=str(exc)
        ), 400

    except Exception as exc:

        return api_error(exc)


def api_error(exc):

    if str(exc) == "stale_command":

        return jsonify(
            success=False,
            error="Older command ignored"
        ), 409

    print("[API ERROR]", exc)

    return jsonify(
        success=False,
        error=str(exc)
    ), 503


@app.get("/status")
def status():

    with state_lock:

        speeds = last_speeds[:]

        age = time.monotonic() - last_command_time

        ack = last_ack
        battery = last_battery

        rx_age = (
            None
            if last_serial_rx_time is None
            else round(time.monotonic() - last_serial_rx_time, 2)
        )

        watchdog_active = watchdog_tripped

    serial_connected = (
        esp32 is not None and esp32.is_open
    )

    return jsonify({

        "serial_connected": serial_connected,
        "serial_error": serial_error,

        "serial_last_ack": ack,
        "serial_last_battery": battery,
        "serial_rx_age": rx_age,

        "camera_available": camera_running,
        "camera_error": camera_error,

        "motor_speeds": speeds,

        "watchdog_timeout": SERVER_WATCHDOG_SECONDS,
        "last_command_age": round(age, 3),
        "watchdog_active": watchdog_active

    })


# ---------------- CLEANUP ----------------

def cleanup():

    global shutdown_requested
    global camera_running

    if shutdown_requested:
        return

    shutdown_requested = True

    print("[SYSTEM] Shutting down")

    try:

        if esp32 is not None and esp32.is_open:

            with command_lock:
                write_serial("M,0,0,0,0\n")
                write_serial("S\n")

    except Exception as exc:

        print("[SYSTEM] Stop failed:", exc)

    camera_running = False

    if pipeline is not None:

        try:
            pipeline.stop()
        except Exception as exc:
            print("[CAMERA] Stop error:", exc)

    if esp32 is not None:

        try:

            with serial_lock:

                if esp32.is_open:
                    esp32.close()

        except Exception as exc:

            print("[SERIAL] Close error:", exc)


# ---------------- START SERVER ----------------

if __name__ == "__main__":

    atexit.register(cleanup)

    serial_ok = initialize_serial()

    camera_ok = initialize_camera()

    if serial_ok:

        threading.Thread(
            target=serial_reader,
            daemon=True
        ).start()

    threading.Thread(
        target=server_watchdog,
        daemon=True
    ).start()

    if camera_ok:

        threading.Thread(
            target=camera_worker,
            daemon=True
        ).start()

    print("CATERPILLAR ROBOT SERVER STARTING")
    print("Dashboard: http://<JETSON-IP>:5000")

    try:

        app.run(
            host="0.0.0.0",
            port=5000,
            threaded=True,
            debug=False,
            use_reloader=False
        )

    finally:

        cleanup()
