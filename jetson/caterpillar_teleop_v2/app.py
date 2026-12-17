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

# ---------------------------------------------------------------------------
# CONFIGURATION
# ---------------------------------------------------------------------------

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

# Keep this shorter than the ESP32 firmware's 300 ms watchdog.
SERVER_WATCHDOG_SECONDS = 0.25
MOTOR_COUNT = 4

# ---------------------------------------------------------------------------
# SHARED STATE / LOCKS
# ---------------------------------------------------------------------------

serial_lock = threading.Lock()
state_lock = threading.Lock()
camera_lock = threading.Lock()

esp32: Optional[serial.Serial] = None
pipeline = None

last_command_time = time.monotonic()
last_speeds = [0, 0, 0, 0]
watchdog_tripped = True
shutdown_requested = False

latest_frame: Optional[bytes] = None
latest_frame_id = 0
camera_running = False
camera_error: Optional[str] = None


# ---------------------------------------------------------------------------
# SERIAL / MOTOR CONTROL
# ---------------------------------------------------------------------------

def initialize_serial() -> bool:
    global esp32

    try:
        esp32 = serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=0.1,
            write_timeout=0.2,
        )
        # Opening native USB serial may reset the ESP32.
        time.sleep(2.0)
        print(f"[SERIAL] Connected: {SERIAL_PORT}")
        return True
    except Exception as exc:
        esp32 = None
        print(f"[SERIAL] Connection failed: {exc}")
        return False


def write_serial(message: str) -> None:
    device = esp32
    if device is None or not device.is_open:
        raise RuntimeError("ESP32 serial connection is unavailable")

    payload = message.encode("ascii")
    with serial_lock:
        device.write(payload)
        device.flush()


def validate_speeds(raw_speeds) -> list[int]:
    if not isinstance(raw_speeds, list) or len(raw_speeds) != MOTOR_COUNT:
        raise ValueError("Provide exactly four motor speeds")

    result = []
    for value in raw_speeds:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("Motor speeds must be numeric")
        if not math.isfinite(value):
            raise ValueError("Motor speeds must be finite")
        if value < -100 or value > 100:
            raise ValueError("Motor speeds must be between -100 and 100")
        result.append(round(value))
    return result


def send_motors(raw_speeds) -> list[int]:
    global last_command_time, last_speeds, watchdog_tripped

    speeds = validate_speeds(raw_speeds)
    message = "M," + ",".join(str(v) for v in speeds) + "\n"
    write_serial(message)

    with state_lock:
        last_command_time = time.monotonic()
        last_speeds = speeds[:]
        watchdog_tripped = False

    return speeds


def stop_motors() -> None:
    global last_command_time, last_speeds, watchdog_tripped

    # S is the firmware's immediate software stop command.
    write_serial("S\n")

    with state_lock:
        last_speeds = [0, 0, 0, 0]
        last_command_time = time.monotonic()
        watchdog_tripped = True


def latch_estop() -> None:
    global last_command_time, last_speeds, watchdog_tripped

    # Supported by the supplied ESP32 firmware: E = latched software E-stop.
    write_serial("E\n")

    with state_lock:
        last_speeds = [0, 0, 0, 0]
        last_command_time = time.monotonic()
        watchdog_tripped = True


def reset_estop() -> None:
    global last_command_time, last_speeds, watchdog_tripped

    # Supported by the supplied ESP32 firmware: R = clear E-stop latch.
    write_serial("R\n")

    with state_lock:
        last_speeds = [0, 0, 0, 0]
        last_command_time = time.monotonic()
        watchdog_tripped = True


def server_watchdog() -> None:
    global watchdog_tripped, last_speeds

    print("[WATCHDOG] Server watchdog started")
    while not shutdown_requested:
        time.sleep(0.04)
        should_stop = False

        with state_lock:
            expired = time.monotonic() - last_command_time > SERVER_WATCHDOG_SECONDS
            if expired and not watchdog_tripped:
                watchdog_tripped = True
                should_stop = True

        if should_stop:
            print("[WATCHDOG] Command stream expired; stopping motors")
            try:
                write_serial("S\n")
            except Exception as exc:
                print(f"[WATCHDOG] Stop transmission failed: {exc}")
            with state_lock:
                last_speeds = [0, 0, 0, 0]


# ---------------------------------------------------------------------------
# INTEL REALSENSE D435 CAMERA
# ---------------------------------------------------------------------------

def initialize_camera() -> bool:
    global pipeline, camera_running, camera_error

    try:
        pipe = rs.pipeline()
        config = rs.config()
        config.enable_stream(
            rs.stream.color,
            CAMERA_WIDTH,
            CAMERA_HEIGHT,
            rs.format.bgr8,
            CAMERA_FPS,
        )
        pipe.start(config)

        pipeline = pipe
        camera_running = True
        camera_error = None
        print(
            f"[CAMERA] RealSense color stream started "
            f"({CAMERA_WIDTH}x{CAMERA_HEIGHT} @ {CAMERA_FPS} FPS)"
        )
        return True
    except Exception as exc:
        camera_running = False
        camera_error = str(exc)
        print(f"[CAMERA] Initialization failed: {exc}")
        return False


def camera_worker() -> None:
    global latest_frame, latest_frame_id, camera_running, camera_error

    print("[CAMERA] Capture worker started")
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
                [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY],
            )
            if not ok:
                continue

            # Publish only the newest JPEG; clients never build up a frame queue.
            with camera_lock:
                latest_frame = encoded.tobytes()
                latest_frame_id += 1

        except Exception as exc:
            if shutdown_requested:
                break
            camera_error = str(exc)
            camera_running = False
            print(f"[CAMERA] Capture stopped after error: {exc}")
            break


def generate_video():
    last_sent_id = -1
    frame_interval = 1.0 / STREAM_FPS

    while not shutdown_requested:
        # End the response if capture fails so the browser can reconnect.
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

        # IMPORTANT: these are real CRLF bytes, required by MJPEG multipart.
        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n"
            b"Content-Length: " + str(len(frame)).encode("ascii") + b"\r\n"
            b"Cache-Control: no-store\r\n"
            b"\r\n" + frame + b"\r\n"
        )

        delay = frame_interval - (time.monotonic() - started)
        if delay > 0:
            time.sleep(delay)


# ---------------------------------------------------------------------------
# HTTP API
# ---------------------------------------------------------------------------

@app.get("/")
def index():
    return render_template("index.html")


@app.get("/video")
def video():
    if not camera_running:
        return jsonify({
            "success": False,
            "error": "RealSense camera is not running",
            "details": camera_error,
        }), 503

    return Response(
        generate_video(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no",
            "Connection": "keep-alive",
        },
    )


@app.post("/command")
def command():
    try:
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            return jsonify(success=False, error="Expected a JSON object"), 400

        speeds = send_motors(data.get("speeds"))
        return jsonify(success=True, speeds=speeds)
    except ValueError as exc:
        return jsonify(success=False, error=str(exc)), 400
    except Exception as exc:
        print(f"[API] Motor command failed: {exc}")
        return jsonify(success=False, error=str(exc)), 503


@app.post("/stop")
def stop():
    try:
        stop_motors()
        return jsonify(success=True, message="Motors stopped")
    except Exception as exc:
        print(f"[API] Stop failed: {exc}")
        return jsonify(success=False, error=str(exc)), 503


@app.post("/estop")
def estop():
    try:
        latch_estop()
        return jsonify(success=True, message="Software E-stop latched")
    except Exception as exc:
        print(f"[API] E-stop failed: {exc}")
        return jsonify(success=False, error=str(exc)), 503


@app.post("/reset-estop")
def reset_estop_route():
    try:
        reset_estop()
        return jsonify(success=True, message="Software E-stop reset; movement still requires a new key press")
    except Exception as exc:
        print(f"[API] E-stop reset failed: {exc}")
        return jsonify(success=False, error=str(exc)), 503


@app.get("/status")
def status():
    with state_lock:
        speeds = last_speeds[:]
        age = time.monotonic() - last_command_time
        watchdog_active = watchdog_tripped

    serial_connected = esp32 is not None and esp32.is_open

    # camera_available is the key expected by the dashboard.
    # camera_ok is also returned for compatibility with older pages.
    return jsonify({
        "serial_connected": serial_connected,
        "camera_available": camera_running,
        "camera_ok": camera_running,
        "camera_error": camera_error,
        "motor_speeds": speeds,
        "watchdog_timeout": SERVER_WATCHDOG_SECONDS,
        "last_command_age": round(age, 3),
        "watchdog_active": watchdog_active,
    })


# ---------------------------------------------------------------------------
# CLEAN SHUTDOWN
# ---------------------------------------------------------------------------

def cleanup() -> None:
    global shutdown_requested, camera_running

    if shutdown_requested:
        return

    shutdown_requested = True
    print("[SYSTEM] Shutting down; requesting motor stop")

    try:
        if esp32 is not None and esp32.is_open:
            stop_motors()
    except Exception as exc:
        print(f"[SYSTEM] Could not send shutdown stop: {exc}")

    camera_running = False

    if pipeline is not None:
        try:
            pipeline.stop()
            print("[CAMERA] Pipeline stopped")
        except Exception as exc:
            print(f"[CAMERA] Stop error: {exc}")

    if esp32 is not None:
        try:
            with serial_lock:
                if esp32.is_open:
                    esp32.close()
            print("[SERIAL] Port closed")
        except Exception as exc:
            print(f"[SERIAL] Close error: {exc}")


# ---------------------------------------------------------------------------
# STARTUP
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    atexit.register(cleanup)

    initialize_serial()
    camera_ok = initialize_camera()

    threading.Thread(target=server_watchdog, name="server-watchdog", daemon=True).start()

    if camera_ok:
        threading.Thread(target=camera_worker, name="realsense-capture", daemon=True).start()

    print("=" * 54)
    print("CATERPILLAR ROBOT TELEOPERATION")
    print("Dashboard: http://<host-ip>:5000")
    print("Video:     http://<host-ip>:5000/video")
    print("=" * 54)

    try:
        app.run(
            host="0.0.0.0",
            port=5000,
            threaded=True,
            debug=False,
            use_reloader=False,
        )
    finally:
        cleanup()
