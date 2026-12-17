
from flask import Flask, Response, request, jsonify, render_template
import pyrealsense2 as rs
import numpy as np
import serial
import threading
import time
import cv2
import atexit
import math

app = Flask(__name__)

# ==================================================
# CONFIGURATION
# ==================================================

SERIAL_PORT = "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:B5:DA:44-if00"
BAUD_RATE = 115200

WIDTH = 640
HEIGHT = 480
FPS = 30                 # Camera capture rate
STREAM_FPS = 20           # Maximum browser delivery rate

SERVER_WATCHDOG_SECONDS = 0.4
JPEG_QUALITY = 65         # Lower quality reduces Wi-Fi bandwidth

MOTOR_COUNT = 4

# ==================================================
# SHARED STATE
# ==================================================

serial_lock = threading.Lock()
state_lock = threading.Lock()
camera_lock = threading.Lock()

last_command_time = time.monotonic()
last_speeds = [0, 0, 0, 0]

watchdog_tripped = False
shutdown_requested = False

latest_frame = None
latest_frame_id = 0

camera_running = False
camera_error = None

esp32 = None
pipeline = None

# ==================================================
# ESP32 SERIAL CONNECTION
# ==================================================

def initialize_serial():
    global esp32

    try:
        esp32 = serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=0.1,
            write_timeout=0.2
        )

        # Allow ESP32 to reset after USB serial connection
        time.sleep(2)

        print("ESP32 connected:", SERIAL_PORT)
        return True

    except Exception as e:
        print("ESP32 connection error:", e)
        esp32 = None
        return False


def write_serial(message):
    if esp32 is None or not esp32.is_open:
        raise RuntimeError("ESP32 serial connection is unavailable")

    with serial_lock:
        esp32.write(message.encode("ascii"))
        esp32.flush()


# ==================================================
# MOTOR CONTROL
# ==================================================

def send_motors(speeds):
    global last_command_time
    global last_speeds
    global watchdog_tripped

    if len(speeds) != MOTOR_COUNT:
        raise ValueError("Exactly four motor speeds are required")

    validated = []

    for speed in speeds:
        if isinstance(speed, bool):
            raise ValueError("Boolean motor speeds are not allowed")

        if not isinstance(speed, (int, float)):
            raise ValueError("Motor speeds must be numeric")

        if not math.isfinite(speed):
            raise ValueError("Motor speeds must be finite")

        if speed < -100 or speed > 100:
            raise ValueError("Motor speeds must be between -100 and 100")

        validated.append(int(speed))

    message = "M," + ",".join(map(str, validated)) + "\n"

    write_serial(message)

    with state_lock:
        last_command_time = time.monotonic()
        last_speeds = validated[:]
        watchdog_tripped = False


def stop_motors():
    global last_speeds
    global last_command_time
    global watchdog_tripped

    try:
        write_serial("S\n")
    except Exception as e:
        print("Motor stop error:", e)

    with state_lock:
        last_speeds = [0, 0, 0, 0]
        last_command_time = time.monotonic()
        watchdog_tripped = True


# ==================================================
# SERVER WATCHDOG
# ==================================================

def server_watchdog():
    global watchdog_tripped

    print("Server watchdog started")

    while not shutdown_requested:
        time.sleep(0.05)

        should_stop = False

        with state_lock:
            elapsed = time.monotonic() - last_command_time

            if (
                elapsed > SERVER_WATCHDOG_SECONDS
                and not watchdog_tripped
            ):
                watchdog_tripped = True
                should_stop = True

        if should_stop:
            print("WATCHDOG: No commands received. Stopping motors.")

            try:
                write_serial("S\n")
            except Exception as e:
                print("Watchdog serial error:", e)

            with state_lock:
                last_speeds = [0, 0, 0, 0]


# ==================================================
# REALSENSE D435 CAMERA
# ==================================================

def initialize_camera():
    global pipeline
    global camera_running
    global camera_error

    try:
        pipeline = rs.pipeline()
        config = rs.config()

        config.enable_stream(
            rs.stream.color,
            WIDTH,
            HEIGHT,
            rs.format.bgr8,
            FPS
        )

        pipeline.start(config)

        camera_running = True
        camera_error = None

        print("RealSense D435 RGB camera started")
        return True

    except Exception as e:
        camera_running = False
        camera_error = str(e)

        print("RealSense initialization error:", e)
        return False


def camera_worker():
    global latest_frame
    global latest_frame_id
    global camera_running
    global camera_error

    print("Camera worker started")

    while not shutdown_requested and camera_running:

        try:
            frames = pipeline.wait_for_frames(5000)
            color_frame = frames.get_color_frame()

            if not color_frame:
                continue

            frame = np.asanyarray(color_frame.get_data())

            success, jpeg = cv2.imencode(
                ".jpg",
                frame,
                [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
            )

            if success:
                with camera_lock:
                    latest_frame = jpeg.tobytes()
                    latest_frame_id += 1

        except Exception as e:
            if not shutdown_requested:
                camera_error = str(e)
                print("Camera capture error:", e)

            time.sleep(0.1)


def generate_video():
    """
    Send only newly captured frames.
    Each client always picks up the newest frame instead of repeatedly
    transmitting the same frame or deliberately building a frame backlog.
    """
    last_sent_id = -1
    frame_interval = 1.0 / STREAM_FPS

    while not shutdown_requested:
        loop_start = time.monotonic()

        with camera_lock:
            frame = latest_frame
            current_frame_id = latest_frame_id

        if frame is None or current_frame_id == last_sent_id:
            time.sleep(0.005)
            continue

        last_sent_id = current_frame_id

        yield (
            b"--frame\\r\\n"
            b"Content-Type: image/jpeg\\r\\n"
            b"Cache-Control: no-store\\r\\n\\r\\n"
            + frame
            + b"\\r\\n"
        )

        # Cap browser delivery rate; the camera worker keeps capturing
        # independently, so slow clients skip old frames automatically.
        remaining = frame_interval - (time.monotonic() - loop_start)
        if remaining > 0:
            time.sleep(remaining)


# ==================================================
# FLASK ROUTES
# ==================================================

@app.route("/")
def index():
    return render_template("index_v1.html")


@app.route("/video")
def video():
    if not camera_running:
        return jsonify({
            "error": "RealSense camera is not running",
            "details": camera_error
        }), 503

    return Response(
        generate_video(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no"
        }
    )


@app.route("/command", methods=["POST"])
def command():

    try:
        data = request.get_json(silent=True)

        if not isinstance(data, dict):
            return jsonify({
                "success": False,
                "error": "Expected JSON object"
            }), 400

        speeds = data.get("speeds")

        if not isinstance(speeds, list) or len(speeds) != MOTOR_COUNT:
            return jsonify({
                "success": False,
                "error": "Provide exactly four motor speeds"
            }), 400

        send_motors(speeds)

        with state_lock:
            current_speeds = last_speeds[:]

        return jsonify({
            "success": True,
            "speeds": current_speeds
        })

    except ValueError as e:
        return jsonify({
            "success": False,
            "error": str(e)
        }), 400

    except Exception as e:
        print("Command error:", e)

        return jsonify({
            "success": False,
            "error": str(e)
        }), 503


@app.route("/stop", methods=["POST"])
def stop():
    stop_motors()

    return jsonify({
        "success": True,
        "message": "Motors stopped"
    })


@app.route("/status")
def status():

    with state_lock:
        speeds = last_speeds[:]
        elapsed = time.monotonic() - last_command_time

    serial_connected = (
        esp32 is not None and esp32.is_open
    )

    return jsonify({
        "camera_ok": camera_running,
        "camera_error": camera_error,
        "serial_connected": serial_connected,
        "motor_speeds": speeds,
        "watchdog_timeout": SERVER_WATCHDOG_SECONDS,
        "last_command_age": round(elapsed, 3)
    })


# ==================================================
# CLEANUP
# ==================================================

def cleanup():
    global shutdown_requested
    global camera_running

    if shutdown_requested:
        return

    shutdown_requested = True

    print("Shutting down robot server...")

    stop_motors()

    camera_running = False

    if pipeline is not None:
        try:
            pipeline.stop()
            print("RealSense camera stopped")
        except Exception as e:
            print("Camera cleanup error:", e)

    if esp32 is not None:
        try:
            with serial_lock:
                esp32.close()
            print("ESP32 serial connection closed")
        except Exception as e:
            print("Serial cleanup error:", e)


# ==================================================
# START SERVER
# ==================================================

if __name__ == "__main__":

    atexit.register(cleanup)

    initialize_serial()

    initialize_camera()

    threading.Thread(
        target=server_watchdog,
        daemon=True
    ).start()

    if camera_running:
        threading.Thread(
            target=camera_worker,
            daemon=True
        ).start()

    print("----------------------------------")
    print("ROBOT TELEOPERATION SERVER")
    print("----------------------------------")
    print("Dashboard: http://0.0.0.0:5000")
    print("Video:     http://0.0.0.0:5000/video")
    print("Status:    http://0.0.0.0:5000/status")
    print("----------------------------------")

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
