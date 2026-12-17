
import pyrealsense2 as rs
import numpy as np
import cv2

# ==========================================
# CONFIGURATION
# ==========================================

WIDTH = 640
HEIGHT = 480
FPS = 30

# Maximum distance from camera for hole detection
MAX_CRATER_DISTANCE_MM = 600

# Minimum depth difference to classify a depression
CRATER_DEPTH_MM = 30

# Minimum connected region size in pixels
MIN_CRATER_AREA = 1000

# Valid camera measurement range
MIN_DISTANCE_MM = 150
MAX_DISTANCE_MM = 2000

# Ground estimation ROI
ROI_X1 = 80
ROI_Y1 = 60
ROI_X2 = 560
ROI_Y2 = 420

# Reject unusually thin or elongated regions
MIN_ASPECT_RATIO = 0.4
MAX_ASPECT_RATIO = 2.5

# Morphological filtering
KERNEL_SIZE = 5


# ==========================================
# START REALSENSE CAMERA
# ==========================================

pipeline = rs.pipeline()
config = rs.config()

config.enable_stream(
    rs.stream.depth,
    WIDTH,
    HEIGHT,
    rs.format.z16,
    FPS
)

profile = pipeline.start(config)

depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()

print("RealSense D435 started")
print("Depth scale:", depth_scale)
print("Maximum crater distance:", MAX_CRATER_DISTANCE_MM, "mm")
print("Minimum crater area:", MIN_CRATER_AREA, "pixels")


# ==========================================
# ESTIMATE GROUND DISTANCE
# ==========================================

def estimate_ground_depth(depth_mm):

    roi = depth_mm[
        ROI_Y1:ROI_Y2,
        ROI_X1:ROI_X2
    ]

    valid = roi[
        (roi >= MIN_DISTANCE_MM) &
        (roi <= MAX_DISTANCE_MM)
    ]

    if len(valid) == 0:
        return None

    # Histogram-based dominant ground distance
    hist, bins = np.histogram(
        valid,
        bins=np.arange(
            MIN_DISTANCE_MM,
            MAX_DISTANCE_MM + 5,
            5
        )
    )

    index = np.argmax(hist)

    ground_depth = (
        bins[index] + bins[index + 1]
    ) / 2.0

    return ground_depth


# ==========================================
# DETECT CRATER REGIONS
# ==========================================

def detect_craters(depth_mm, ground_depth):

    # Valid depth pixels within the detection range
    valid_mask = (
        (depth_mm >= MIN_DISTANCE_MM) &
        (depth_mm <= MAX_DISTANCE_MM) &
        (depth_mm <= MAX_CRATER_DISTANCE_MM)
    )

    # Calculate difference from ground distance
    difference = (
        depth_mm.astype(np.float32) - ground_depth
    )

    # Hole pixels are farther from the camera
    crater_mask = (
        (difference > CRATER_DEPTH_MM) &
        valid_mask
    ).astype(np.uint8) * 255

    # Restrict detection to ROI
    roi_mask = np.zeros_like(crater_mask)

    roi_mask[
        ROI_Y1:ROI_Y2,
        ROI_X1:ROI_X2
    ] = 255

    crater_mask = cv2.bitwise_and(
        crater_mask,
        roi_mask
    )

    # Morphological filtering
    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE,
        (KERNEL_SIZE, KERNEL_SIZE)
    )

    crater_mask = cv2.morphologyEx(
        crater_mask,
        cv2.MORPH_OPEN,
        kernel
    )

    crater_mask = cv2.morphologyEx(
        crater_mask,
        cv2.MORPH_CLOSE,
        kernel
    )

    return crater_mask


# ==========================================
# MAIN LOOP
# ==========================================

try:

    while True:

        frames = pipeline.wait_for_frames()

        depth_frame = frames.get_depth_frame()

        if not depth_frame:
            continue

        # Get raw depth image
        depth_raw = np.asanyarray(
            depth_frame.get_data()
        )

        # Convert depth into millimetres
        depth_mm = (
            depth_raw.astype(np.float32)
            * depth_scale
            * 1000.0
        )

        # Estimate ground distance
        ground_depth = estimate_ground_depth(
            depth_mm
        )

        if ground_depth is None:
            continue

        # Detect crater candidates
        crater_mask = detect_craters(
            depth_mm,
            ground_depth
        )

        # Connected component detection
        count, labels, stats, centroids = (
            cv2.connectedComponentsWithStats(
                crater_mask,
                connectivity=8
            )
        )

        # Create depth visualization
        depth_display = cv2.convertScaleAbs(
            depth_raw,
            alpha=0.05
        )

        depth_colormap = cv2.applyColorMap(
            depth_display,
            cv2.COLORMAP_JET
        )

        # Draw detection ROI
        cv2.rectangle(
            depth_colormap,
            (ROI_X1, ROI_Y1),
            (ROI_X2, ROI_Y2),
            (255, 255, 255),
            2
        )

        crater_count = 0

        # ==================================
        # PROCESS EACH DETECTED REGION
        # ==================================

        for i in range(1, count):

            x, y, w, h, area = stats[i]

            # Minimum area filtering
            if area < MIN_CRATER_AREA:
                continue

            # Aspect ratio filtering
            aspect_ratio = w / float(h)

            if (
                aspect_ratio < MIN_ASPECT_RATIO or
                aspect_ratio > MAX_ASPECT_RATIO
            ):
                continue

            # Get component pixels
            component_mask = (labels == i)

            component_depths = depth_mm[
                component_mask
            ]

            # Keep only valid component depths
            valid_depths = component_depths[
                (component_depths >= MIN_DISTANCE_MM) &
                (component_depths <= MAX_CRATER_DISTANCE_MM)
            ]

            if len(valid_depths) == 0:
                continue

            # Estimate depth of detected region
            crater_bottom = np.median(valid_depths)

            estimated_depth = (
                crater_bottom - ground_depth
            )

            crater_count += 1

            # Component centre
            cx, cy = centroids[i]

            # Draw bounding box
            cv2.rectangle(
                depth_colormap,
                (x, y),
                (x + w, y + h),
                (0, 0, 255),
                2
            )

            # Draw centre
            cv2.circle(
                depth_colormap,
                (int(cx), int(cy)),
                4,
                (0, 255, 0),
                -1
            )

            # Display hole information
            cv2.putText(
                depth_colormap,
                f"HOLE: {estimated_depth:.0f} mm",
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 255),
                2
            )

            # Display pixel area
            cv2.putText(
                depth_colormap,
                f"Area: {area} px",
                (x, y + h + 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1
            )

        # ==================================
        # DISPLAY INFORMATION
        # ==================================

        cv2.putText(
            depth_colormap,
            f"Ground: {ground_depth:.0f} mm",
            (15, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2
        )

        cv2.putText(
            depth_colormap,
            f"Crater candidates: {crater_count}",
            (15, 55),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2
        )

        cv2.putText(
            depth_colormap,
            f"Max distance: {MAX_CRATER_DISTANCE_MM} mm",
            (15, 85),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2
        )

        # Show windows
        cv2.imshow(
            "D435 Crater Detection",
            depth_colormap
        )

        cv2.imshow(
            "Crater Binary Mask",
            crater_mask
        )

        # Press Q to exit
        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break

finally:

    pipeline.stop()
    cv2.destroyAllWindows()

