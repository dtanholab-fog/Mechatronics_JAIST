import cv2
import numpy as np
from collections import deque

# =========================
# Camera
# =========================
cap = cv2.VideoCapture(0)

if not cap.isOpened():
    raise Exception("Cannot open camera")

# =========================
# HSV range for green object
# =========================
lower_green = np.array([62, 203, 26])
upper_green = np.array([90, 255, 178])

# =========================
# Detection parameters
# =========================
MIN_AREA = 100
MAX_AREA = 50000

MIN_RADIUS = 20
MAX_RADIUS = 500

ROI_PADDING = 10

# Hough parameters
HOUGH_DP = 1.2
HOUGH_MIN_DIST = 30
HOUGH_PARAM1 = 100
HOUGH_PARAM2 = 12

# =========================
# Radius filter
# =========================
RADIUS_BUFFER_SIZE = 10

# Weight lớn hơn cho giá trị mới hơn
# Ví dụ với 10 frame: [1,2,3,...,10]
radius_history = deque(maxlen=RADIUS_BUFFER_SIZE)

# =========================
# Center stability filter
# =========================
CENTER_CHANGE_THRESHOLD = 40      # pixel. Lớn hơn ngưỡng này thì coi là tâm mới
CENTER_CONFIRM_FRAMES = 15        # cần 15 frame liên tiếp mới đổi tâm thật

stable_center = None              # tâm đang được sử dụng để vẽ
candidate_center = None           # tâm mới đang được kiểm tra
candidate_count = 0               # số frame liên tiếp xác nhận tâm mới

# =========================
# Kernel for noise removal
# =========================
kernel = np.ones((5, 5), np.uint8)


def weighted_radius_filter(new_radius):
    """
    Filter radius using weighted moving average.
    Newer values have larger weights.
    """
    radius_history.append(float(new_radius))

    values = np.array(radius_history, dtype=float)
    weights = np.arange(1, len(values) + 1, dtype=float)

    filtered_radius = np.sum(values * weights) / np.sum(weights)

    return int(round(filtered_radius))


def distance(p1, p2):
    """
    Euclidean distance between two 2D points.
    """
    p1 = np.array(p1, dtype=float)
    p2 = np.array(p2, dtype=float)
    return np.linalg.norm(p1 - p2)


def update_stable_center(new_center):
    """
    Only update to a far new center if it appears for CENTER_CONFIRM_FRAMES frames.

    Logic:
    - If no stable center exists, accept immediately.
    - If new center is near stable center, accept/update immediately.
    - If new center is far from stable center, treat it as candidate.
    - Candidate must remain consistent for several frames before replacing stable center.
    """
    global stable_center
    global candidate_center
    global candidate_count

    if stable_center is None:
        stable_center = new_center
        candidate_center = None
        candidate_count = 0
        return stable_center

    dist_to_stable = distance(new_center, stable_center)

    # Case 1: still around the old center
    if dist_to_stable <= CENTER_CHANGE_THRESHOLD:
        stable_center = new_center
        candidate_center = None
        candidate_count = 0
        return stable_center

    # Case 2: far from stable center, possible new object/noise
    if candidate_center is None:
        candidate_center = new_center
        candidate_count = 1
        return stable_center

    dist_to_candidate = distance(new_center, candidate_center)

    # Candidate remains consistent
    if dist_to_candidate <= CENTER_CHANGE_THRESHOLD:
        candidate_count += 1

        # update candidate slowly to follow its cluster
        candidate_center = (
            int(round(0.7 * candidate_center[0] + 0.3 * new_center[0])),
            int(round(0.7 * candidate_center[1] + 0.3 * new_center[1])),
        )

    # A different far center appears, reset candidate
    else:
        candidate_center = new_center
        candidate_count = 1

    # Only accept new center after enough consecutive frames
    if candidate_count >= CENTER_CONFIRM_FRAMES:
        stable_center = candidate_center
        candidate_center = None
        candidate_count = 0

    return stable_center


while True:
    ret, frame = cap.read()

    if not ret:
        print("Cannot read frame")
        break

    # =========================
    # Convert BGR -> HSV
    # =========================
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # =========================
    # Create mask
    # =========================
    mask = cv2.inRange(hsv, lower_green, upper_green)

    # =========================
    # Remove noise
    # =========================
    mask = cv2.erode(mask, kernel, iterations=1)
    mask = cv2.dilate(mask, kernel, iterations=2)

    # Smooth mask for Hough circle
    mask_blur = cv2.medianBlur(mask, 5)

    # =========================
    # Find contours from mask
    # =========================
    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    detected = False

    raw_center = None
    raw_radius = None
    raw_area = None

    for cnt in contours:
        area = cv2.contourArea(cnt)

        # Condition 1: contour area must be valid
        if area < MIN_AREA or area > MAX_AREA:
            continue

        x, y, w, h = cv2.boundingRect(cnt)

        # Add padding around ROI
        x1 = max(x - ROI_PADDING, 0)
        y1 = max(y - ROI_PADDING, 0)
        x2 = min(x + w + ROI_PADDING, frame.shape[1])
        y2 = min(y + h + ROI_PADDING, frame.shape[0])

        roi_mask = mask_blur[y1:y2, x1:x2]

        # =========================
        # Hough circle on mask ROI
        # =========================
        circles = cv2.HoughCircles(
            roi_mask,
            cv2.HOUGH_GRADIENT,
            dp=HOUGH_DP,
            minDist=HOUGH_MIN_DIST,
            param1=HOUGH_PARAM1,
            param2=HOUGH_PARAM2,
            minRadius=MIN_RADIUS,
            maxRadius=MAX_RADIUS
        )

        if circles is None:
            continue

        circles = np.round(circles[0, :]).astype("int")

        for cx_roi, cy_roi, r in circles:
            cx = cx_roi + x1
            cy = cy_roi + y1

            # Condition 2: circle center should be inside contour
            inside = cv2.pointPolygonTest(cnt, (float(cx), float(cy)), False)

            if inside < 0:
                continue

            # Valid raw detection
            detected = True
            raw_center = (cx, cy)
            raw_radius = r
            raw_area = area

            break

        if detected:
            break

    # =========================
    # Apply filters and draw
    # =========================
    if detected:
        # 1. Filter radius
        filtered_r = weighted_radius_filter(raw_radius)

        # 2. Stabilize center
        stable_cx, stable_cy = update_stable_center(raw_center)

        # 3. Draw stable rectangle from stable center and filtered radius
        cv2.rectangle(
            frame,
            (stable_cx - filtered_r, stable_cy - filtered_r),
            (stable_cx + filtered_r, stable_cy + filtered_r),
            (0, 255, 0),
            2
        )

        # Draw raw center for debugging
        cv2.circle(
            frame,
            raw_center,
            3,
            (0, 0, 255),
            -1
        )

        # Draw stable center
        cv2.circle(
            frame,
            (stable_cx, stable_cy),
            4,
            (255, 0, 0),
            -1
        )

        cv2.putText(
            frame,
            f"Area:{int(raw_area)} Rraw:{raw_radius} Rf:{filtered_r}",
            (20, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )

        cv2.putText(
            frame,
            f"Candidate count:{candidate_count}",
            (20, 55),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2
        )

    # =========================
    # Show windows
    # =========================
    cv2.imshow("Original", frame)
    cv2.imshow("HSV", hsv)
    cv2.imshow("Mask Blur for Hough", mask_blur)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()