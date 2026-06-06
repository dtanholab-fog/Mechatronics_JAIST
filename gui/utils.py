# ------------------------------
# Two-anchor calibration
# ------------------------------
# Anchor A: ví dụ robot thật đang đứng thẳng
# Bạn đo raw từ Arduino, sau đó chỉnh GUI cho đứng thẳng và ghi angle tương ứng.

# RAW_ANCHOR_A = [512, 635, 410, 300]
# ANGLE_ANCHOR_A = [100, 85, 92, 0]

RAW_ANCHOR_A = [728,330,85,788]
ANGLE_ANCHOR_A = [90, 90, 0, 0]

# Anchor B: một pose khác đủ xa anchor A
# Không cần là max/min, chỉ cần khác rõ để tính slope ổn.
RAW_ANCHOR_B = [400, 7, 410, 216]
ANGLE_ANCHOR_B = [0, 0, -90, 180]

# Giới hạn góc thực tế trên GUI
# Ví dụ joint 1 quay được 200 độ
ANGLE_MIN = [-110, 0, -150, 30]
ANGLE_MAX = [108, 180, 23, 180]

# Slider range nên đi theo giới hạn thật
SLIDER_MIN = ANGLE_MIN
SLIDER_MAX = ANGLE_MAX

FILTER_MODE = "lowpass"   # "none", "lowpass", "mean", "median"
FILTER_WINDOW = 10
LOWPASS_ALPHA = 0.2
NUM_INPUTS = 4


GRIPPER_COLOR = "#9B59B6"

# J4 = gripper opening
# map 0..180 deg -> 0..0.02 m
GRIPPER_OPEN_MIN_DEG = 30.0
GRIPPER_OPEN_MAX_DEG = 180.0

GRIPPER_RADIUS_MIN_M = 0.0
GRIPPER_RADIUS_MAX_M = 0.05
