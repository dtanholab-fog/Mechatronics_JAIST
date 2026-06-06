from collections import deque
import time
import threading
import numpy as np
from utils import *


try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False
    print("[INFO] pyserial not found. Running in simulation mode.")


SERIAL_PORT = "COM7"
BAUDRATE = 115200

# FILTER_MODE = "lowpass"   # "none", "lowpass", "mean", "median"
# FILTER_WINDOW = 5
# LOWPASS_ALPHA = 0.25
# NUM_INPUTS = 4

# RAW_ANCHOR_A = [512, 635, 410, 300]
# ANGLE_ANCHOR_A = [100, 85, 92, 0]

# # Anchor B: một pose khác đủ xa anchor A
# # Không cần là max/min, chỉ cần khác rõ để tính slope ổn.
# RAW_ANCHOR_B = [760, 510, 545, 700]
# ANGLE_ANCHOR_B = [180, 115, 142, 80]

# # Giới hạn góc thực tế trên GUI
# # Ví dụ joint 1 quay được 200 độ
# ANGLE_MIN = [0, 0, 0, 0]
# ANGLE_MAX = [200, 180, 180, 90]

# # Slider range nên đi theo giới hạn thật
# SLIDER_MIN = ANGLE_MIN
# SLIDER_MAX = ANGLE_MAX

def raw_to_angles_two_anchor(raw_values):
    """
    Convert filtered raw values to GUI angles using two-anchor calibration.

    Formula:
        angle = angle_a + (raw - raw_a) * (angle_b - angle_a) / (raw_b - raw_a)

    This automatically handles reversed sensor direction.
    """

    angles = []

    for i, raw in enumerate(raw_values):
        raw_a = RAW_ANCHOR_A[i]
        raw_b = RAW_ANCHOR_B[i]

        angle_a = ANGLE_ANCHOR_A[i]
        angle_b = ANGLE_ANCHOR_B[i]

        if abs(raw_b - raw_a) < 1e-9:
            print(f"[WARN] Joint {i+1}: RAW_ANCHOR_A and RAW_ANCHOR_B are too close.")
            angle = angle_a
        else:
            angle = angle_a + (raw - raw_a) * (angle_b - angle_a) / (raw_b - raw_a)

        angle = np.clip(angle, ANGLE_MIN[i], ANGLE_MAX[i])
        angles.append(float(angle))

    return angles

class ArduinoMaster:
    """
    Arduino protocol:

    Arduino -> Python:
        d200,123,235,234
        sDebug message
        aAck message

    Python -> Arduino:
        c90.00,45.00,120.00,30.00
    """

    def __init__(self):
        self.raw_values = list(RAW_ANCHOR_A)
        self.filtered_raw_values = list(RAW_ANCHOR_A)
        self.angles = list(ANGLE_ANCHOR_A)

        self.last_show = ""
        self.last_ack = ""
        self.has_new_data = False

        self._connected = False
        self._ser = None
        self._running = False
        self._sim_t = 0.0

        self.raw_filter = RawFilter(
            mode=FILTER_MODE,
            window=FILTER_WINDOW,
            alpha=LOWPASS_ALPHA,
            n=NUM_INPUTS,
        )

        self._try_connect()

    def _try_connect(self):
        if not SERIAL_AVAILABLE:
            print("[Master] pyserial unavailable -> simulation mode.")
            return

        try:
            self._ser = serial.Serial(
                SERIAL_PORT,
                BAUDRATE,
                timeout=0.05,
            )

            time.sleep(2.0)

            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()

            self._connected = True
            print(f"[Master] Connected: {SERIAL_PORT} @ {BAUDRATE} baud")

        except Exception as e:
            print(f"[Master] Connection failed ({e}) -> simulation mode.")

    def start(self):
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self):
        self._running = False

        if self._ser:
            self._ser.close()

    def _loop(self):
        while self._running:
            if self._connected and self._ser:
                self._read_serial()
            else:
                # self._simulate()
                pass

            time.sleep(0.02)

    def _read_serial(self):
        """
        Read all available serial lines.
        Data lines are processed.
        Show and ack lines are printed.
        """
        try:
            got_line = False

            while self._ser.in_waiting > 0:
                line = self._ser.readline().decode(
                    "utf-8",
                    errors="ignore",
                ).strip()

                if line:
                    got_line = True
                    self._handle_line(line)

            if not got_line:
                line = self._ser.readline().decode(
                    "utf-8",
                    errors="ignore",
                ).strip()

                if line:
                    self._handle_line(line)

        except Exception as e:
            print(f"[Master] Serial read error: {e}")

    def _handle_line(self, line):
        if len(line) < 1:
            return

        prefix = line[0]
        payload = line[1:].strip()

        if prefix == "d":
            self._handle_data(payload)

        elif prefix == "s":
            self._handle_show(payload)

        elif prefix == "a":
            self._handle_ack(payload)

        else:
            print(f"[Arduino UNKNOWN] {line}")

    def _handle_data(self, payload):
        """
        Example:
            payload = "200,123,235,234"
        """
        try:
            raw = [float(x) for x in payload.split(",")]

            if len(raw) != NUM_INPUTS:
                print(f"[Arduino DATA] Invalid length: {payload}")
                return

            filtered_raw = self.raw_filter.update(raw)
            angles = raw_to_angles_two_anchor(filtered_raw)

            self.raw_values = raw
            self.filtered_raw_values = filtered_raw
            self.angles = angles
            self.has_new_data = True

            # print(
            #     "[Arduino DATA] "
            #     f"raw={self._fmt_list(raw)} | "
            #     f"filtered={self._fmt_list(filtered_raw)} | "
            #     f"angle={self._fmt_list(angles)}"
            # )

        except Exception as e:
            print(f"[Arduino DATA] Parse error: {payload} | {e}")

    def _handle_show(self, payload):
        self.last_show = payload
        print(f"[Arduino SHOW] {payload}")

    def _handle_ack(self, payload):
        self.last_ack = payload
        print(f"[Arduino ACK] {payload}")

    def send_command(self, angles=None):
        """
        Send mapped GUI angles back to Arduino.

        Format:
            c90.00,45.00,120.00,30.00
        """
        if not self._connected or not self._ser:
            return

        if angles is None:
            angles = self.angles

        msg = "c" + ",".join(str(int(round(a))) for a in angles) + "\n"

        try:
            self._ser.write(msg.encode("utf-8"))
            print(f"[Python -> Arduino] {msg.strip()}")

        except Exception as e:
            print(f"[Master] Serial write error: {e}")

    def _simulate(self):
        """
        Simulation generates fake raw values around anchor A.
        Useful when Arduino is not connected.
        """
        self._sim_t += 0.05

        raw = [
            RAW_ANCHOR_A[0] + 120 * np.sin(self._sim_t * 0.50),
            RAW_ANCHOR_A[1] + 100 * np.sin(self._sim_t * 0.30 + 1.0),
            RAW_ANCHOR_A[2] + 90  * np.sin(self._sim_t * 0.40 + 2.0),
            RAW_ANCHOR_A[3] + 150 * np.sin(self._sim_t * 0.20 + 3.0),
        ]

        filtered_raw = self.raw_filter.update(raw)
        angles = raw_to_angles_two_anchor(filtered_raw)

        self.raw_values = raw
        self.filtered_raw_values = filtered_raw
        self.angles = angles
        self.has_new_data = True

    def get_angles(self):
        return list(self.angles)

    def get_raw_values(self):
        return list(self.raw_values)

    def get_filtered_raw_values(self):
        return list(self.filtered_raw_values)

    def get_last_ack(self):
        return self.last_ack

    def get_last_show(self):
        return self.last_show

    def clear_new_data_flag(self):
        self.has_new_data = False

    @property
    def status(self):
        return f"Serial {SERIAL_PORT}" if self._connected else "Simulated"

    @staticmethod
    def _fmt_list(values):
        return "[" + ", ".join(f"{v:.2f}" for v in values) + "]"

class RawFilter:
    """
    Filter raw analog values before converting them to angles.
    """

    def __init__(self, mode="lowpass", window=5, alpha=0.25, n=4):
        self.mode = mode
        self.window = window
        self.alpha = alpha
        self.n = n

        self.history = [deque(maxlen=window) for _ in range(n)]
        self.lowpass_state = None

    def update(self, raw_values):
        raw = np.array(raw_values, dtype=float)

        if self.mode == "none":
            return raw.tolist()

        if self.mode == "lowpass":
            if self.lowpass_state is None:
                self.lowpass_state = raw.copy()
            else:
                self.lowpass_state = (
                    self.alpha * raw
                    + (1.0 - self.alpha) * self.lowpass_state
                )
            return self.lowpass_state.tolist()

        for i in range(self.n):
            self.history[i].append(raw[i])

        if self.mode == "mean":
            return [float(np.mean(h)) for h in self.history]

        if self.mode == "median":
            return [float(np.median(h)) for h in self.history]

        print(f"[WARN] Unknown filter mode: {self.mode}. Use raw directly.")
        return raw.tolist()
    





# class ArduinoMaster:
#     PORT = "COM7"
#     BAUDRATE = 115200

#     def __init__(self):
#         self.raw_values = [512.0, 512.0, 512.0, 512.0]
#         self.angles = [90.0, 90.0, 90.0, 90.0]

#         self.last_show = ""
#         self.last_ack = ""

#         self._connected = False
#         self._ser = None
#         self._running = False
#         self._sim_t = 0.0

#         self._try_connect()

#     def _try_connect(self):
#         if not SERIAL_AVAILABLE:
#             print("[Master] pyserial unavailable -> simulation mode.")
#             return

#         try:
#             self._ser = serial.Serial(
#                 self.PORT,
#                 self.BAUDRATE,
#                 timeout=0.05
#             )

#             time.sleep(2.0)

#             self._ser.reset_input_buffer()
#             self._ser.reset_output_buffer()

#             self._connected = True
#             print(f"[Master] Connected: {self.PORT} @ {self.BAUDRATE} baud")

#         except Exception as e:
#             print(f"[Master] Connection failed ({e}) -> simulation mode.")

#     def start(self):
#         self._running = True
#         threading.Thread(target=self._loop, daemon=True).start()

#     def stop(self):
#         self._running = False

#         if self._ser:
#             self._ser.close()

#     def _loop(self):
#         while self._running:
#             if self._connected and self._ser:
#                 self._read_serial()
#             else:
#                 self._simulate()

#             time.sleep(0.02)

#     def _read_serial(self):
#         """
#         Read all available serial lines.

#         Important:
#         - For data line 'd...', use the latest value.
#         - For show line 's...', print all messages.
#         - For ack line 'a...', print all feedback.
#         """
#         try:
#             got_line = False

#             while self._ser.in_waiting > 0:
#                 line = self._ser.readline().decode(
#                     "utf-8",
#                     errors="ignore"
#                 ).strip()

#                 if line:
#                     got_line = True
#                     self._handle_line(line)

#             # Nếu chưa có gì trong buffer, thử đọc một dòng ngắn
#             if not got_line:
#                 line = self._ser.readline().decode(
#                     "utf-8",
#                     errors="ignore"
#                 ).strip()

#                 if line:
#                     self._handle_line(line)

#         except Exception as e:
#             print(f"[Master] Serial read error: {e}")

#     def _handle_line(self, line):
#         """
#         Protocol from Arduino:

#             d200,123,235,234
#             sDebug message
#             aAck message
#         """
#         prefix = line[0]
#         payload = line[1:].strip()

#         if prefix == "d":
#             self._handle_data(payload)

#         elif prefix == "s":
#             self._handle_show(payload)

#         elif prefix == "a":
#             self._handle_ack(payload)

#         else:
#             print(f"[Arduino] Unknown line: {line}")

#     def _handle_data(self, payload):
#         """
#         Parse data line.

#         Example payload:
#             200,123,235,234
#         """
#         try:
#             values = [float(x) for x in payload.split(",")]

#             if len(values) != 4:
#                 print(f"[Arduino] Invalid data length: {payload}")
#                 return

#             self.raw_values = values

#             # Nếu values đã là góc thì dùng trực tiếp:
#             # self.angles = values

#             # Nếu values là raw analog, map ở đây.
#             # Tạm thời mình để direct để bạn dễ thấy flow.
#             self.angles = values

#             print(f"[Arduino DATA] raw = {self.raw_values}")

#         except Exception as e:
#             print(f"[Arduino] Data parse error: {payload} | {e}")

#     def _handle_show(self, payload):
#         """
#         Show/debug message from Arduino.
#         """
#         self.last_show = payload
#         print(f"[Arduino SHOW] {payload}")

#     def _handle_ack(self, payload):
#         """
#         Ack/feedback message from Arduino.
#         """
#         self.last_ack = payload
#         print(f"[Arduino ACK] {payload}")

#     def send_command(self, angles):
#         """
#         Send mapped angles back to Arduino.

#         Format:
#             c90.00,45.00,120.00,30.00
#         """
#         if not self._connected or not self._ser:
#             return

#         msg = "c" + ",".join(f"{a:.2f}" for a in angles) + "\n"

#         try:
#             self._ser.write(msg.encode("utf-8"))
#             print(f"[Python -> Arduino] {msg.strip()}")

#         except Exception as e:
#             print(f"[Master] Serial write error: {e}")

#     def _simulate(self):
#         self._sim_t += 0.05

#         self.angles = [
#             90 + 60 * np.sin(self._sim_t * 0.50),
#             90 + 70 * np.sin(self._sim_t * 0.30 + 1.0),
#             60 + 50 * np.sin(self._sim_t * 0.40 + 2.0),
#             90 + 60 * np.sin(self._sim_t * 0.20 + 3.0),
#         ]

#     def get_angles(self):
#         return list(self.angles)

#     def get_raw_values(self):
#         return list(self.raw_values)

#     def get_last_ack(self):
#         return self.last_ack

#     def get_last_show(self):
#         return self.last_show

#     @property
#     def status(self):
#         return f"Serial {self.PORT}" if self._connected else "Simulated"