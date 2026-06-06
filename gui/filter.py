import numpy as np
from collections import deque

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