"""Permission gate for the explicitly selected, unbudgeted baseline simulator."""

import json
import math
import time


class NativeStateGate:
    def __init__(self, timeout):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Native communication state timeout must be positive")
        self.timeout = timeout
        self.received = None
        self.penalized = None

    def update(self, text):
        # Invalidate first: malformed updates must not retain send permission.
        self.received = None
        self.penalized = None
        values = json.loads(text)
        if not isinstance(values, dict) or values.get("valid") is not True:
            return
        if type(values.get("penalized")) is not bool:
            raise ValueError("Native communication state needs a real penalty flag")
        self.penalized = values["penalized"]
        self.received = time.monotonic()

    def allowed(self):
        return (
            self.received is not None
            and self.penalized is False
            and 0 <= time.monotonic() - self.received <= self.timeout
        )
