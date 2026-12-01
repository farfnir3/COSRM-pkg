"""Pure validation and measured-rate logic; no ROS or GUI dependencies."""
from collections import deque
import time

class RateMeter:
    def __init__(self, window=2.0, now=None):
        self.window = window
        self.started = time.monotonic() if now is None else now
        self.events = deque()

    def add(self, now):
        self.events.append(now)

    def rate(self, now):
        while self.events and self.events[0] <= now - self.window:
            self.events.popleft()
        elapsed = min(self.window, max(0.001, now - self.started))
        return len(self.events) / elapsed if elapsed >= 0.25 else 0.0

def validate_count(value):
    count = int(value)
    if count < 1 or count > 31:
        raise ValueError("电机数量必须为 1～31，电机 ID 为 1～N")
    return count

def validate_targets(texts, count):
    if len(texts) != count:
        raise ValueError("目标数量与已确认的电机数量不一致")
    values = []
    for i, text in enumerate(texts, 1):
        try:
            value = int(text.strip())
        except (ValueError, AttributeError):
            raise ValueError(f"电机 {i}：请输入整数编码值")
        if not 0 <= value <= 10000:
            raise ValueError(f"电机 {i}：编码值必须为 0～10000")
        values.append(value)
    return values
