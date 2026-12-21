from __future__ import annotations

import math

LAWS = {
    "fw391": (40, 500, 40.0, 30.0, True),
    "legacy": (40, 400, 100.0, 100.0, False),
}


class AltLaw:
    def __init__(self, name: str = "fw391"):
        if name not in LAWS:
            raise ValueError(f"unknown alt-hold law {name!r}; known: {', '.join(LAWS)}")
        self.name = name
        self.db, self.full, self.up, self.down, self.whole = LAWS[name]
        self._acc = 0.0

    @property
    def v_up_max(self) -> float:
        return self.up / 100.0

    @property
    def v_down_max(self) -> float:
        return self.down / 100.0

    def rate(self, thr_off: float) -> float:
        a = abs(thr_off)
        if a <= self.db:
            return 0.0
        span = self.full - self.db
        if thr_off > 0:
            v = min(self.up, self.up * (a - self.db) / span) if self.name == "fw391" else min(120.0, (a) / 4.0)
        else:
            v = min(self.down, self.down * (a - self.db) / span) if self.name == "fw391" else min(100.0, a / 4.0)
        if self.whole:
            v = math.floor(v + 1e-9)
        return (v if thr_off > 0 else -v) / 100.0

    def offset_for_whole_rate(self, n: int) -> int:
        if n == 0:
            return 0
        span = self.full - self.db
        if self.name == "fw391":
            if n > 0:
                return self.db + math.ceil(span * n / self.up)
            return -(self.db + math.ceil(span * (-n) / self.down))
        return int(math.copysign(max(self.db + 1, abs(n) * 4), n))

    def throttle_for_rate(self, v: float) -> int:
        v_cm = max(-self.down, min(self.up, v * 100.0))
        if not self.whole:
            if abs(v_cm) < 1e-6:
                return 0
            return int(round(math.copysign(max(self.db + 1, abs(v_cm) * 4), v_cm)))
        want = v_cm + self._acc
        n = math.floor(want) if want >= 0 else -math.floor(-want)
        self._acc = want - n
        if abs(self._acc) > 1.0:
            self._acc = math.copysign(1.0, self._acc)
        return self.offset_for_whole_rate(int(n))

    def reset(self):
        self._acc = 0.0
