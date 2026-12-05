"""Servo position <-> launch angle calibration.

The hood servo position is NOT the launch angle. Linkage geometry makes the
relationship non-linear, and the ball leaves at an angle set by the hood/wheel
contact, not the hood plate alone. Stage 1 therefore uses launch angle as the
primary input and converts through an editable calibration table.

Measure it in Stage 2: command several servo positions, measure the actual
launch angle (video / protractor on the exit path) and enter the pairs.
Between points the mapping is piecewise linear; outside the table the
result is NaN (reported as "out of range"), never extrapolated.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# PLACEHOLDER mapping - replace with measured data.
DEFAULT_CALIBRATION = ((0.0, 20.0), (1.0, 75.0))


@dataclass(frozen=True)
class ServoCalibration:
    points: tuple  # ((servo_position, launch_angle_deg), ...)

    @classmethod
    def from_pairs(cls, pairs) -> "ServoCalibration":
        clean = []
        for p in pairs:
            try:
                s, a = float(p[0]), float(p[1])
            except (TypeError, ValueError, IndexError):
                continue  # skip blank / malformed rows from the UI editor
            if math.isfinite(s) and math.isfinite(a):
                clean.append((s, a))
        cal = cls(tuple(sorted(clean)))
        errs = cal.validate()
        if errs:
            raise ValueError("; ".join(errs))
        return cal

    def validate(self) -> list[str]:
        e = []
        if len(self.points) < 2:
            return ["Servo calibration needs at least 2 valid (servo, angle) points."]
        s = np.array([p[0] for p in self.points]); a = np.array([p[1] for p in self.points])
        if np.any(np.diff(s) <= 0):
            e.append("Servo positions must be unique.")
        da = np.diff(a)
        if not (np.all(da > 0) or np.all(da < 0)):
            e.append("Launch angle must change monotonically with servo position "
                     "(otherwise angle -> servo is ambiguous).")
        if np.any((a <= 0) | (a >= 90)):
            e.append("Calibration angles must be between 0 and 90 deg.")
        return e

    @property
    def servo(self) -> np.ndarray:
        return np.array([p[0] for p in self.points], float)

    @property
    def angle(self) -> np.ndarray:
        return np.array([p[1] for p in self.points], float)

    @property
    def angle_range(self) -> tuple:
        return float(self.angle.min()), float(self.angle.max())

    def servo_to_angle(self, servo):
        s = np.asarray(servo, float)
        out = np.interp(s, self.servo, self.angle)
        return np.where((s >= self.servo[0]) & (s <= self.servo[-1]), out, np.nan)

    def angle_to_servo(self, angle_deg):
        a = np.asarray(angle_deg, float)
        order = np.argsort(self.angle)
        aa, ss = self.angle[order], self.servo[order]
        out = np.interp(a, aa, ss)
        return np.where((a >= aa[0]) & (a <= aa[-1]), out, np.nan)
