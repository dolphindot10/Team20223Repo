"""FTC shooter simulator - Stage 1 theoretical physics model.

Modules
-------
config       Parameter dataclasses, defaults and input validation.
physics      Flywheel -> launch-speed models and trajectory models (ideal / drag).
simulation   HIVE geometry, collision checks and shot classification.
calibration  Servo position <-> launch angle mapping.
lut          Automatic lookup-table search and CSV export.

All lengths are inches, times are seconds, angles are degrees at the API
boundary (radians internally only where noted).
"""

__version__ = "1.0.0"
