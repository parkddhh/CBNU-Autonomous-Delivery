"""Porter2 values for the opt-in MORAI LiDAR and survey profiles."""
import math


# MORAI stationary brake test: front-wheel feedback was ±33° at ±1 command.
MAX_WHEEL_ANGLE_DEG = 33.
WHEELBASE_M = 2.7  # Existing Porter2 controller setting.
MAX_CURVATURE = math.tan(math.radians(MAX_WHEEL_ANGLE_DEG))/WHEELBASE_M
