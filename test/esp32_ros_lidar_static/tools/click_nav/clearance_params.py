"""Geometry and prediction settings shared by Nav2 and keyboard driving."""
import math

# Maximum reach from base_link including tires: measured ~63.760 mm, rounded up.
ROBOT_RADIUS_M = .064
FOOTPRINT_PADDING_M = .001
COLLISION_HORIZON_S = .75

# Humble makes a 16-vertex footprint and pads x and y separately. The
# circumscribed disk bounds that padded footprint at any heading.
PADDED_RADIUS_M = ROBOT_RADIUS_M + math.sqrt(2.)*FOOTPRINT_PADDING_M
