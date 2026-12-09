"""
BalanceBot chassis — single source of truth.

Units: millimetres, grams.  Coordinate system:

    X  forward (+X = the direction the robot drives)
    Y  left    (+Y = robot's left)
    Z  up      (0 = wheel-axle plane; ground is at -WHEEL_R)

Everything the generator needs is here. If a part does not fit, measure your
actual part and change the number in this file, then re-run generate.py.
"""

# --------------------------------------------------------------------------
#  PRINT / MATERIAL
# --------------------------------------------------------------------------
PLA_DENSITY_G_CM3 = 1.24
# Sliced part is not solid: 3 walls + 25 % gyroid is roughly half the volume
# of the STL solid. Used only for the CG estimate.
PRINT_EFFECTIVE_FRACTION = 0.52

NOZZLE = 0.4
LAYER = 0.2

# --------------------------------------------------------------------------
#  DECKS
# --------------------------------------------------------------------------
DECK_X = 100.0
DECK_Y = 100.0
PLATE_T = 4.0
CORNER_R = 7.0

# perimeter rail / cross ribs (width on the plate, height below it)
RAIL_W = 4.0
RIB_W = 4.0
RIB_H = 5.0

# honeycomb field: cell circumradius, and wall left between cells
HEX_R = 11.0
HEX_WALL = 4.0
HEX_R_UPPER = 8.0        # narrower margin on the upper deck, smaller cells

# plate stack (z, mm). Axle = 0, ground = -21.
DECK_Z0 = 4.0            # bottom face of the lower deck plate
MOTOR_TOP_Z = 4.0        # gearbox top face = under the lower deck

# bumper: 10 mm skirt on the underside of the lower deck, 3 mm wall,
# 45-degree-ish bevel on the outer bottom edge so it slides when it falls.
BUMPER_H = 10.0
BUMPER_T = 3.0
BUMPER_BEVEL = 3.0

# upper deck: shallow tray wall on top for stiffness + locating the battery
UPPER_T = 3.0           # upper deck is a mount plate, not a skeleton
UPPER_WALL_H = 6.0
UPPER_WALL_T = 3.0

# --------------------------------------------------------------------------
#  WHEELS / TT MOTORS  (standard TT yellow gearbox)
#  VERIFY THESE with calipers before printing the clamps.
# --------------------------------------------------------------------------
WHEEL_D = 42.0
WHEEL_R = WHEEL_D / 2.0
WHEEL_W = 22.0
WHEEL_MASS = 11.0

MOTOR_L = 55.0          # gearbox length along X (excluding shaft)
MOTOR_W = 22.0          # gearbox width along Y
MOTOR_H = 18.0          # gearbox height along Z
MOTOR_MASS = 30.0
MOTOR_Y = 39.0          # gearbox centreline from deck centre
WHEEL_Y = 61.5          # wheel centreline from deck centre (track 123 mm)
WHEEL_HUB = 11.5        # shaft/boss: gearbox outer face -> wheel inner face

# integrated clamp pocket clearance
CLAMP_CLEAR = 0.6
CLAMP_WALL = 3.0
CLAMP_PLATE = 4.0

# --------------------------------------------------------------------------
#  BATTERY  (500 mAh 2S, ~100 C)
# --------------------------------------------------------------------------
BATT_L = 58.0
BATT_W = 31.0
BATT_H = 12.0
BATT_MASS = 33.0
BATT_LIFT = 18.0        # bottom of pack above the upper deck
BATT_Y = 0.0            # keep on the centreline: best X/Y balance

# --------------------------------------------------------------------------
#  ELECTRONICS
# --------------------------------------------------------------------------
PCB_ZONE_X = 85.0       # half-size 400-point breadboard 83.5 x 54.7
PCB_ZONE_Y = 56.0
PCB_HOLE_X = 30.0       # 4 x M3 at +/-30 / +/-20
PCB_HOLE_Y = 20.0

IMU_BAR_X = 26.0        # cross-bar width along X (centred on the axle)
IMU_HOLE_DY = 8.0       # 2 x M3, 16 mm apart along Y
IMU_MASS = 3.0

ESP32_MASS = 10.0
DRV8833_MASS = 3.0
LM2596_MASS = 10.0
WIRING_MASS = 6.0
BREADBOARD_MASS = 25.0
HARDWARE_MASS = 8.0

# --------------------------------------------------------------------------
#  STANDOFFS
# --------------------------------------------------------------------------
POST = 8.0              # square corner post
POST_HOLE = 3.4         # M3 clearance / self-tap pilot
POST_INSET = 7.0        # from deck edge to post outer face -> post centre 40

# --------------------------------------------------------------------------
#  TARGET
# --------------------------------------------------------------------------
TARGET_CG_ABOVE_FLOOR = 57.0     # your confirmed target
CG_TARGET_Z = TARGET_CG_ABOVE_FLOOR - WHEEL_R   # 36 mm above the axle
