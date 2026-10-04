# FILE FOR CONSTANTS/MAGIC STRINGS as they pertain to perception package / target detection

H_LOW = "h_low"
H_HIGH = "h_high"

S_LOW = "s_low"
S_HIGH = "s_high"

V_LOW = "v_low"
V_HIGH = "v_high"


# HSV color transform
# *_DEFUALT = (low, high)
H_DEFAULT = (0, 10)
S_DEFAULT = (150, 255)
V_DEFAULT = (50, 255)

# valid valueus as per CVOpen
H_LIMITS = (0, 179) # hue
SV_LIMITS = (0, 255) # saturation, v


##############################################################3
### TARGET_ESTIMATOR_CONSTANTS

# CAMERA_OPTICAL_FRAME = "camera_optical_frame"
FRAME_ID_MAP = "map"
FRAME_ID_GROUND = "ground"


########################################################
#### TARGET LOCK MSG + NODE constant

LOST_TIMEOUT = 0.5  # seconds


### TF BUFFER
TF_LOOKUP_TIMEOUT = 0.05 # seconds

### Filter Settings
# KF
SIGMA_M = 0.05 # m
SIGMA_A = 0.5   # m/s²
SIGMA_V = 1.0   # m/s

UNKNOWN_VARIANCE = 1e6