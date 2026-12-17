"""All settings in one place. Edit these to match the hardware."""
from pathlib import Path

ROBOT_IP = "192.168.12.148"      # UR5 controller
CAM = 0                         # cv2.VideoCapture index of the wrist camera (v4l2-ctl --list-devices)
CAM_RES = (1280, 720)           # recalibrate (intrinsics) if you change this

TAG_DICT = "DICT_4X4_50"        # ArUco 4x4: big cells, so it still reads well when printed small
TAG_SIZE = 0.0798               # edge of the BLACK square, metres - measure the print
BOARD, SQUARE = (9, 6), 0.025   # chessboard inner corners, square size in metres

GRIP_OPEN_DO, GRIP_CLOSE_DO = 0, 1   # control box digital outputs wired to the Schunk EGP
GRIP_TIME = 1.0                      # s to wait for the gripper to finish moving

LEVEL_TOL = 5                   # deg: carried poses tilted less are levelled, more are refused (re-teach)
POUR_TIME = 5                   # s held tilted over the plate
APPROACH = 0.10                 # m straight above the grasp pose to come down from / go back up to
SPEED, ACC = 0.05, 0.2          # linear moves near the object (m/s, m/s^2) - slow until trusted
JSPEED, JACC = 0.5, 0.5         # joint moves (rad/s, rad/s^2)

# Ovens with door control (same ESP32 firmware/API as MVP2): name -> address and API key. A station is linked to
# one of these when taught; a station without a link is treated as an oven whose door is always open.
OVENS = {
    "oven1": {"host": "192.168.12.50", "key": "oven_control"},
    "oven2": {"host": "192.168.12.51", "key": "oven_control"},   # the simulated oven: set its real address
}
# Powder dispensers on the MiR: one ESP32, two channels (/pulse1, /pulse2). Each crucible lives in the slot (taught
# target) under its dispenser; recipes say "crucible 1", "crucible 2".
DISPENSER_HOST, DISPENSER_KEY = "192.168.12.40", "dispenser_control"
CRUCIBLES = {"1": {"channel": 1, "slot": "slot1"}, "2": {"channel": 2, "slot": "slot2"}}
MG_PER_PULSE = 1200             # powder per pulse, mg (measured roughly)
PULSE_GAP = 0.5                 # s between pulses (pulse is 200 ms)
MAX_PULSES = 50                 # sanity limit per dispense step

OVEN_TEMP_STEP = 50        # °C per press of the oven's up/down button (the ESP32 can only press them)
OVEN_PRESS_TIME = 0.6      # s per press (PRESS_MS + RELEASE_MS on the ESP32)
OVEN_TEMP_MAX = 1500       # sanity limit for heat steps, °C
OVEN_DOOR_TIMEOUT = 30          # s to wait for a door move, must be longer than a full move

# MiR100 REST API. User/password as in the MiR web interface (factory default often admin / admin).
MIR_IP = "192.168.12.20"
MIR_USER, MIR_PASSWORD = "distributor", "distributor"
MIR_MISSION_TIMEOUT = 600       # s to wait for a mission (driving to a station) to finish

WEB_PORT = 8000                 # control page: http://<NUC-IP>:8000

ALLOW_CONFIG_SWITCH = True      # True = switch with a joint move (debugging), False = refuse (final demo)

DATA = Path.home() / "glaslab-data"   # calibration, taught poses, recipes, logs: per device, outside the repo so a
                                      # git pull (Update button) never touches them
