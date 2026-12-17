"""UR5 control: named poses, gripper, and pick/place at taught targets.

Two kinds of target:
  station  found by its ArUco tag (e.g. an oven): everything is stored relative to the tag, so it follows the
           station wherever the MiR parks. Optionally with door control (the one oven in config).
  slot     a crucible holder on the MiR deck: fixed to the arm, so it is stored in the arm's base frame and
           needs no tag or camera."""
import json
import time

import cv2
import numpy as np

import config
from oven import Oven
from ur5.vision import BOARD_CENTRE, board_pose_from_corners, hand_eye, inv, orbit, refine_handeye, to_pose, to_T


def load(name):
    f = config.DATA / f"{name}.json"
    return json.loads(f.read_text()) if f.exists() else {}


def save(name, data):
    config.DATA.mkdir(parents=True, exist_ok=True)
    (config.DATA / f"{name}.json").write_text(json.dumps(data, indent=1))


def same_config(q, q_taught):
    """Is joint position q in the same UR arm configuration as q_taught? Read from the joints, no kinematics needed:
    elbow up/down = sign of sin(elbow), wrist flip = sign of sin(wrist 2), shoulder = base within 90 deg. Taught paths
    never cross these (they are the singularities), so the signs stay put along them."""
    q, qt = np.asarray(q, float), np.asarray(q_taught, float)
    base = abs((q[0] - qt[0] + np.pi) % (2 * np.pi) - np.pi)
    return bool(np.sign(np.sin(q[2])) == np.sign(np.sin(qt[2])) and np.sign(np.sin(q[4])) == np.sign(np.sin(qt[4]))
                and base < np.pi / 2)


def parking(T_taught, T_now):
    """Where a tag is now compared with where it was when its target was taught (both in the arm's base frame),
    in plain language as seen from the arm. Information only: any parking where the tag is seen is tried."""
    d = T_now[:3, 3] - T_taught[:3, 3]
    out = T_taught[:2, 3] / np.linalg.norm(T_taught[:2, 3])         # horizontal direction from the arm to the tag
    further, left, up = d[:2] @ out, d[:2] @ np.array([-out[1], out[0]]), d[2]
    R = T_now[:3, :3] @ T_taught[:3, :3].T
    yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))                  # turn about the vertical
    text = (f"station {abs(further) * 100:.0f} cm {'further away' if further > 0 else 'closer'}, "
            f"{abs(left) * 100:.0f} cm to the {'left' if left > 0 else 'right'}, "
            f"{abs(up) * 100:.0f} cm {'higher' if up > 0 else 'lower'}, turned {abs(yaw):.0f} deg "
            f"{'left' if yaw > 0 else 'right'} (seen from the arm, vs. when taught)")
    return text


class UR5:
    def __init__(self, c, r, io, cam, wait, log=print):
        """c/r/io: ur_rtde control/receive/io interfaces (use UR5.connect() for the real robot).
        wait(msg): show msg to the user, block until they answer 'next' or 'done'. log(line): progress output."""
        self.c, self.r, self.io, self.cam, self.wait, self.log = c, r, io, cam, wait, log
        f = config.DATA / "handeye.npy"
        self.X = np.load(f) if f.exists() else None

    @classmethod
    def connect(cls, cam, wait, log=print, ip=config.ROBOT_IP):
        import rtde_control, rtde_io, rtde_receive
        return cls(rtde_control.RTDEControlInterface(ip), rtde_receive.RTDEReceiveInterface(ip),
                   rtde_io.RTDEIOInterface(ip), cam, wait, log)

    def close(self):
        for i in (self.c, self.r, self.io):
            try:
                i.disconnect()
            except Exception:
                pass

    # ---- basics ----
    def move(self, kind, target, speed, acc, what):
        """moveJ/moveL that fails loudly: ur_rtde just returns False when the robot refuses a move."""
        self.log(f"-> {what}")
        if not self.c.isProgramRunning():  # e.g. stopped by jogging on the pendant: moves then "succeed" without moving
            self.log("   control script not running (pendant used?) - restarting it")
            self.c.reuploadScript()
        if not getattr(self.c, kind)(list(target), speed, acc):
            raise RuntimeError(f"{kind} to {what} refused - check the pendant: protective stop, popup open, "
                               f"brakes not released, or pose out of reach")

    def goto(self, T, q_taught, speed, what):
        """Straight move to tool pose T, in the arm configuration it was TAUGHT in. A straight move can never change
        configuration, so if the arm is in another one (e.g. the wrist flipped after the search pose), it first
        joint-moves to the taught joints themselves - exactly how it was taught - and then makes the straight
        correction to T. q_taught None = taught before joints were stored: plain straight move."""
        if q_taught is not None and not same_config(self.r.getActualQ(), q_taught):
            if not config.ALLOW_CONFIG_SWITCH:
                raise RuntimeError(f"{what}: the arm is in another configuration (e.g. wrist flipped) than when this "
                                   f"was taught - not switching. Re-save the search pose (or re-teach) in the "
                                   f"taught configuration")
            self.log(f"   {what}: arm is in another configuration than taught - joint move to the taught joints first")
            self.move("moveJ", q_taught, config.JSPEED, config.JACC, f"{what} (taught joints)")
        self.move("moveL", to_pose(T), speed, config.ACC, what)

    def tcp(self):
        return to_T(self.r.getActualTCPPose())

    def freedrive(self, msg):
        """Hand the arm to the user (pendant jogging or its freedrive button); returns 'next' or 'done'.
        Our control script is stopped so the pendant can move the arm; move() restarts it when needed."""
        self.c.stopScript()
        answer = self.wait(msg + " Move the arm with the pendant.")
        time.sleep(0.5)  # let the arm settle before grabbing images
        return answer

    def gripper(self, close):
        self.io.setStandardDigitalOut(config.GRIP_OPEN_DO, not close)
        self.io.setStandardDigitalOut(config.GRIP_CLOSE_DO, close)
        time.sleep(config.GRIP_TIME)

    def go(self, name):
        """Joint move to a pose saved with save_pose (fixed relative to the MiR: home, park, ...).
        A search pose is only ever entered from home: never straight from one side of the MiR to the other."""
        poses = load("poses")
        if name.startswith("search_"):
            if "home" not in poses:
                raise RuntimeError(f"no 'home' pose - set it first: the arm only goes to {name} from home")
            self.move("moveJ", poses["home"], config.JSPEED, config.JACC, f"home (on the way to {name})")
        self.move("moveJ", poses[name], config.JSPEED, config.JACC, name)

    def save_pose(self, name):
        poses = load("poses")
        poses[name] = list(self.r.getActualQ())
        save("poses", poses)

    # ---- vision ----
    def locate(self, tag_id):
        """T_base_tag = T_base_tcp @ T_tcp_cam @ T_cam_tag."""
        if self.X is None:
            raise RuntimeError(f"no {config.DATA / 'handeye.npy'} - run handeye first")
        T_ct = self.cam.detect(tag_id)
        if T_ct is None:
            raise RuntimeError(f"tag {tag_id} not visible")
        return self.tcp() @ self.X @ T_ct

    def auto_handeye(self):
        """Automatic: chessboard fixed on the MiR deck. From the saved 'board_view' pose the arm wiggles for a rough
        calibration, then orbits the board centre with big tilts and rolls, and solves. Returns spread in mm."""
        if "board_view" not in load("poses"):
            self.freedrive("First time only: point the camera at the WHOLE chessboard on the MiR, ~35 cm away, roughly "
                           "straight on, with room around the arm. This view is saved as 'board_view'.")
            self.save_pose("board_view")
        self.go("board_view")
        base_tcp, corners = [], []
        if not self._capture_board(base_tcp, corners, "start"):
            raise RuntimeError("chessboard not visible from 'board_view' - delete that pose and set it again")
        T0 = self.tcp()
        # 1) small wiggles about the tool axes -> rough camera position on the wrist
        for axis in np.eye(3):
            for sign in (1, -1):
                W = np.eye(4)
                W[:3, :3] = cv2.Rodrigues(axis * sign * np.radians(6))[0]
                if self._visit(T0 @ W, "wiggle"):
                    self._capture_board(base_tcp, corners, "wiggle")
        if len(base_tcp) < 4:
            raise RuntimeError("board lost during the small moves - start with the board more centred in the image")
        poses = [board_pose_from_corners(c, self.cam.K, self.cam.dist) for c in corners]
        X = hand_eye(base_tcp, poses)
        # 2) orbit the board centre: same distance, board stays mid-image
        centre = (base_tcp[0] @ X @ poses[0] @ np.array([*BOARD_CENTRE, 0, 1]))[:3]
        for i, cam in enumerate(orbit(base_tcp[0] @ X, centre)):
            if self._visit(cam @ inv(X), f"orbit {i + 1}"):
                self._capture_board(base_tcp, corners, f"orbit {i + 1}")
        self.go("board_view")
        return self._finish_handeye(base_tcp, corners)

    def _visit(self, T, what):
        """Move to tool pose T if the robot allows it; False if it is outside the safety limits."""
        pose = to_pose(T)
        if not self.c.isPoseWithinSafetyLimits(pose):
            self.log(f"   {what}: outside safety limits, skipped")
            return False
        self.move("moveL", pose, config.SPEED * 3, config.ACC, what)
        time.sleep(0.3)  # let the arm settle
        return True

    def _capture_board(self, base_tcp, cam_board, what):
        """Store the tool pose and the averaged chessboard corners seen from it."""
        corners = self.cam.board_corners()
        if corners is None:
            self.log(f"   {what}: chessboard not found (whole board in view? glare?), skipped")
            return False
        base_tcp.append(self.tcp())
        cam_board.append(corners)
        dist = np.linalg.norm(board_pose_from_corners(corners, self.cam.K, self.cam.dist)[:3, 3])
        self.log(f"   {what}: board at {dist * 100:.0f} cm ({len(base_tcp)} captured)")
        return True

    def _finish_handeye(self, base_tcp, corners):
        if len(base_tcp) < 3:
            raise RuntimeError(f"only {len(base_tcp)} poses - need at least 3 (better 12+), nothing saved")
        K, dist = self.cam.K, self.cam.dist
        cam_board = [board_pose_from_corners(c, K, dist) for c in corners]
        tilt = max(np.degrees(np.linalg.norm(cv2.Rodrigues((inv(A) @ B)[:3, :3])[0]))
                   for A in base_tcp for B in base_tcp)
        self.log(f"{len(base_tcp)} poses, largest rotation between two poses {tilt:.0f} deg (want 12+ poses, 40+ deg)")
        X0 = hand_eye(base_tcp, cam_board)
        self.X, _, px = refine_handeye(base_tcp, corners, X0, K, dist)
        moved = np.linalg.norm(self.X[:3, 3] - X0[:3, 3]) * 1000
        self.log(f"refined with all corners: {px:.2f} px per corner left (camera mount moved {moved:.1f} mm)")
        config.DATA.mkdir(parents=True, exist_ok=True)
        np.save(config.DATA / "handeye.npy", self.X)
        # real-data check: the fixed board should land in the same base position from every pose
        pts = np.array([(B @ self.X @ C)[:3, 3] for B, C in zip(base_tcp, cam_board)])
        spread = np.linalg.norm(pts - pts.mean(0), axis=1) * 1000
        self.log("per pose error (mm): " + " ".join(f"{s:.0f}" for s in spread))  # one big number = one bad capture
        return spread

    # ---- tag-relative targets ----
    def search(self, side):
        """Go to the search pose for that side of the MiR ('left' / 'right'), fixed to the arm."""
        if side not in ("left", "right"):
            raise RuntimeError("this station has no side (taught before look left/right) - re-teach it")
        if f"search_{side}" not in load("poses"):
            raise RuntimeError(f"no 'search_{side}' pose yet - set it first (Setup: Search poses, Set look {side})")
        self.go(f"search_{side}")

    def teach(self, name, tag_id=None, door=False, side=None):
        """Station (tag_id given, side 'left' or 'right' of the MiR): from that side's search pose, a close view of the tag, (door: a CLEAR pose out of
        the door's way, then the door opens), waypoints on the way in, the approach straight above the spot and the
        grasp pose - all stored relative to the tag.
        Slot (tag_id None): waypoints, approach and grasp in the arm's base frame - no search, tag or camera."""
        if door and tag_id is None:
            raise ValueError("door control needs a station (a tag), not a slot")
        if tag_id is not None and side not in ("left", "right"):
            raise ValueError("a station needs a side of the MiR: left or right")
        T_bt, tag_view, q_view = np.eye(4), None, None
        rel = lambda: (inv(T_bt) @ self.tcp()).tolist()
        joints = lambda: list(self.r.getActualQ())  # stored so runs use the same arm configuration as taught
        if tag_id is not None:
            self.search(side)
            self.locate(tag_id)  # the MiR must be parked so the tag is in view from that side's search pose
            self.freedrive("CLOSE view: camera ~20-30 cm from the tag, roughly straight on." +
                           (" The door must be closed." if door else ""))
            T_bt = self.locate(tag_id)
            tag_view, q_view = rel(), joints()
        tag_clear, q_clear, path, path_q = None, None, [], []
        if door:
            self.freedrive("CLEAR pose: move the arm out of the way of the opening door (the camera doesn't need to "
                           "see anything here). The door opens after this.")
            tag_clear, q_clear = rel(), joints()
            Oven().open(self.log)
        while self.freedrive(f"WAYPOINT {len(path) + 1} on the way in (e.g. the oven approach). "
                             f"Continue = save this point, Done = no more waypoints (doesn't save).") != "done":
            path.append(rel())
            path_q.append(joints())
            self.log(f"   waypoint {len(path)} saved")
        self.freedrive("Pick/place APPROACH: straight above the crucible spot, gripper in its final orientation.")
        T_app = self.tcp()
        self.freedrive("GRASP pose: lower straight down onto the crucible spot.")
        T_grasp, q_grasp = self.tcp(), joints()
        height = T_app[2, 3] - T_grasp[2, 3]
        sideways = np.linalg.norm(T_app[:2, 3] - T_grasp[:2, 3]) * 1000
        if height < 0.005:
            raise RuntimeError("the approach must be above the grasp pose - nothing saved")
        if sideways > 5:
            self.log(f"   note: approach was {sideways:.0f} mm off to the side - it will go straight down instead")
        targets = load("targets")
        targets[name] = {"tag": tag_id, "side": side if tag_id is not None else None, "door": door, "base_tag": T_bt.tolist(),
                         "tag_view": tag_view, "tag_clear": tag_clear, "path": path,
                         "approach_height": float(height), "tag_grasp": rel(),
                         "q_view": q_view, "q_clear": q_clear, "path_q": path_q, "q_grasp": q_grasp}
        save("targets", targets)
        self.log(f"   {len(path)} waypoints, approach {height * 100:.1f} cm above the grasp pose")
        if door:
            self.log("   oven door left open - jog the arm out before closing it")

    @staticmethod
    def tag(t):
        """The target's tag id, or None for a slot. Old multi-tag targets stored a list under 'tags'."""
        return t["tags"][0] if t.get("tags") else t.get("tag")

    @staticmethod
    def has_door(t):
        return t.get("door", bool(t.get("oven")))  # targets taught before MVP3 stored the oven's name

    def find(self, name):
        """Search pose, find the tag, then refine from the taught close view; returns the tag pose in the base frame.
        Wherever the MiR parked: if the tag is seen, it tries (a pose out of reach stops the move)."""
        t = load("targets")[name]
        self.search(t.get("side"))
        T_bt = self.locate(self.tag(t))
        self.log("   tag found: " + parking(np.array(t["base_tag"]), T_bt))
        self.goto(T_bt @ np.array(t["tag_view"]), t.get("q_view"), config.SPEED * 3, "close view")
        return self.locate(self.tag(t))                                 # fine, same view as when taught

    def _run(self, name, action):
        """(station: search, close view) -> (door: clear pose, open door) -> waypoints -> approach -> straight down ->
        action -> straight up -> waypoints backwards -> (door: clear pose, close door). The caller then goes home."""
        t = load("targets")[name]
        T_bt = np.eye(4) if self.tag(t) is None else self.find(name)  # with a door: measured while still closed
        oven = Oven() if self.has_door(t) else None
        clear = T_bt @ np.array(t["tag_clear"]) if t.get("tag_clear") else None
        if clear is not None:
            self.goto(clear, t.get("q_clear"), config.SPEED * 3, "clear pose")
        if oven:
            oven.open(self.log)
        path = [T_bt @ np.array(P) for P in t.get("path", [])]
        grasp = T_bt @ np.array(t["tag_grasp"])
        pre = grasp.copy()
        pre[2, 3] += t.get("approach_height", config.APPROACH)  # straight above in the base frame: vertical gripper
        path_q = t.get("path_q") or [None] * len(path)
        for i, (P, q) in enumerate(zip(path, path_q)):
            self.goto(P, q, config.SPEED * 3, f"waypoint {i + 1}")
        self.goto(pre, t.get("q_grasp"), config.SPEED * 2, "approach")  # above the grasp: same configuration
        self.move("moveL", to_pose(grasp), config.SPEED, config.ACC, "grasp pose")
        action()
        self.move("moveL", to_pose(pre), config.SPEED, config.ACC, "back up")
        for i, P in reversed(list(enumerate(path))):
            self.move("moveL", to_pose(P), config.SPEED * 3, config.ACC, f"waypoint {i + 1}")
        if clear is not None:
            self.move("moveL", to_pose(clear), config.SPEED * 3, config.ACC, "clear pose")
        if oven:
            oven.close(self.log)

    def pick(self, name):
        self.gripper(close=False)
        self._run(name, lambda: self.gripper(close=True))

    def place(self, name):
        self._run(name, lambda: self.gripper(close=False))
