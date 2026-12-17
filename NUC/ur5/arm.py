"""UR5 control: named poses, gripper, and moving crucibles between taught targets.

Kinds of target:
  station  found by its ArUco tag (e.g. an oven): everything is stored relative to the tag, so it follows the
           station wherever the MiR parks. Optionally linked to an oven in config.OVENS for door control.
  pour     a pour spot (e.g. a plate at the end station): a station with an approach and a tilted POUR pose instead
           of a grasp. Several pour spots can share one tag.
  slot     a crucible holder on the MiR deck (under a dispenser): fixed to the arm, stored in the arm's base frame,
           no tag or camera.

A crucible is never tilted while held: transfer() and pour() measure the station first with an empty gripper (tilting
is fine then), check and level the whole carry route, and only then close the gripper. While holding, the arm makes
straight moves only, between poses whose tool axis points straight down - so it stays level all the way."""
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


def tilt(T):
    """Angle in degrees between the tool axis and straight down."""
    return float(np.degrees(np.arccos(np.clip(-T[2, 2], -1, 1))))


def level(T, what):
    """T with the tool axis exactly straight down, same position and same turn about the vertical. Refuses poses
    tilted more than config.LEVEL_TOL (taught badly: re-teach that pose level)."""
    if tilt(T) > config.LEVEL_TOL:
        raise RuntimeError(f"{what} is tilted {tilt(T):.0f} deg - more than {config.LEVEL_TOL} deg, so the crucible "
                           f"can't be carried there level. Re-teach it with the gripper pointing straight down")
    x = T[:3, 0].copy()
    x[2] = 0
    if np.linalg.norm(x) < 1e-6:          # tool x straight up/down can't happen within LEVEL_TOL; safety net
        x = np.array([1.0, 0, 0])
    x /= np.linalg.norm(x)
    z = np.array([0, 0, -1.0])
    L = np.eye(4)
    L[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    L[:3, 3] = T[:3, 3]
    return L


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
        """Joint move to a pose saved with save_pose (fixed relative to the MiR: home, search, ...)."""
        self.move("moveJ", load("poses")[name], config.JSPEED, config.JACC, name)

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
    def search(self):
        """Go to the search pose (one for all stations, fixed to the arm)."""
        if "search" not in load("poses"):
            raise RuntimeError("no 'search' pose yet - set it first (Setup: Set search pose)")
        self.go("search")

    def teach(self, name, tag_id=None, oven=None, pour=False):
        """Station (tag_id given): from the search pose, a close view of the tag, (door: a CLEAR pose out of
        the door's way, then the door opens), waypoints on the way in, the approach straight above the spot and the
        grasp pose (pour spot: a level approach above the plate and the tilted POUR pose) - all relative to the tag.
        Slot (tag_id None): waypoints, approach and grasp in the arm's base frame - no search, tag or camera.
        oven: name in config.OVENS whose door is opened/closed around this station, or None (door always open)."""
        if (oven or pour) and tag_id is None:
            raise ValueError("door control and pour spots need a station (a tag), not a slot")
        door = Oven(oven) if oven else None  # unknown name: fails here, before anything moves
        T_bt, tag_view, q_view = np.eye(4), None, None
        rel = lambda T=None: (inv(T_bt) @ (self.tcp() if T is None else T)).tolist()
        joints = lambda: list(self.r.getActualQ())  # stored so runs use the same arm configuration as taught
        if tag_id is not None:
            self.search()
            self.locate(tag_id)  # the MiR must be parked so the tag is in view from the search pose
            self.freedrive("CLOSE view: camera ~20-30 cm from the tag, roughly straight on." +
                           (" The door must be closed." if door else ""))
            T_bt = self.locate(tag_id)
            tag_view, q_view = rel(), joints()
        tag_clear, q_clear, path, path_q = None, None, [], []
        if door:
            self.freedrive("CLEAR pose: move the arm out of the way of the opening door (the camera doesn't need to "
                           "see anything here). The door opens after this.")
            tag_clear, q_clear = rel(), joints()
            door.open(self.log)
        while self.freedrive(f"WAYPOINT {len(path) + 1} on the way in, gripper pointing straight down (the crucible "
                             f"is carried through it). Continue = save this point, Done = no more waypoints "
                             f"(doesn't save).") != "done":
            if tilt(self.tcp()) > config.LEVEL_TOL:
                self.log(f"   not saved: gripper tilted {tilt(self.tcp()):.0f} deg - point it straight down")
                continue
            path.append(rel())
            path_q.append(joints())
            self.log(f"   waypoint {len(path)} saved")
        if pour:
            self.freedrive("APPROACH above the plate: gripper pointing straight down, as if holding the crucible.")
            T_app, q_app = self.tcp(), joints()
            level(T_app, "the approach")
            self.freedrive("POUR pose: tilt the crucible over the plate, as far as needed to pour.")
            entry = {"pour": True, "tag_approach": rel(T_app), "q_approach": q_app, "tag_pour": rel(),
                     "q_pour": joints()}
            self.log(f"   pour tilt {tilt(self.tcp()):.0f} deg")
        else:
            self.freedrive("Pick/place APPROACH: straight above the crucible spot, gripper pointing straight down.")
            T_app = self.tcp()
            level(T_app, "the approach")
            self.freedrive("GRASP pose: lower straight down onto the crucible spot.")
            T_grasp, q_grasp = self.tcp(), joints()
            level(T_grasp, "the grasp pose")
            height = T_app[2, 3] - T_grasp[2, 3]
            sideways = np.linalg.norm(T_app[:2, 3] - T_grasp[:2, 3]) * 1000
            if height < 0.005:
                raise RuntimeError("the approach must be above the grasp pose - nothing saved")
            if sideways > 5:
                self.log(f"   note: approach was {sideways:.0f} mm off to the side - it will go straight down instead")
            entry = {"approach_height": float(height), "tag_grasp": rel(), "q_grasp": q_grasp}
            self.log(f"   approach {height * 100:.1f} cm above the grasp pose")
        targets = load("targets")
        targets[name] = {"tag": tag_id, "oven": oven, "mission": targets.get(name, {}).get("mission"),  # keep on re-teach
                         "base_tag": T_bt.tolist(), "tag_view": tag_view, "tag_clear": tag_clear, "path": path,
                         "q_view": q_view, "q_clear": q_clear, "path_q": path_q, **entry}
        save("targets", targets)
        self.log(f"   {len(path)} waypoints")
        if door:
            self.log("   oven door left open - jog the arm out before closing it")

    @staticmethod
    def tag(t):
        """The target's tag id, or None for a slot. Old multi-tag targets stored a list under 'tags'."""
        return t["tags"][0] if t.get("tags") else t.get("tag")

    @staticmethod
    def oven_of(t):
        """Name of the oven whose door this target controls, or None. Targets taught with the single-oven MVP3
        version stored "door": true - that was the first oven in config.OVENS."""
        return t.get("oven") or (next(iter(config.OVENS)) if t.get("door") else None)

    def find(self, name):
        """Search pose, find the tag, then refine from the taught close view; returns the tag pose in the base frame.
        Wherever the MiR parked: if the tag is seen, it tries (a pose out of reach stops the move)."""
        t = load("targets")[name]
        self.search()
        T_bt = self.locate(self.tag(t))
        self.log("   tag found: " + parking(np.array(t["base_tag"]), T_bt))
        self.goto(T_bt @ np.array(t["tag_view"]), t.get("q_view"), config.SPEED * 3, "close view")
        return self.locate(self.tag(t))                                 # fine, same view as when taught

    def route(self, t, T_bt):
        """A target's poses in the base frame: clear pose (or None), waypoints, approach, grasp (or None for pour)."""
        clear = T_bt @ np.array(t["tag_clear"]) if t.get("tag_clear") else None
        path = [T_bt @ np.array(P) for P in t.get("path", [])]
        if t.get("pour"):
            return clear, path, T_bt @ np.array(t["tag_approach"]), None
        grasp = T_bt @ np.array(t["tag_grasp"])
        pre = grasp.copy()
        pre[2, 3] += t.get("approach_height", config.APPROACH)  # straight above in the base frame: vertical gripper
        return clear, path, pre, grasp

    def reach(self, t, T_bt, action, flat=False):
        """Empty gripper: waypoints -> approach -> straight down -> action -> straight up (taught configuration).
        flat: approach and grasp exactly level, so the gripper is level when it closes on the crucible."""
        _, path, pre, grasp = self.route(t, T_bt)
        if flat:
            pre, grasp = level(pre, "the approach"), level(grasp, "the grasp pose")
        for i, (P, q) in enumerate(zip(path, t.get("path_q") or [None] * len(path))):
            self.goto(P, q, config.SPEED * 3, f"waypoint {i + 1}")
        self.goto(pre, t.get("q_grasp"), config.SPEED * 2, "approach")
        self.move("moveL", to_pose(grasp), config.SPEED, config.ACC, "grasp pose")
        action()
        self.move("moveL", to_pose(pre), config.SPEED, config.ACC, "back up")
        return path

    def _run(self, name, action):
        """Plain pick/place (debugging): NOT kept level. (station: search, close view) -> (door: clear pose, open
        door) -> waypoints -> approach -> straight down -> action -> straight up -> waypoints backwards -> (door: clear
        pose, close door). The caller then goes home."""
        t = load("targets")[name]
        if t.get("pour"):
            raise RuntimeError(f"'{name}' is a pour spot - use pour")
        oven = Oven(self.oven_of(t)) if self.oven_of(t) else None      # unknown oven: fails before moving
        T_bt = np.eye(4) if self.tag(t) is None else self.find(name)  # with a door: measured while still closed
        clear = self.route(t, T_bt)[0]
        if clear is not None:
            self.goto(clear, t.get("q_clear"), config.SPEED * 3, "clear pose")
        if oven:
            oven.open(self.log)
        path = self.reach(t, T_bt, action)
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

    # ---- carrying a crucible level ----
    def carry(self, poses):
        """Straight moves only through already-levelled (pose, name) pairs: the crucible stays level."""
        for T, what in poses:
            self.move("moveL", to_pose(T), config.SPEED * 2, config.ACC, f"{what} (carrying)")

    def _prepare(self, names):
        """Measure the one station among names (empty gripper, tilt allowed) -> ({name: T_bt}, oven or None, clear)."""
        targets = load("targets")
        for n in names:
            if n not in targets:
                raise RuntimeError(f"no taught target '{n}'")
        stations = [n for n in names if self.tag(targets[n]) is not None]
        if len(stations) > 1:
            raise RuntimeError("a crucible goes between a slot on the MiR and one station, not two stations")
        T = {n: np.eye(4) for n in names}
        oven, clear = None, None
        for n in stations:
            t = targets[n]
            oven = Oven(self.oven_of(t)) if self.oven_of(t) else None
            T[n] = self.find(n)                        # measure first, with an empty gripper
            clear = self.route(t, T[n])[0]
        q = [targets[n].get("q_grasp") or targets[n].get("q_approach") for n in names]
        if all(x is not None for x in q) and not same_config(q[0], q[1]):
            raise RuntimeError(f"{names[0]} and {names[1]} were taught in different arm configurations - straight "
                               f"carrying moves can't switch between them. Re-teach one in the other's configuration")
        return targets, T, oven, clear

    def _carry_route(self, t_from, T_from, t_to, T_to, names):
        """Level poses from just above the pick spot to the place/pour approach (or down onto the place spot)."""
        _, p_from, pre_from, _ = self.route(t_from, T_from)
        _, p_to, pre_to, grasp_to = self.route(t_to, T_to)
        a, b = names
        poses = [(pre_from, f"{a} approach")] + [(P, f"{a} waypoint {i + 1}") for i, P in reversed(list(enumerate(p_from)))]
        poses += [(P, f"{b} waypoint {i + 1}") for i, P in enumerate(p_to)] + [(pre_to, f"{b} approach")]
        if grasp_to is not None:
            poses.append((grasp_to, f"{b} place pose"))
        return [(level(T, what), what) for T, what in poses]  # all checked before the gripper closes

    def transfer(self, src, dst):
        """Crucible from src to dst (a slot on the MiR and a station, either way) without tilting it."""
        targets, T, oven, clear = self._prepare([src, dst])
        route = self._carry_route(targets[src], T[src], targets[dst], T[dst], (src, dst))
        if oven:                                       # open the door with the arm out of its way
            if clear is not None:
                self.goto(clear, targets[dst if self.tag(targets[dst]) is not None else src].get("q_clear"),
                          config.SPEED * 3, "clear pose")
            oven.open(self.log)
        if self.tag(targets[src]) is None and "home" in load("poses"):
            self.go("home")                            # from the station's close view to the slot side, empty
        self.gripper(close=False)
        self.reach(targets[src], T[src], lambda: self.gripper(close=True), flat=True)   # picked, at src approach
        self.carry(route[1:])                          # route[0] is src approach: already there
        self.gripper(close=False)
        _, p_to, pre_to, _ = self.route(targets[dst], T[dst])
        self.move("moveL", to_pose(pre_to), config.SPEED, config.ACC, "back up")
        for i, P in reversed(list(enumerate(p_to))):  # empty again: back out the way it came
            self.move("moveL", to_pose(P), config.SPEED * 3, config.ACC, f"waypoint {i + 1}")
        if oven:
            if self.tag(targets[dst]) is not None and clear is not None:
                self.move("moveL", to_pose(clear), config.SPEED * 3, config.ACC, "clear pose")
            oven.close(self.log)                       # fetching: closed with the crucible already in its slot

    def pour(self, slot, spot):
        """Crucible from its slot to a pour spot, pour (tilted on purpose), back level, and into its slot again."""
        targets, T, _, _ = self._prepare([slot, spot])
        t_slot, t_spot = targets[slot], targets[spot]
        if not t_spot.get("pour"):
            raise RuntimeError(f"'{spot}' is not a pour spot")
        there = self._carry_route(t_slot, T[slot], t_spot, T[spot], (slot, spot))
        back = [(level(P, f"{spot} waypoint"), f"{spot} waypoint") for P in reversed(self.route(t_spot, T[spot])[1])]
        _, p_slot, pre_slot, g_slot = self.route(t_slot, T[slot])
        back += [(level(P, f"{slot} waypoint {i + 1}"), f"{slot} waypoint {i + 1}") for i, P in enumerate(p_slot)]
        back += [(level(pre_slot, f"{slot} approach"), f"{slot} approach"), (level(g_slot, f"{slot} place pose"), f"{slot} place pose")]
        pour_pose = T[spot] @ np.array(t_spot["tag_pour"])
        if "home" in load("poses"):
            self.go("home")
        self.gripper(close=False)
        self.reach(t_slot, T[slot], lambda: self.gripper(close=True), flat=True)
        self.carry(there[1:])
        self.move("moveL", to_pose(pour_pose), config.SPEED, config.ACC, "pour")   # the only tilt
        time.sleep(config.POUR_TIME)
        self.carry([there[-1]] + back)                 # level again over the plate, then home to the slot
        self.gripper(close=False)
        self.move("moveL", to_pose(pre_slot), config.SPEED, config.ACC, "back up")
        for i, P in reversed(list(enumerate(p_slot))):
            self.move("moveL", to_pose(P), config.SPEED * 3, config.ACC, f"waypoint {i + 1}")
