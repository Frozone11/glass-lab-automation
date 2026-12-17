# GlasLab MVP4 control (NUC)

MVP4: the MiR carries two crucibles, each in a slot under its own powder dispenser. The UR5 moves them into two
ovens (one real, one simulated - same API) and pours them out on plates at the end station. Recipes say what happens
to each crucible; the planner runs them in parallel. Runs on the NUC on the MiR, used from a web page.

Pages: the **developer page** (`/` and `/dev`) does everything. The lab-user page and Morten's page come later as
trimmed views of the same server.

```
web.py           web server + API, live camera, MiR map, Update button (python web.py)
main.py          crucible recipes: checking, the planner, the saved crucible state (plant)
web/index.html   developer page: Run, Process, Recipes, Manual control, Setup, Logs
config.py        all settings (IPs, camera, tag size, gripper, speeds, ovens, dispensers, crucibles)
ur5/arm.py       UR5: poses, gripper, hand-eye, teaching, and carrying crucibles level
ur5/vision.py    camera, ArUco/chessboard detection, transform math, hand-eye solver
mir.py           MiR100 REST API: status + position, missions, map, pause/continue
oven.py          oven doors and temperature (ESP32, same firmware/API as MVP2)
dispenser.py     the dual dispenser ESP32 (/pulse1, /pulse2)
tests/           offline tests (fake robot, camera, MiR, ovens, dispenser):  python -m pytest
glaslab.service  starts web.py on boot
mqtt_broker/     separate service: MiR pose to MQTT for Visual Components
~/glaslab-data/  calibration, taught poses, recipes, logs, crucible state - per device, not in git
```

## Setup
```bash
uv venv --python 3.12 && source .venv/bin/activate
uv pip install -r requirements.txt
python -m pytest
```
Edit `config.py`: `ROBOT_IP`, `CAM`, `TAG_SIZE` and `SQUARE`, gripper outputs, `OVENS` (each oven's address + key),
`DISPENSER_HOST`, `CRUCIBLES` (crucible name -> dispenser channel + its slot), `MG_PER_PULSE`, MiR address and login.

## Teaching (Setup tab)
1. Camera calibration, then automatic hand-eye calibration.
2. Set `home` (tucked in; the MiR only drives from here) and `search` (sees the station tags).
3. Teach targets:
   - **Slots** `slot1`, `slot2`: the crucible holders under the dispensers. Fixed to the arm, no tag.
   - **Ovens** (station + Door control = the oven in `config.OVENS`): close view, clear pose, waypoints, approach,
     grasp - stored relative to the oven's tag.
   - **Pour spots** `plate1`, `plate2`: both on the end station's one tag. Close view, waypoints, a level approach
     above the plate, then the tilted POUR pose.
4. Give every station and pour spot its **MiR mission** in the target list.

Waypoints, approaches and grasp poses must be taught with the gripper pointing straight down (within `LEVEL_TOL`,
5 deg); they are straightened exactly when used. A tilted waypoint is not saved.

## Never tilting the crucible
Load, fetch and pour all work like this:
1. With an **empty gripper**, the arm goes to the search pose and the station's close view and measures the tag (tilting
   is fine here). Oven: clear pose, door opens.
2. The whole carry route is levelled and checked **before** the gripper closes. A tilted pose, or slot and station
   taught in different arm configurations, stops it here - the crucible is still safely in its place.
3. The gripper goes down level, closes, and from then on the arm makes **straight moves only** between level poses -
   so the crucible stays level all the way. The only tilt is the POUR pose itself.

Plain `pick` / `place` (Manual, debugging) do not keep the crucible level.

## Recipes
One program per crucible:
```
crucible 1
  dispense 5            # pulses, ~1.2 g each - the crucible stays in its slot
  heat oven1 10m 1250   # oven to 1250 °C, crucible in, fetched when 10 min are up
  pour plate1           # pour out on plate 1, back to its slot
crucible 2
  dispense 4
  heat oven2 15m 900
  pour plate2
```
The planner: (1) a crucible whose time is up is always fetched first; (2) otherwise the next step of the first crucible
that can go on (an oven holds one crucible at a time); (3) otherwise it waits. Crucibles are assumed empty at the
start and must be in their slots. The whole recipe is checked first: targets taught, missions set, ovens linked.

**Process tab** (what Morten's page will show): each crucible's place, powder in it, temperature, time left, history
of heats (actual vs. planned); the MiR's live position on its own map.

## Crucible state
Where each crucible is and how much is in it is saved in `~/glaslab-data/plant.json` on every change. If a move
fails halfway, the crucible shows **CHECK BY HAND** and nothing moves it until someone puts it right and uses
**Mark** (and **Empty**) in Manual control.

## Run on boot and update
```bash
sudo cp glaslab.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now glaslab
```
Push to the branch the NUC has checked out and press **Update from git** (Setup tab). Console logs:
`journalctl -u glaslab -f`.
