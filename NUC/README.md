# GlasLab MVP3 control (NUC)

MVP3: the MiR drives around with the UR5, which picks and places crucibles using ArUco tags. Runs on the NUC on the
MiR (the wrist camera is plugged in there) and is used from a web page, like MVP2.

```
web.py           web server + the page's API, live camera, Update button (python web.py)
main.py          recipes: commands, checking, running (like MVP2's main.py)
web/index.html   the page: Run, Recipes, Manual control, Setup, Logs
config.py        all settings (IPs, camera, tag size, gripper outputs, speeds, oven, port)
ur5/arm.py       UR5: poses, gripper, automatic hand-eye, teach/pick/place for stations and slots
ur5/vision.py    camera, ArUco/chessboard detection, transform math, hand-eye solver
mir.py           MiR100 REST API: status, missions, pause/continue
oven.py          door of the one controlled oven (same ESP32 firmware/API as MVP2)
tests/           offline tests (fake robot, camera, MiR, oven):  python -m pytest
glaslab.service  starts web.py on boot
mqtt_broker/     separate service: MiR pose to MQTT for Visual Components
~/glaslab-data/  calibration, taught poses, recipes and logs - per device, not in git
```

## Setup
```bash
uv venv --python 3.12 && source .venv/bin/activate
uv pip install -r requirements.txt
python -m pytest
```
Edit `config.py`: `ROBOT_IP`, `CAM`, `TAG_SIZE` and `SQUARE` (measured), `GRIP_OPEN_DO` / `GRIP_CLOSE_DO`,
`OVEN_HOST` / `OVEN_KEY` (the oven with door control), `MIR_IP` / `MIR_USER` / `MIR_PASSWORD`.

## Use
Open http://<NUC-IP>:8000 (http://192.168.12.18:8000 on the MiR network). When a step needs you, the bar at the
top shows what to do: move the arm with the pendant, then **Continue**. **Done** ends a loop (calibration captures,
waypoints). **STOP** (or Esc) pauses the MiR, halts the arm and stops the oven door - the E-stop is still the real one.

**Setup tab, once:**
1. Camera calibration: chessboard, ~20 captures (error < 0.5 px)
2. Hand-eye calibration: chessboard fixed on the MiR, the arm moves by itself from `board_view` (asked the first time)
3. **Search poses**: Set look left and Set look right (`search_left` / `search_right`), a view out over each side of
   the MiR, used to find the tags of the stations on that side. Then set `home` (tucked in, the MiR only drives
   from here). The arm only ever enters a search pose from `home`, never straight from one side to the other.
   Stations taught with the old single `search` pose must be re-taught with a side.
4. Teach targets:
   - **Station** (an oven, a table): pick which side of the MiR it is on, and park so its tag is in view from that
     side's search pose. Every pick/place there starts from it. Teach asks for a close view,
     waypoints, the approach straight above the spot and the grasp. Stored relative to the tag, so it follows the
     station wherever the MiR parks. Tick **Door control** for the oven in `config.py`: then a clear pose is taught
     too, and the door opens/closes around every pick/place. Without it the oven is treated as always open.
   - **Slot** (crucible holder on the MiR): no tag. Teach asks for waypoints, approach and grasp, stored in the arm's
     own frame. Re-teach if the holder or the arm is moved on the MiR.

**Recipes** (Recipes tab, steps or text), one command per line:

| Command | Example |
|---|---|
| `mir MISSION` | `mir go to oven1` (a mission from the MiR web interface; the arm goes home first) |
| `pick TARGET` / `place TARGET` | `pick slot1`, `place oven1` (the arm goes home afterwards) |
| `home` | arm to the home pose |
| `gripper open` / `gripper close` | |
| `door open` / `door close` | the controlled oven |
| `wait TIME` | `wait 30`, `wait 5m` |
| `pause [message]` | waits for Continue |
| `say message` | note in the log |
| `status` | MiR and oven status in the log |

The whole recipe is checked (targets taught, missions exist, home pose saved) before anything moves.
Every command also works by hand in Manual control.

## Run on boot and update
```bash
sudo cp glaslab.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now glaslab
```
After that, push to the branch the NUC has checked out and press **Update from git** (Setup tab): it pulls and
restarts. Taught poses, recipes and logs are in `~/glaslab-data`, so an update never touches them.
Console logs: `journalctl -u glaslab -f`. The service assumes user `robotlab` and the repo in
`~/glass-lab-automation`; edit `glaslab.service` if that differs.

The oven door state is stored by the ESP32, not measured. If a door move is interrupted (STOP also stops the door),
the state becomes `unknown`: bring the door back to fully closed with the raw stepper controls at
`http://<ESP32 IP>/debug` before running again.
