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
oven.py          oven doors (same ESP32 firmware/API as MVP2), ovens listed in config.OVENS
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
`OVENS` (name -> address and key of each oven with door control), `MIR_IP` / `MIR_USER` / `MIR_PASSWORD`.

## Use
Open http://<NUC-IP>:8000 (http://192.168.12.18:8000 on the MiR network). When a step needs you, the bar at the
top shows what to do: move the arm with the pendant, then **Continue**. **Done** ends a loop (calibration captures,
waypoints). **STOP** (or Esc) pauses the MiR, halts the arm and stops all oven doors - the E-stop is still the real one.

**Setup tab, once:**
1. Camera calibration: chessboard, ~20 captures (error < 0.5 px)
2. Hand-eye calibration: chessboard fixed on the MiR, the arm moves by itself from `board_view` (asked the first time)
3. Set `home` (tucked in, the MiR only drives from here) and `search` (one view out over the side of the MiR, used
   to find every station's tag). Every saved pose has a **Go** button.
4. Teach targets:
   - **Station** (an oven, a table): park the MiR so its tag is in view from `search`. Teach asks for a close view,
     waypoints, the approach straight above the spot and the grasp. Stored relative to the tag, so it follows the
     station wherever the MiR parks. Pick an oven under **Door control** (from `config.OVENS`): then a clear pose
     is taught too, and that oven's door opens/closes around every pick/place. With "none" the oven is treated as always open.
   - **Slot** (crucible holder on the MiR): no tag. Teach asks for waypoints, approach and grasp, stored in the arm's
     own frame. Re-teach if the holder or the arm is moved on the MiR.

**Recipes** (Recipes tab, steps or text), one command per line:

| Command | Example |
|---|---|
| `mir MISSION` | `mir go to oven1` (a mission from the MiR web interface; the arm goes home first) |
| `pick TARGET` / `place TARGET` | `pick slot1`, `place oven1` (the arm goes home afterwards) |
| `heat SLOT OVEN TIME TEMP` | `heat slot1 oven1 10m 1250`: oven to 1250 °C, crucible in, back when the time is up |
| `home` | arm to the home pose |
| `gripper open` / `gripper close` | |
| `door OVEN open` / `door OVEN close` | `door oven2 open` (an oven in `config.OVENS`) |
| `wait TIME` | `wait 30`, `wait 5m` |
| `pause [message]` | waits for Continue |
| `say message` | note in the log |
| `status` | MiR and oven status in the log |

**Heat queue:** consecutive `heat` lines run as one queue. Crucibles ride in their slots on the MiR, each oven
holds one at a time, and a crucible whose time is up is always fetched first, before anything else is loaded.
The oven's temperature is set (button presses, `OVEN_TEMP_STEP` °C each, checked afterwards) when its crucible is
loaded, so the station must be linked to an oven. The clock starts when the crucible is placed; the log shows the actual time in the oven. The MiR drives with the
station's **MiR mission**: set it (or change it any time, no re-teaching) in Setup's target list.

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
