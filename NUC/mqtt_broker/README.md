# MiR pose → MQTT

Publishes the MiR100's position so Visual Components can show it live in the digital shadow.

```
MiR (rosbridge :9090, /robot_pose ~10 Hz)
   └─> mir_pose_mqtt.py  (runs on the NUC as service `mir-pose`)
         └─> Mosquitto broker on the NUC (:1883)
               └─> Visual Components (subscribes to glaslab/mir/pose)
```

## Message

Topic: `glaslab/mir/pose` (retained, so new subscribers get the last pose straight away)

```json
{"x": 12.34, "y": 5.67, "theta": 90.0, "t": 1764680000.0}
```

| Field | Unit | Meaning |
|-------|------|---------|
| `x`, `y` | metres | Position in the MiR map frame |
| `theta` | degrees | Heading in the MiR map frame |
| `t` | Unix seconds | Time the NUC received the pose |

## Files

| File | What |
|------|------|
| `mir_pose_mqtt.py` | Subscribes to `/robot_pose` over rosbridge, publishes to MQTT |
| `mir-pose.service` | systemd service that runs the script on boot |
| `mosquitto-lan.conf` | Broker config so other PCs can connect |

Settings (MiR IP, broker, topic) are the constants at the top of `mir_pose_mqtt.py`.

## Install on the NUC

Run from inside this folder (`cd .../NUC/mqtt_broker`).

1. **Install the broker**
   ```
   sudo apt install mosquitto mosquitto-clients
   sudo cp mosquitto-lan.conf /etc/mosquitto/conf.d/lan.conf
   sudo systemctl restart mosquitto
   ```

2. **Make the Python environment**
   ```
   python3 -m venv .venv
   .venv/bin/pip install roslibpy paho-mqtt
   ```

3. **Fill in the service file.** Open `mir-pose.service` and replace `CHANGE_ME_USER` with the NUC user (`whoami`) and `/CHANGE_ME/NUC/mqtt_broker` with this folder's path (`pwd`), in both places.

4. **Install and start the service**
   ```
   sudo systemctl link "$(pwd)/mir-pose.service"
   sudo systemctl enable --now mir-pose
   ```

5. **Check it works**
   ```
   systemctl status mir-pose                          # should say active (running)
   mosquitto_sub -h localhost -t glaslab/mir/pose -v  # should print poses ~10 times/s
   ```

## Connect Visual Components

1. Connectivity tab → add **MQTT Client** → Host `192.168.12.18` (the NUC), Port `1883`, no auth/TLS → Test Connection → Save → Connect.
2. **Sub/Pub** → **+** → topic `glaslab/mir/pose`, message template:
   ```json
   {"x": 0.0, "y": 0.0, "theta": 0.0, "t": 0.0}
   ```
   If the confirm button is off-screen, the window is too tall for the display scaling: maximise it or set Windows scaling to 100%.
3. Map the MiR component's `TransformationInReference` to:
   ```
   @Array(Payload.x*1000, Payload.y*1000, 0, 0, 0, Payload.theta)
   ```
   (VC uses mm.) Put a reference frame at the MiR map origin in the layout so the two frames line up.

## Day-to-day

| Task | Command |
|------|---------|
| Live log | `journalctl -u mir-pose -f` |
| Restart after code change | `sudo systemctl restart mir-pose` |
| After changing the `.service` file | `sudo systemctl daemon-reload && sudo systemctl restart mir-pose` |
| Stop | `sudo systemctl stop mir-pose` |

## Troubleshooting

- **No messages in `mosquitto_sub`:** check `journalctl -u mir-pose` and that the MiR is reachable (`ping 192.168.12.20`).
- **VC can't connect:** from the VC PC run `Test-NetConnection 192.168.12.18 -Port 1883` in PowerShell. If it fails, check both PCs are on the MiR network and the NUC firewall (`sudo ufw allow 1883`).
- **Pose jerky:** `/robot_pose` is ~10 Hz. Faster needs `/odom` blended in (see the comment in the script).
