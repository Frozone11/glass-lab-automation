"""Forward the MiR100 pose from rosbridge to MQTT for Visual Components."""
import json, math, time
import roslibpy                    # pip install roslibpy paho-mqtt
import paho.mqtt.client as mqtt

MIR_IP = "192.168.12.20"
BROKER = "localhost"               # mosquitto on the NUC
TOPIC = "glaslab/mir/pose"

mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
mq.connect(BROKER)
mq.loop_start()                    # reconnects in the background

def on_pose(m):
    p = m.get("pose", m)           # works for both Pose and PoseStamped
    q = p["orientation"]
    yaw = math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2))
    msg = {"x": p["position"]["x"], "y": p["position"]["y"],   # metres, MiR map frame
           "theta": math.degrees(yaw), "t": time.time()}
    mq.publish(TOPIC, json.dumps(msg), retain=True)

# shortcut: /robot_pose is ~10 Hz; if the shadow looks jerky, add /odom deltas between poses for 20+ Hz
ros = roslibpy.Ros(host=MIR_IP, port=9090)  # roslibpy reconnects by itself
ros.run()
roslibpy.Topic(ros, "/robot_pose", ros.get_topic_type("/robot_pose")).subscribe(on_pose)
while True:                        # ros.run() already runs the loop in a background thread
    time.sleep(1)
