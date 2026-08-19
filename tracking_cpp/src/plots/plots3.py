#!/usr/bin/env python3


# tracking error plot --
import rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
import numpy as np
import matplotlib.pyplot as plt

# bag_path = "your_bag_name"
# bag_path = "/home/fatima/Desktop/paper/rosbags/following/following.db3"  # path to your bag folder
bag_path = "/home/fatima/Desktop/paper2/record_20260302_140605_BOTSORT/record_20260302_140605_0-005.db3"  # path to your bag folder

desired_size = 18.0

storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
converter_options = rosbag2_py.ConverterOptions("", "")

reader = rosbag2_py.SequentialReader()
reader.open(storage_options, converter_options)

topic_types = reader.get_all_topics_and_types()
type_map = {t.name: t.type for t in topic_types}
msg_type = get_message(type_map["/follow_target/plots"])

timestamps = []
range_errors = []
lateral_errors = []

while reader.has_next():
    topic, data, t = reader.read_next()
    if topic == "/follow_target/plots":
        msg = deserialize_message(data, msg_type)
        if msg.mode == "follow":
            ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            timestamps.append(ts)
            range_errors.append(abs(msg.size_error) / desired_size * 100)
            lateral_errors.append(np.sqrt(msg.pixel_error_x**2 + msg.pixel_error_y**2))

# normalize time to start at 0
timestamps = np.array(timestamps)
timestamps -= timestamps[0]

# --- Plot ---
fig,ax1 = plt.subplots(1, 1, figsize=(10, 6), sharex=True)

ax1.plot(timestamps, range_errors, color='steelblue', linewidth=1.0)
ax1.axhline(y=np.mean(range_errors), color='red', linestyle='--', linewidth=1.0, label=f'Mean: {np.mean(range_errors):.1f}%')
ax1.set_xlabel('Time (s)')
ax1.set_ylabel('Tracking Error (%)')
ax1.set_title('Tracking Error Over Time')
ax1.legend()
ax1.grid(True, alpha=0.3)

# ax2.plot(timestamps, lateral_errors, color='darkorange', linewidth=1.0)
# ax2.axhline(y=np.mean(lateral_errors), color='red', linestyle='--', linewidth=1.0, label=f'Mean: {np.mean(lateral_errors):.1f} px')
# ax2.set_ylabel('Lateral Error (px)')
# ax2.set_xlabel('Time (s)')
# ax2.legend()
# ax2.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig('tracking_error.png', dpi=150, bbox_inches='tight')
plt.show()