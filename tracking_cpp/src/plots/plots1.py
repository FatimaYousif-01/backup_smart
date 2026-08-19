#!/usr/bin/env python3

# table data
import rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
import numpy as np

# bag_path = "your_bag_name"
bag_path = "/home/fatima/Desktop/paper2/record_20260302_135616_GOOD_BUT/record_20260302_135616_0-002.db3"  # path to your bag folder


storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
converter_options = rosbag2_py.ConverterOptions("", "")

reader = rosbag2_py.SequentialReader()
reader.open(storage_options, converter_options)

topic_types = reader.get_all_topics_and_types()
type_map = {t.name: t.type for t in topic_types}

msg_type = get_message(type_map["/follow_target/plots"])

follow_timestamps = []
all_msgs = []

while reader.has_next():
    topic, data, t = reader.read_next()
    if topic == "/follow_target/plots":
        msg = deserialize_message(data, msg_type)
        all_msgs.append(msg)
        if msg.mode == "follow":
            ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            follow_timestamps.append(ts)

if not all_msgs:
    print("No messages found on /follow_target/plots")
    exit()

# --- Time: from first to last message overall ---
first_ts = all_msgs[0].header.stamp.sec + all_msgs[0].header.stamp.nanosec * 1e-9
last_ts  = all_msgs[-1].header.stamp.sec + all_msgs[-1].header.stamp.nanosec * 1e-9
total_time = last_ts - first_ts

# --- Visual accuracy: value from last message (running total, so last = final) ---
# visual_accuracy = all_msgs[-1].visual_accuracy
# follow_msgs = [m for m in all_msgs if m.mode == "follow"]

# if follow_msgs:
#     visual_accuracy = 100.0 * sum(m.has_detection for m in follow_msgs) / len(follow_msgs)
# else:
#     visual_accuracy = 0.0

tracking_msgs = [
    m for m in all_msgs
    if m.mode in ("follow", "hover", "search")
]

if tracking_msgs:
    visual_accuracy = 100.0 * sum(m.has_detection for m in tracking_msgs) / len(tracking_msgs)
else:
    visual_accuracy = 0.0

# --- FPS: computed from ground-truth timestamps of follow-mode frames only ---
if len(follow_timestamps) > 1:
    follow_timestamps = np.array(sorted(follow_timestamps))
    diffs = np.diff(follow_timestamps)
    fps = 1.0 / np.mean(diffs)
else:
    fps = 0.0
    print("Warning: not enough follow-mode frames to compute FPS")

# --- Controller error: raw pixel Euclidean error, follow mode only ---
# pixel_errors = []
# for msg in all_msgs:
#     # if msg.mode == "follow":
#     err_x = msg.pixel_error_x
#     err_y = msg.pixel_error_y
#     pixel_errors.append(np.sqrt(err_x**2 + err_y**2))

# mean_pixel_error = np.mean(pixel_errors) if pixel_errors else 0.0


# desired_size = 28.0  # whatever your YAML value is

# size_errors = []
# for msg in all_msgs:
#     if msg.mode == "follow":
#         size_errors.append(abs(msg.size_error) / desired_size)

# mean_range_error = np.mean(size_errors) * 100  # as percentage
# print(f"Mean range error: {mean_range_error:.1f} %")


desired_size = 28.0

size_errors_raw = []
size_errors_norm = []

for msg in all_msgs:
    if msg.mode == "follow":
        raw = abs(msg.size_error)
        size_errors_raw.append(raw)
        size_errors_norm.append(raw / desired_size * 100)


# --- Print results ---

print("=" * 45)
print(f"Mean range error (raw):        {np.mean(size_errors_raw):.1f} px")
print(f"Mean range error (normalized): {np.mean(size_errors_norm):.1f} %")
print(f"Std range error (raw):         {np.std(size_errors_raw):.1f} px")

print(f"  Total time:           {total_time:.1f} s")
print(f"  Visual accuracy:      {visual_accuracy:.1f} %")
print(f"  FPS (follow mode):    {fps:.1f} Hz")
# print(f"  Controller error:     {mean_pixel_error:.1f} px")
# print(f"  Mean range error:     {mean_range_error:.1f} %")
print("=" * 45)

# --------------------------------------------------------------------

# #!/usr/bin/env python3
# import rclpy
# from rclpy.serialization import deserialize_message
# from rosidl_runtime_py.utilities import get_message
# import rosbag2_py
# import numpy as np

# bag_path = "/home/fatima/Desktop/paper/rosbags/target_center/target_centering.db3"  # path to your bag folder

# storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
# converter_options = rosbag2_py.ConverterOptions("", "")

# reader = rosbag2_py.SequentialReader()
# reader.open(storage_options, converter_options)

# topic_types = reader.get_all_topics_and_types()
# type_map = {t.name: t.type for t in topic_types}

# msg_type = get_message(type_map["/follow_target/plots"])

# elapsed_times = []
# visual_accuracies = []
# fps_values = []
# controller_errors = []

# while reader.has_next():
#     topic, data, t = reader.read_next()
#     if topic == "/follow_target/plots":
#         msg = deserialize_message(data, msg_type)
#         elapsed_times.append(msg.elapsed_time)
#         visual_accuracies.append(msg.visual_accuracy)
#         fps_values.append(msg.fps)
#         controller_errors.append(msg.controller_error)

# # Summary stats
# print(f"Total time:        {max(elapsed_times):.1f} s")
# print(f"Visual accuracy:   {np.mean(visual_accuracies):.1f} %")
# print(f"FPS:               {np.mean(fps_values):.1f} Hz")
# print(f"Controller error:  {np.mean(controller_errors):.3f} (normalised)")


