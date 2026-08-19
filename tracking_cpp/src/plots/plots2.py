
#!/usr/bin/env python3

# heatmap - centering of target

import numpy as np
import matplotlib.pyplot as plt

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


# ===================== USER SETTINGS =====================
TOPIC_NAME = "/follow_target/plots"
MSG_TYPE = "tracking_cpp/msg/Plots"

# Set your camera resolution here (IMPORTANT)
IMAGE_WIDTH = 320    # change to 640 if needed
IMAGE_HEIGHT = 240   # change to 480 if needed

ROSBAGS = {
    "zigzag": "/home/fatima/Desktop/paper/rosbags/zigzag/zigzag.db3",
    "mot": "/home/fatima/Desktop/paper/rosbags/mot/mot.db3",
    "following": "/home/fatima/Desktop/paper/rosbags/following/following.db3",
    "behind_obstacle": "/home/fatima/Desktop/paper/rosbags/behindobstacle/behindobstacle_recovery.db3",
}
# =========================================================


def collect_follow_points(bag_path):
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=bag_path, storage_id="sqlite3"),
        ConverterOptions("", "")
    )

    msg_type = get_message(MSG_TYPE)

    tx, ty = [], []
    cx, cy = None, None

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != TOPIC_NAME:
            continue

        msg = deserialize_message(data, msg_type)

        # FOLLOW MODE ONLY
        if msg.mode != "follow":
            continue

        tx.append(msg.target_px)
        ty.append(msg.target_py)

        cx = msg.image_center_x
        cy = msg.image_center_y

    return np.array(tx), np.array(ty), cx, cy


def main():
    all_tx, all_ty = [], []
    cx, cy = None, None

    for label, bag in ROSBAGS.items():
        tx, ty, cx, cy = collect_follow_points(bag)

        if len(tx) == 0:
            print(f"[WARN] No FOLLOW data in {label}")
            continue

        all_tx.append(tx)
        all_ty.append(ty)

    if len(all_tx) == 0:
        print("[ERROR] No FOLLOW data found in any rosbag.")
        return

    # Concatenate all scenarios
    all_tx = np.concatenate(all_tx)
    all_ty = np.concatenate(all_ty)

    # # ===================== HEATMAP =====================
    # plt.figure(figsize=(8, 6))

    # heatmap, _, _ = np.histogram2d(
    #     all_tx,
    #     all_ty,
    #     bins=80,
    #     range=[[0, IMAGE_WIDTH], [0, IMAGE_HEIGHT]]
    # )

    # plt.imshow(
    #     heatmap.T,
    #     origin="lower",
    #     cmap="viridis",  # paper-friendly & color-blind safe
    #     extent=[0, IMAGE_WIDTH, 0, IMAGE_HEIGHT]
    # )

    # # Optional: image center marker (comment out if not needed)
    # # plt.scatter(cx, cy, c="cyan", marker="+", s=160)

    # plt.colorbar(label="Hit count")
    # plt.gca().invert_yaxis()
    # plt.axis("equal")

    # plt.xlabel("Pixel X")
    # plt.ylabel("Pixel Y")
    # # plt.title("Collective target position heatmap (FOLLOW mode)")

    # plt.tight_layout()
    # plt.show()
    # ===================== HEATMAP =====================
    fig, ax = plt.subplots(figsize=(8, 6))   # or (6, 4.5) for exact 4:3

    heatmap, _, _ = np.histogram2d(
        all_tx,
        all_ty,
        bins=80,
        range=[[0, IMAGE_WIDTH], [0, IMAGE_HEIGHT]]
    )

    im = ax.imshow(
        heatmap.T,
        origin="upper",                          # ← use "upper" so Y=0 is at top
        cmap="viridis",
        extent=[0, IMAGE_WIDTH, 0, IMAGE_HEIGHT],
        aspect="auto"                            # ← fill the axes without padding
    )

    plt.colorbar(im, ax=ax, label="Target detection frequency")

    ax.set_xlim(0, IMAGE_WIDTH)
    ax.set_ylim(IMAGE_HEIGHT, 0)               # ← invert Y manually (top=0)

    ax.set_xlabel("Pixel X")
    ax.set_ylabel("Pixel Y")
    plt.tight_layout()
    plt.savefig("centering_plot.png", dpi=150, bbox_inches="tight")
    plt.show()


if __name__ == "__main__":
    main()


# --------------------------------------------------------------------------------


# #!/usr/bin/env python3

# import numpy as np
# import matplotlib.pyplot as plt

# from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
# from rclpy.serialization import deserialize_message
# from rosidl_runtime_py.utilities import get_message


# TOPIC_NAME = "/follow_target/plots"
# MSG_TYPE = "tracking_cpp/msg/Plots"

# ROSBAGS = {
#     "zigzag": "/home/fatima/Desktop/paper/rosbags/zigzag/zigzag.db3",
#     "mot": "/home/fatima/Desktop/paper/rosbags/mot/mot.db3",
#     "following": "/home/fatima/Desktop/paper/rosbags/following/following.db3",
#     "behind_obstacle": "/home/fatima/Desktop/paper/rosbags/behindobstacle/behindobstacle_recovery.db3",
# }


# def collect_follow_points(bag_path):
#     reader = SequentialReader()
#     reader.open(
#         StorageOptions(uri=bag_path, storage_id="sqlite3"),
#         ConverterOptions("", "")
#     )

#     msg_type = get_message(MSG_TYPE)

#     tx, ty = [], []
#     cx, cy = None, None

#     while reader.has_next():
#         topic, data, _ = reader.read_next()
#         if topic != TOPIC_NAME:
#             continue

#         msg = deserialize_message(data, msg_type)

#         if msg.mode != "follow":
#             continue

#         tx.append(msg.target_px)
#         ty.append(msg.target_py)

#         cx = msg.image_center_x
#         cy = msg.image_center_y

#     return np.array(tx), np.array(ty), cx, cy


# def main():
#     all_tx, all_ty = [], []
#     cx, cy = None, None

#     for label, bag in ROSBAGS.items():
#         tx, ty, cx, cy = collect_follow_points(bag)

#         if len(tx) == 0:
#             print(f"[WARN] No FOLLOW data in {label}")
#             continue

#         all_tx.append(tx)
#         all_ty.append(ty)

#     # Concatenate all scenarios
#     all_tx = np.concatenate(all_tx)
#     all_ty = np.concatenate(all_ty)

#     plt.figure(figsize=(8, 6))

#     heatmap, xedges, yedges = np.histogram2d(
#         all_tx,
#         all_ty,
#         bins=80
#     )

#     plt.imshow(
#         heatmap.T,
#         origin="lower",
#         cmap="viridis",   #hot
#         extent=[xedges[0], xedges[-1], yedges[0], yedges[-1]]
#     )

#     # Image center
#     # plt.scatter(
#     #     cx, cy,
#     #     c="cyan",
#     #     marker="+",
#     #     s=160,
#     #     label="Image center"
#     # )

#     plt.colorbar(label="Hit count")
#     plt.gca().invert_yaxis()
#     plt.axis("equal")

#     plt.xlabel("Pixel X")
#     plt.ylabel("Pixel Y")
#     # plt.title("Collective target position heatmap (FOLLOW mode, all scenarios)")
#     plt.legend()
#     plt.tight_layout()
#     plt.show()


# if __name__ == "__main__":
#     main()

# ------------------------------------------------------------------------------------------------------
# #!/usr/bin/env python3

# import numpy as np
# import matplotlib.pyplot as plt

# from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
# from rclpy.serialization import deserialize_message
# from rosidl_runtime_py.utilities import get_message


# BAG_PATH = "/home/fatima/Desktop/paper/rosbags/zigzag/zigzag.db3"  # path to your bag folder
# TOPIC_NAME = "/follow_target/plots"
# MSG_TYPE = "tracking_cpp/msg/Plots"


# def read_follow_mode_data(bag_path):
#     reader = SequentialReader()
#     reader.open(
#         StorageOptions(uri=bag_path, storage_id="sqlite3"),
#         ConverterOptions("", "")
#     )

#     msg_type = get_message(MSG_TYPE)

#     tx, ty = [], []
#     cx, cy = None, None

#     while reader.has_next():
#         topic, data, _ = reader.read_next()
#         if topic != TOPIC_NAME:
#             continue

#         msg = deserialize_message(data, msg_type)

#         if msg.mode != "follow":
#             continue

#         tx.append(msg.target_px)
#         ty.append(msg.target_py)

#         cx = msg.image_center_x
#         cy = msg.image_center_y

#     return np.array(tx), np.array(ty), cx, cy


# def main():
#     tx, ty, cx, cy = read_follow_mode_data(BAG_PATH)

#     if len(tx) == 0:
#         print("No FOLLOW-mode data found.")
#         return

#     # --- Heatmap ---
#     plt.figure(figsize=(8, 6))

#     heatmap, xedges, yedges = np.histogram2d(
#         tx,
#         ty,
#         bins=60
#     )

#     plt.imshow(
#         heatmap.T,
#         origin="lower",
#         cmap="hot",
#         extent=[xedges[0], xedges[-1], yedges[0], yedges[-1]]
#     )

#     # Image center
#     # plt.scatter(cx, cy, c="cyan", s=120, marker="+", label="Image center")

#     plt.colorbar(label="Hit count")
#     plt.gca().invert_yaxis()   # image coordinates
#     plt.axis("equal")
#     plt.grid(False)

#     plt.xlabel("Pixel X")
#     plt.ylabel("Pixel Y")
#     plt.title("Target position heatmap (FOLLOW mode)")
#     plt.legend()

#     plt.show()


# if __name__ == "__main__":
#     main()