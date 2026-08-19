# #!/usr/bin/env python3
# """
# Live dashboard for the /following_debug topic (path_tracking::msg::FollowingDebug).

# Shows all fields in one matplotlib window, updated in real time:
#   - yaw_err_px / dist_err          (pixel errors)
#   - vyaw / vx                      (commanded velocities)
#   - bbox_size vs min/max band      (distance deadband)
#   - has_detection / num_people     (detection health)
#   - follow_mode                    (state, shown as text + colored background)

# Usage:
#     ros2 run path_tracking following_debug_plotter.py
#     # or just:
#     python3 following_debug_plotter.py
# """

# import collections
# import os
# import threading

# import matplotlib
# matplotlib.use("TkAgg")
# import matplotlib.pyplot as plt
# import matplotlib.animation as animation

# import rclpy
# from rclpy.node import Node
# from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# from path_tracking.msg import FollowingDebug

# # ---- Config ----
# WINDOW_SECONDS = 30.0      # how much history to show on the time axis
# MAX_POINTS = 3000          # hard cap on buffer length, regardless of time

# # Distinct colors per follow_mode, used for the background strip
# MODE_COLORS = {
#     "PREFLIGHT":              "#d3d1c7",
#     "IDLE":                   "#d3d1c7",
#     "TAKEOFF":                "#85b7eb",
#     "CLIMB_TO_FLIGHT_HEIGHT": "#85b7eb",
#     "MISSION":                "#97c459",
#     "FOLLOWING":               "#1d9e75",
#     "FOLLOW_HOVER":            "#fac775",
#     "FOLLOW_SEARCH":           "#ef9f27",
#     "HOVER":                   "#aaa9ec",
#     "LIMBO":                   "#f09595",
# }
# DEFAULT_MODE_COLOR = "#d3d1c7"


# class FollowingDebugBuffer:
#     """Thread-safe rolling buffer of all FollowingDebug fields."""

#     def __init__(self, maxlen=MAX_POINTS):
#         self.lock = threading.Lock()
#         self.t = collections.deque(maxlen=maxlen)
#         self.yaw_err_px = collections.deque(maxlen=maxlen)
#         self.dist_err = collections.deque(maxlen=maxlen)
#         self.bbox_size = collections.deque(maxlen=maxlen)
#         self.size_min = collections.deque(maxlen=maxlen)
#         self.size_max = collections.deque(maxlen=maxlen)
#         self.vyaw = collections.deque(maxlen=maxlen)
#         self.vx = collections.deque(maxlen=maxlen)
#         self.has_detection = collections.deque(maxlen=maxlen)
#         self.num_people = collections.deque(maxlen=maxlen)
#         self.follow_mode = collections.deque(maxlen=maxlen)
#         self.t0 = None

#     def append(self, msg: FollowingDebug, stamp_sec: float):
#         with self.lock:
#             if self.t0 is None:
#                 self.t0 = stamp_sec
#             self.t.append(stamp_sec - self.t0)
#             self.yaw_err_px.append(msg.yaw_err_px)
#             self.dist_err.append(msg.dist_err_px)
#             self.bbox_size.append(msg.bbox_size)
#             self.size_min.append(msg.desired_bbox_size_min)
#             self.size_max.append(msg.desired_bbox_size_max)
#             self.vyaw.append(msg.vyaw)
#             self.vx.append(msg.vx)
#             self.has_detection.append(1.0 if msg.has_detection else 0.0)
#             self.num_people.append(msg.num_people)
#             self.follow_mode.append(msg.follow_mode)

#     def snapshot(self):
#         with self.lock:
#             return dict(
#                 t=list(self.t),
#                 yaw_err_px=list(self.yaw_err_px),
#                 dist_err=list(self.dist_err),
#                 bbox_size=list(self.bbox_size),
#                 size_min=list(self.size_min),
#                 size_max=list(self.size_max),
#                 vyaw=list(self.vyaw),
#                 vx=list(self.vx),
#                 has_detection=list(self.has_detection),
#                 num_people=list(self.num_people),
#                 follow_mode=list(self.follow_mode),
#             )


# class FollowingDebugSubscriber(Node):
#     def __init__(self, buf: FollowingDebugBuffer):
#         super().__init__("following_debug_plotter")
#         self.buf = buf
#         qos = QoSProfile(
#             reliability=ReliabilityPolicy.RELIABLE,
#             history=HistoryPolicy.KEEP_LAST,
#             depth=10,
#         )
#         self.sub = self.create_subscription(
#             FollowingDebug, "/following_debug", self.callback, qos)
#         self.get_logger().info("Subscribed to /following_debug")

#     def callback(self, msg: FollowingDebug):
#         stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
#         if stamp == 0.0:
#             stamp = self.get_clock().now().nanoseconds * 1e-9
#         self.buf.append(msg, stamp)


# def spin_ros(node, executor):
#     try:
#         executor.spin()
#     except rclpy.executors.ExternalShutdownException:
#         pass


# def main():
#     rclpy.init()
#     buf = FollowingDebugBuffer()
#     node = FollowingDebugSubscriber(buf)

#     executor = rclpy.executors.SingleThreadedExecutor()
#     executor.add_node(node)

#     ros_thread = threading.Thread(target=spin_ros, args=(node, executor), daemon=True)
#     ros_thread.start()

#     fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
#     fig.suptitle("/following_debug live dashboard", fontsize=13)
#     ax_err, ax_vel, ax_size, ax_det = axes

#     # --- Pane 1: pixel errors ---
#     l_yaw_err, = ax_err.plot([], [], label="yaw_err_px", color="#1d9e75")
#     l_dist_err, = ax_err.plot([], [], label="dist_err", color="#d85a30")
#     ax_err.axhline(0, color="gray", linewidth=0.5)
#     ax_err.set_ylabel("pixels")
#     ax_err.legend(loc="upper left", fontsize=8)
#     ax_err.set_title("Errors")

#     # --- Pane 2: commanded velocities ---
#     l_vyaw, = ax_vel.plot([], [], label="vyaw (rad/s)", color="#378add")
#     l_vx, = ax_vel.plot([], [], label="vx (m/s)", color="#993c1d")
#     ax_vel.axhline(0, color="gray", linewidth=0.5)
#     ax_vel.set_ylabel("cmd")
#     ax_vel.legend(loc="upper left", fontsize=8)
#     ax_vel.set_title("Commanded velocities")

#     # --- Pane 3: bbox size vs deadband ---
#     l_bbox, = ax_size.plot([], [], label="bbox_size", color="#534ab7")
#     l_min, = ax_size.plot([], [], label="size_min", color="#888780", linestyle="--")
#     l_max, = ax_size.plot([], [], label="size_max", color="#888780", linestyle="--")
#     ax_size.set_ylabel("px")
#     ax_size.legend(loc="upper left", fontsize=8)
#     ax_size.set_title("Bounding box size vs deadband")

#     # --- Pane 4: detection health + mode strip ---
#     l_det, = ax_det.step([], [], label="has_detection", color="#1d9e75", where="post")
#     l_people, = ax_det.step([], [], label="num_people", color="#d85a30", where="post")
#     ax_det.set_ylabel("count / bool")
#     ax_det.set_xlabel("time (s)")
#     ax_det.legend(loc="upper left", fontsize=8)
#     ax_det.set_title("Detection health  (background color = follow_mode)")

#     mode_patches = []  # axvspan handles, cleared and redrawn each frame
#     mode_text = ax_det.text(
#         0.99, 0.92, "", transform=ax_det.transAxes,
#         ha="right", va="top", fontsize=10, weight="bold")

#     def update(_frame):
#         data = buf.snapshot()
#         t = data["t"]
#         if not t:
#             return l_yaw_err, l_dist_err, l_vyaw, l_vx, l_bbox, l_min, l_max, l_det, l_people

#         t_max = t[-1]
#         t_min = max(0.0, t_max - WINDOW_SECONDS)

#         l_yaw_err.set_data(t, data["yaw_err_px"])
#         l_dist_err.set_data(t, data["dist_err"])
#         l_vyaw.set_data(t, data["vyaw"])
#         l_vx.set_data(t, data["vx"])
#         l_bbox.set_data(t, data["bbox_size"])
#         l_min.set_data(t, data["size_min"])
#         l_max.set_data(t, data["size_max"])
#         l_det.set_data(t, data["has_detection"])
#         l_people.set_data(t, data["num_people"])

#         for ax, ydata_list in (
#             (ax_err, [data["yaw_err_px"], data["dist_err"]]),
#             (ax_vel, [data["vyaw"], data["vx"]]),
#             (ax_size, [data["bbox_size"], data["size_min"], data["size_max"]]),
#             (ax_det, [data["has_detection"], data["num_people"]]),
#         ):
#             ax.set_xlim(t_min, t_max + 0.5)
#             flat = [v for series in ydata_list for v in series]
#             if flat:
#                 lo, hi = min(flat), max(flat)
#                 pad = max(0.5, (hi - lo) * 0.1)
#                 ax.set_ylim(lo - pad, hi + pad)

#         # Redraw mode background strip (only within visible window, cheap enough at this rate)
#         for p in mode_patches:
#             p.remove()
#         mode_patches.clear()

#         modes = data["follow_mode"]
#         if modes:
#             seg_start = t[0]
#             seg_mode = modes[0]
#             for i in range(1, len(modes)):
#                 if modes[i] != seg_mode or i == len(modes) - 1:
#                     seg_end = t[i]
#                     if seg_end >= t_min:
#                         color = MODE_COLORS.get(seg_mode, DEFAULT_MODE_COLOR)
#                         patch = ax_det.axvspan(
#                             max(seg_start, t_min), seg_end, color=color, alpha=0.25, zorder=0)
#                         mode_patches.append(patch)
#                     seg_start = t[i]
#                     seg_mode = modes[i]
#             mode_text.set_text(f"mode: {modes[-1]}")

#         return (l_yaw_err, l_dist_err, l_vyaw, l_vx, l_bbox, l_min, l_max,
#                 l_det, l_people, mode_text)

#     ani = animation.FuncAnimation(fig, update, interval=100, blit=False)

#     plt.tight_layout()
#     try:
#         plt.show()  # blocks until the window is closed
#     finally:
#         # Stop the executor first so spin() unblocks, then tear down ROS.
#         executor.shutdown(timeout_sec=1.0)
#         node.destroy_node()
#         if rclpy.ok():
#             rclpy.shutdown()
#         ros_thread.join(timeout=2.0)
#         # Belt-and-suspenders: if any non-daemon resource is still holding
#         # the process open (matplotlib backend threads, etc.), force exit.
#         os._exit(0)


# if __name__ == "__main__":
#     main()



#!/usr/bin/env python3
"""
Live dashboard for the /following_debug topic (path_tracking::msg::FollowingDebug).

Shows all fields in one matplotlib window, updated in real time:
  - yaw_err_px / dist_err          (pixel errors)
  - vyaw / vx                      (commanded velocities)
  - bbox_size vs min/max band      (distance deadband)
  - has_detection / num_people     (detection health)
  - follow_mode                    (state, shown as text + colored background)

Usage:
    ros2 run path_tracking following_debug_plotter.py
    # or just:
    python3 following_debug_plotter.py
"""

import collections
import os
import threading

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.animation as animation

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from path_tracking.msg import FollowingDebug

# ---- Config ----
WINDOW_SECONDS = 30.0      # how much history to show on the time axis
MAX_POINTS = 3000          # hard cap on buffer length, regardless of time

# Distinct colors per follow_mode, used for the background strip
MODE_COLORS = {
    "PREFLIGHT":              "#d3d1c7",
    "IDLE":                   "#d3d1c7",
    "TAKEOFF":                "#85b7eb",
    "CLIMB_TO_FLIGHT_HEIGHT": "#85b7eb",
    "MISSION":                "#97c459",
    "FOLLOWING":               "#1d9e75",
    "FOLLOW_HOVER":            "#fac775",
    "FOLLOW_SEARCH":           "#ef9f27",
    "HOVER":                   "#aaa9ec",
    "LIMBO":                   "#f09595",
}
DEFAULT_MODE_COLOR = "#d3d1c7"


class FollowingDebugBuffer:
    """Thread-safe rolling buffer of all FollowingDebug fields."""

    def __init__(self, maxlen=MAX_POINTS):
        self.lock = threading.Lock()
        self.t = collections.deque(maxlen=maxlen)
        self.yaw_err_px = collections.deque(maxlen=maxlen)
        self.dist_err = collections.deque(maxlen=maxlen)
        self.bbox_size = collections.deque(maxlen=maxlen)
        self.size_min = collections.deque(maxlen=maxlen)
        self.size_max = collections.deque(maxlen=maxlen)
        self.vyaw = collections.deque(maxlen=maxlen)
        self.vx = collections.deque(maxlen=maxlen)
        self.has_detection = collections.deque(maxlen=maxlen)
        self.num_people = collections.deque(maxlen=maxlen)
        self.follow_mode = collections.deque(maxlen=maxlen)
        self.t0 = None

    def append(self, msg: FollowingDebug, stamp_sec: float):
        with self.lock:
            if self.t0 is None:
                self.t0 = stamp_sec
            self.t.append(stamp_sec - self.t0)
            self.yaw_err_px.append(msg.yaw_err_px)
            self.dist_err.append(msg.dist_err_px)
            self.bbox_size.append(msg.bbox_size)
            self.size_min.append(msg.desired_bbox_size_min)
            self.size_max.append(msg.desired_bbox_size_max)
            self.vyaw.append(msg.vyaw)
            self.vx.append(msg.vx)
            self.has_detection.append(1.0 if msg.has_detection else 0.0)
            self.num_people.append(msg.num_people)
            self.follow_mode.append(msg.follow_mode)

    def snapshot(self):
        with self.lock:
            return dict(
                t=list(self.t),
                yaw_err_px=list(self.yaw_err_px),
                dist_err=list(self.dist_err),
                bbox_size=list(self.bbox_size),
                size_min=list(self.size_min),
                size_max=list(self.size_max),
                vyaw=list(self.vyaw),
                vx=list(self.vx),
                has_detection=list(self.has_detection),
                num_people=list(self.num_people),
                follow_mode=list(self.follow_mode),
            )


class FollowingDebugSubscriber(Node):
    def __init__(self, buf: FollowingDebugBuffer):
        super().__init__("following_debug_plotter")
        self.buf = buf
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.sub = self.create_subscription(
            FollowingDebug, "/following_debug", self.callback, qos)
        self.get_logger().info("Subscribed to /following_debug")

    def callback(self, msg: FollowingDebug):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp == 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        self.buf.append(msg, stamp)


def spin_ros(node, executor):
    try:
        executor.spin()
    except rclpy.executors.ExternalShutdownException:
        pass


def main():
    rclpy.init()
    buf = FollowingDebugBuffer()
    node = FollowingDebugSubscriber(buf)

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    ros_thread = threading.Thread(target=spin_ros, args=(node, executor), daemon=True)
    ros_thread.start()

    fig, axes = plt.subplots(4, 1, figsize=(10, 11), sharex=True,
                              gridspec_kw={"height_ratios": [1, 1, 1, 0.6]})
    fig.suptitle("/following_debug live dashboard", fontsize=13)
    ax_err, ax_vel, ax_size, ax_status = axes

    # --- Pane 1: pixel errors ---
    l_yaw_err, = ax_err.plot([], [], label="yaw_err_px", color="#1d9e75")
    l_dist_err, = ax_err.plot([], [], label="translational_err_px", color="#d85a30")
    ax_err.axhline(0, color="gray", linewidth=0.5)
    ax_err.set_ylabel("pixels")
    ax_err.legend(loc="upper left", fontsize=8)
    ax_err.set_title("Errors")

    # --- Pane 2: commanded velocities ---
    l_vyaw, = ax_vel.plot([], [], label="vyaw (rad/s)", color="#378add")
    l_vx, = ax_vel.plot([], [], label="vx (m/s)", color="#993c1d")
    ax_vel.axhline(0, color="gray", linewidth=0.5)
    ax_vel.set_ylabel("cmd")
    ax_vel.legend(loc="upper left", fontsize=8)
    ax_vel.set_title("Commanded velocities")

    # --- Pane 3: bbox size vs deadband ---
    l_bbox, = ax_size.plot([], [], label="bbox_size", color="#534ab7")
    l_min, = ax_size.plot([], [], label="size_min", color="#888780", linestyle="--")
    l_max, = ax_size.plot([], [], label="size_max", color="#888780", linestyle="--")
    ax_size.set_ylabel("px")
    ax_size.set_xlabel("time (s)")
    ax_size.legend(loc="upper left", fontsize=8)
    ax_size.set_title("Bounding box size vs deadband  (background color = follow_mode)")

    # --- Pane 4: status panel (not a plot — instantaneous readouts) ---
    ax_status.set_xlim(0, 1)
    ax_status.set_ylim(0, 1)
    ax_status.axis("off")

    mode_text = ax_status.text(
        0.02, 0.72, "mode: --", transform=ax_status.transAxes,
        ha="left", va="center", fontsize=18, weight="bold")

    det_dot = plt.Circle((0.05, 0.22), 0.025, color="gray",
                          transform=ax_status.transAxes, clip_on=False)
    ax_status.add_patch(det_dot)
    det_text = ax_status.text(
        0.10, 0.22, "no detection", transform=ax_status.transAxes,
        ha="left", va="center", fontsize=13)

    people_text = ax_status.text(
        0.45, 0.22, "people: 0", transform=ax_status.transAxes,
        ha="left", va="center", fontsize=13)

    # bbox_text = ax_status.text(
    #     0.70, 0.22, "bbox: -- / [-- , --]", transform=ax_status.transAxes,
    #     ha="left", va="center", fontsize=13)

    mode_patches = []  # background color spans on ax_err to show mode over time

    def update(_frame):
        data = buf.snapshot()
        t = data["t"]
        if not t:
            return l_yaw_err, l_dist_err, l_vyaw, l_vx, l_bbox, l_min, l_max

        t_max = t[-1]
        t_min = max(0.0, t_max - WINDOW_SECONDS)

        l_yaw_err.set_data(t, data["yaw_err_px"])
        l_dist_err.set_data(t, data["dist_err"])
        l_vyaw.set_data(t, data["vyaw"])
        l_vx.set_data(t, data["vx"])
        l_bbox.set_data(t, data["bbox_size"])
        l_min.set_data(t, data["size_min"])
        l_max.set_data(t, data["size_max"])

        for ax, ydata_list in (
            (ax_err, [data["yaw_err_px"], data["dist_err"]]),
            (ax_vel, [data["vyaw"], data["vx"]]),
            (ax_size, [data["bbox_size"], data["size_min"], data["size_max"]]),
        ):
            ax.set_xlim(t_min, t_max + 0.5)
            flat = [v for series in ydata_list for v in series]
            if flat:
                lo, hi = min(flat), max(flat)
                pad = max(0.5, (hi - lo) * 0.1)
                ax.set_ylim(lo - pad, hi + pad)

        # Redraw mode background strip on the bottom time-series pane
        for p in mode_patches:
            p.remove()
        mode_patches.clear()

        modes = data["follow_mode"]
        if modes:
            seg_start = t[0]
            seg_mode = modes[0]
            for i in range(1, len(modes)):
                if modes[i] != seg_mode or i == len(modes) - 1:
                    seg_end = t[i]
                    if seg_end >= t_min:
                        color = MODE_COLORS.get(seg_mode, DEFAULT_MODE_COLOR)
                        patch = ax_size.axvspan(
                            max(seg_start, t_min), seg_end, color=color, alpha=0.25, zorder=0)
                        mode_patches.append(patch)
                    seg_start = t[i]
                    seg_mode = modes[i]

        # --- Status panel readouts (instantaneous, not plotted) ---
        last_mode = modes[-1] if modes else "--"
        mode_text.set_text(f"mode: {last_mode}")
        mode_text.set_color(MODE_COLORS.get(last_mode, "#444441"))

        last_has_det = bool(data["has_detection"][-1]) if data["has_detection"] else False
        if last_has_det:
            det_dot.set_color("#1d9e75")
            det_text.set_text("detection: yes")
        else:
            det_dot.set_color("#e24b4a")
            det_text.set_text("detection: no")

        last_people = int(data["num_people"][-1]) if data["num_people"] else 0
        people_text.set_text(f"people: {last_people}")

        if data["bbox_size"]:
            last_bbox = data["bbox_size"][-1]
            last_min = data["size_min"][-1]
            last_max = data["size_max"][-1]
            in_band = last_min <= last_bbox <= last_max
            # band_note = " (in band)" if in_band else " (out of band)"
            # bbox_text.set_text(
            #     f"bbox: {last_bbox:.0f} / [{last_min:.0f}, {last_max:.0f}]{band_note}")
            # bbox_text.set_color("#1d9e75" if in_band else "#e24b4a")

        return (l_yaw_err, l_dist_err, l_vyaw, l_vx, l_bbox, l_min, l_max,
                mode_text, det_dot, det_text, people_text)

    ani = animation.FuncAnimation(fig, update, interval=100, blit=False)

    plt.tight_layout()
    try:
        plt.show()  # blocks until the window is closed
    finally:
        # Stop the executor first so spin() unblocks, then tear down ROS.
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=2.0)
        # Belt-and-suspenders: if any non-daemon resource is still holding
        # the process open (matplotlib backend threads, etc.), force exit.
        os._exit(0)


if __name__ == "__main__":
    main()