#!/usr/bin/env python3
"""Keeps the latest /rtabmap/map and writes it in the run folder.

- It stays subscribed for the whole run: rtabmap only publishes the map if someone subscribes.
- Autosave every `autosave_s` seconds (safety net in case of a crash).
- Final save on shutdown (Ctrl+C), then writes run_info.json.

Output in out_dir: map.pgm, map.yaml (map_server format), run_info.json.
"""
import csv
import json
import math
import os
import time
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry

MOVING_MPS = 0.03          # above this speed the robot counts as moving
SPEED_LOG_PERIOD_S = 0.5   # speed.csv: one line every 0.5 s at most


def grid_to_pgm_bytes(width, height, data):
    """OccupancyGrid -> PGM bytes (P5). Occupied=0, free=254, unknown=205.
    The image origin is at the top, the grid origin at the bottom: the rows are flipped."""
    pix = bytearray(width * height)
    for y in range(height):
        row = (height - 1 - y) * width
        base = y * width
        for x in range(width):
            v = data[row + x]
            pix[base + x] = 0 if v >= 65 else (254 if 0 <= v < 25 else 205)
    return b"P5\n%d %d\n255\n" % (width, height) + bytes(pix)


def grid_stats(data):
    occ = sum(1 for v in data if v >= 65)
    free = sum(1 for v in data if 0 <= v < 25)
    return {"occupied_cells": occ, "free_cells": free, "unknown_cells": len(data) - occ - free}


def write_map_files(out_dir, width, height, resolution, origin_x, origin_y, data, name="map"):
    os.makedirs(out_dir, exist_ok=True)
    pgm = os.path.join(out_dir, name + ".pgm")
    tmp = pgm + ".tmp"
    with open(tmp, "wb") as f:                     # atomic write: never a half-written file
        f.write(grid_to_pgm_bytes(width, height, data))
    os.replace(tmp, pgm)
    yaml_path = os.path.join(out_dir, name + ".yaml")
    with open(yaml_path + ".tmp", "w") as f:
        f.write(f"image: {name}.pgm\nmode: trinary\nresolution: {resolution}\n"
                f"origin: [{origin_x}, {origin_y}, 0.0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    os.replace(yaml_path + ".tmp", yaml_path)
    return pgm, yaml_path


class MapKeeper(Node):
    def __init__(self):
        super().__init__("map_keeper")
        self.declare_parameter("out_dir", os.path.expanduser("~/evr_runs/run"))
        self.declare_parameter("map_topic", "/rtabmap/map")
        self.declare_parameter("autosave_s", 30.0)
        self.declare_parameter("run_label", "")
        self.declare_parameter("rtabmap_args", "")
        self.declare_parameter("database_path", "")
        self.declare_parameter("odom_topic", "/odom")
        self.out_dir = os.path.expanduser(self.get_parameter("out_dir").value)
        self.autosave_s = float(self.get_parameter("autosave_s").value)
        self.t_start = time.time()
        self.started_iso = datetime.now().isoformat(timespec="seconds")
        self.latest = None
        self.updates = 0
        self.saved_updates = 0
        os.makedirs(self.out_dir, exist_ok=True)

        # Events (events.csv) and robot speed (speed.csv), to annotate the load curves.
        self._events_f = open(os.path.join(self.out_dir, "events.csv"), "w", newline="")
        self._events = csv.writer(self._events_f)
        self._events.writerow(["t_epoch", "time_iso", "event"])
        self._speed_f = open(os.path.join(self.out_dir, "speed.csv"), "w", newline="")
        self._speed = csv.writer(self._speed_f)
        self._speed.writerow(["t_epoch", "time_iso", "speed_mps", "yaw_rate_rps", "sim_time_s"])
        self._last_speed_log = 0.0
        self._first_odom = False
        self._first_motion = False
        self.t_last_motion = None
        self.event("run_start")
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value,
                                 self._on_odom, qos_profile_sensor_data)

        # same QoS as rviz2 (Best Effort + Transient Local), compatible with rtabmap
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        topic = self.get_parameter("map_topic").value
        self.create_subscription(OccupancyGrid, topic, self._on_map, qos)
        if self.autosave_s > 0:
            self.create_timer(self.autosave_s, self._autosave)
        self.get_logger().info(f"Subscribed to {topic}; output: {self.out_dir} (autosave {self.autosave_s:.0f} s)")

    def event(self, name, t=None):
        t = time.time() if t is None else t
        self._events.writerow([round(t, 3), datetime.fromtimestamp(t).isoformat(timespec="seconds"), name])
        self._events_f.flush()

    def _on_odom(self, msg):
        now = time.time()
        if not self._first_odom:
            self._first_odom = True
            self.event("first_odom", now)
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        if v > MOVING_MPS:
            self.t_last_motion = now
            if not self._first_motion:
                self._first_motion = True
                self.event("motion_start", now)
        if now - self._last_speed_log >= SPEED_LOG_PERIOD_S:
            self._last_speed_log = now
            self._speed.writerow([round(now, 3), datetime.fromtimestamp(now).isoformat(timespec="seconds"),
                                  round(v, 3), round(msg.twist.twist.angular.z, 3),
                                  round(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 3)])
            self._speed_f.flush()

    def _on_map(self, msg):
        if self.updates == 0:
            self.event("first_map")
            self.get_logger().info(f"First map received ({msg.info.width}x{msg.info.height}, {msg.info.resolution} m/cell)")
        self.latest = msg
        self.updates += 1

    def _autosave(self):
        if self.latest is not None and self.updates != self.saved_updates:
            self.save()

    def save(self):
        m = self.latest
        if m is None:
            return False
        write_map_files(self.out_dir, m.info.width, m.info.height, m.info.resolution,
                        m.info.origin.position.x, m.info.origin.position.y, m.data)
        self.saved_updates = self.updates
        return True

    def final_save(self):
        if self.t_last_motion is not None:
            self.event("motion_stop", self.t_last_motion)
        self.event("stop")
        self._events_f.close()
        self._speed_f.close()
        ok = self.save()
        info = {
            "run_label": self.get_parameter("run_label").value,
            "started": self.started_iso,
            "ended": datetime.now().isoformat(timespec="seconds"),
            "duration_s": round(time.time() - self.t_start, 1),
            "map_received": ok,
            "map_updates_received": self.updates,
            "rtabmap_args": self.get_parameter("rtabmap_args").value,
            "database_path": self.get_parameter("database_path").value,
        }
        if ok:
            m = self.latest
            info.update({"width": m.info.width, "height": m.info.height,
                         "resolution_m": m.info.resolution, **grid_stats(m.data)})
            print(f"[map_keeper] Map saved: {os.path.join(self.out_dir, 'map.pgm')} "
                  f"({m.info.width}x{m.info.height})", flush=True)
        else:
            print("[map_keeper] WARNING: no map received on /rtabmap/map, nothing to save. "
                  "Check that the robot moved and that rtabmap added nodes.", flush=True)
        with open(os.path.join(self.out_dir, "run_info.json"), "w") as f:
            json.dump(info, f, indent=2)


def main():
    rclpy.init()
    node = MapKeeper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.final_save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
