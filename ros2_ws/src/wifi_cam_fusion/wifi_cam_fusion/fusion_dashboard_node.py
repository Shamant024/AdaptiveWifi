#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

import curses
from std_msgs.msg import Float32MultiArray


def safe_get(arr, idx, default=0.0):
    try:
        return float(arr[idx])
    except Exception:
        return float(default)


class FusionDashboardNode(Node):
    def __init__(self):
        super().__init__('fusion_dashboard_node')

        self.camera_vec = None
        self.wifi_vec = None
        self.l0_cam_vec = None
        self.l0_wifi_vec = None
        self.l1_vec = None
        self.l2_vec = None
        self.l3_vec = None

        self.create_subscription(Float32MultiArray,
                                 '/camera/measurement',
                                 self.camera_cb,
                                 10)
        self.create_subscription(Float32MultiArray,
                                 '/wifi/measurement',
                                 self.wifi_cb,
                                 10)
        self.create_subscription(Float32MultiArray,
                                 '/fusion/level0_cam/state',
                                 self.l0_cam_cb,
                                 10)
        self.create_subscription(Float32MultiArray,
                                 '/fusion/level0_wifi/state',
                                 self.l0_wifi_cb,
                                 10)
        self.create_subscription(Float32MultiArray,
                                 '/fusion/level1/state',
                                 self.l1_cb,
                                 10)
        self.create_subscription(Float32MultiArray,
                                 '/fusion/level2/state',
                                 self.l2_cb,
                                 10)
        self.create_subscription(Float32MultiArray,
                                 '/fusion/level3/state',
                                 self.l3_cb,
                                 10)

        self.get_logger().info(
            'FusionDashboardNode started. '
            'Press Ctrl+C in this window to exit.'
        )

    # --- Callbacks to store latest vectors ---

    def camera_cb(self, msg: Float32MultiArray):
        self.camera_vec = list(msg.data)

    def wifi_cb(self, msg: Float32MultiArray):
        self.wifi_vec = list(msg.data)

    def l0_cam_cb(self, msg: Float32MultiArray):
        self.l0_cam_vec = list(msg.data)

    def l0_wifi_cb(self, msg: Float32MultiArray):
        self.l0_wifi_vec = list(msg.data)

    def l1_cb(self, msg: Float32MultiArray):
        self.l1_vec = list(msg.data)

    def l2_cb(self, msg: Float32MultiArray):
        self.l2_vec = list(msg.data)

    def l3_cb(self, msg: Float32MultiArray):
        self.l3_vec = list(msg.data)

    # --- Helper to decode camera summary from 13D vector ---

    def summarize_camera(self):
        if not self.camera_vec or len(self.camera_vec) < 3:
            return "no data", "[]"

        avg_depth = safe_get(self.camera_vec, 0)
        min_depth = safe_get(self.camera_vec, 1)
        valid_ratio = safe_get(self.camera_vec, 2)
        sectors = [safe_get(self.camera_vec, 9),
                   safe_get(self.camera_vec, 10),
                   safe_get(self.camera_vec, 11)]

        summary = (
            f"avg_depth={avg_depth:.2f} m, "
            f"min_depth={min_depth:.2f} m, "
            f"valid_ratio={valid_ratio:.2f}, "
            f"sectors(min)=[L={sectors[0]:.2f}, "
            f"C={sectors[1]:.2f}, R={sectors[2]:.2f}]"
        )
        raw_str = "[" + ", ".join(f"{x:.3f}" for x in self.camera_vec) + "]"
        return summary, raw_str

    # --- Helper to decode wifi summary from 4D vector ---

    def summarize_wifi(self):
        if not self.wifi_vec or len(self.wifi_vec) < 4:
            return "no data", "[]"

        obs = safe_get(self.wifi_vec, 0)
        rel = safe_get(self.wifi_vec, 1)
        rssi = safe_get(self.wifi_vec, 2)
        csi_var = safe_get(self.wifi_vec, 3)

        summary = (
            f"obs_score={obs:.2f}, "
            f"reliability={rel:.2f}, "
            f"rssi={rssi:.1f} dBm, "
            f"csi_var={csi_var:.2f}"
        )
        raw_str = "[" + ", ".join(f"{x:.3f}" for x in self.wifi_vec) + "]"
        return summary, raw_str

    # --- Helper to decode generic fusion vector ---

    def summarize_level(self, vec):
        if not vec or len(vec) < 5:
            return "NO DATA", 0.0, 0.0, 0.0

        cam_risk = safe_get(vec, 0)
        wifi_risk = safe_get(vec, 1)
        fused = safe_get(vec, 2)
        w_cam = safe_get(vec, 3)
        w_wifi = safe_get(vec, 4)
        return (
            f"cam={cam_risk:.2f}, wifi={wifi_risk:.2f}, "
            f"fused={fused:.2f}, w_cam={w_cam:.2f}, w_wifi={w_wifi:.2f}",
            cam_risk,
            wifi_risk,
            fused,
        )

    # --- Main curses render loop ---

    def run_curses(self, stdscr):
        curses.curs_set(0)
        stdscr.nodelay(True)

        while rclpy.ok():
            # process ROS callbacks once per loop
            rclpy.spin_once(self, timeout_sec=0.1)

            stdscr.erase()
            max_y, max_x = stdscr.getmaxyx()

            line = 0
            stdscr.addstr(line, 0,
                          "Multi-level Fusion Dashboard (L0_cam, L0_wifi, L1, L2, L3)")
            line += 1
            stdscr.addstr(line, 0, "=" * min(max_x - 1, 80))
            line += 2

            # Camera summary
            cam_summary, cam_raw = self.summarize_camera()
            stdscr.addstr(line, 0, "CAMERA:")
            line += 1
            stdscr.addstr(line, 2, cam_summary[: max_x - 3])
            line += 1
            stdscr.addstr(line, 2, f"camera_raw = {cam_raw[: max_x - 3]}")
            line += 2

            # WiFi summary
            wifi_summary, wifi_raw = self.summarize_wifi()
            stdscr.addstr(line, 0, "WIFI:")
            line += 1
            stdscr.addstr(line, 2, wifi_summary[: max_x - 3])
            line += 1
            stdscr.addstr(line, 2, f"wifi_raw   = {wifi_raw[: max_x - 3]}")
            line += 2

            stdscr.addstr(line, 0, "-" * min(max_x - 1, 80))
            line += 2

            # Levels
            # L0_cam
            s_l0c, _, _, fused0 = self.summarize_level(self.l0_cam_vec)
            status0 = "STOP" if fused0 >= 0.5 else "GO  "
            stdscr.addstr(line, 0, f"L0_cam [{status0}]  {s_l0c[: max_x - 20]}")
            line += 1

            # L0_wifi
            s_l0w, _, _, fused0w = self.summarize_level(self.l0_wifi_vec)
            status0w = "STOP" if fused0w >= 0.5 else "GO  "
            stdscr.addstr(line, 0, f"L0_wifi[{status0w}]  {s_l0w[: max_x - 21]}")
            line += 1

            # L1
            s_l1, _, _, fused1 = self.summarize_level(self.l1_vec)
            status1 = "STOP" if fused1 >= 0.5 else "GO  "
            stdscr.addstr(line, 0, f"L1     [{status1}]  {s_l1[: max_x - 19]}")
            line += 1

            # L2
            s_l2, _, _, fused2 = self.summarize_level(self.l2_vec)
            status2 = "STOP" if fused2 >= 0.5 else "GO  "
            stdscr.addstr(line, 0, f"L2     [{status2}]  {s_l2[: max_x - 19]}")
            line += 1

            # L3
            s_l3, _, _, fused3 = self.summarize_level(self.l3_vec)
            status3 = "STOP" if fused3 >= 0.5 else "GO  "
            stdscr.addstr(line, 0, f"L3     [{status3}]  {s_l3[: max_x - 19]}")
            line += 2

            stdscr.addstr(line, 0,
                          "Ctrl+C in this window to exit dashboard (nodes keep running).")

            stdscr.refresh()

            # tiny sleep handled by spin_once timeout

def curses_main(stdscr, node):
    node.run_curses(stdscr)


def main(args=None):
    rclpy.init(args=args)
    node = FusionDashboardNode()
    try:
        curses.wrapper(lambda stdscr: curses_main(stdscr, node))
    except KeyboardInterrupt:
        node.get_logger().info('Dashboard interrupted by user.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
