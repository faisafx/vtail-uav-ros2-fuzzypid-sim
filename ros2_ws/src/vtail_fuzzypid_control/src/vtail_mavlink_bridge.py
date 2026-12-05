#!/usr/bin/env python3
"""Real-time ArduPlane SITL / Mission Planner MAVLink-to-ROS 2 Visual Twin Bridge.

Reads live ATTITUDE, LOCAL_POSITION_NED / GLOBAL_POSITION_INT, SERVO_OUTPUT_RAW,
VFR_HUD, HEARTBEAT, and STATUSTEXT from ArduPilot SITL (TCP 5763 / 5762 / UDP 14555)
and drives RViz2 TF/JointState/Path/MarkerArray + Gazebo Harmonic /vtail/pose & joints.
"""

import math
import os
import re
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from pymavlink import mavutil

MODE_NAMES = {
    0: "MANUAL",
    2: "STABILIZE",
    5: "FBWA",
    6: "FBWB",
    10: "AUTO",
    11: "RTL",
    12: "LOITER",
    13: "TAKEOFF",
    15: "GUIDED",
    16: "INIT",
}


def mat3_to_quat_xyzw(r):
    """Convert 3x3 orthogonal rotation matrix R to unit quaternion (x, y, z, w)."""
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2][1] - r[1][2]) / s
        y = (r[0][2] - r[2][0]) / s
        z = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        w = (r[2][1] - r[1][2]) / s
        x = 0.25 * s
        y = (r[0][1] + r[1][0]) / s
        z = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        w = (r[0][2] - r[2][0]) / s
        x = (r[0][1] + r[1][0]) / s
        y = 0.25 * s
        z = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        w = (r[1][0] - r[0][1]) / s
        x = (r[0][2] + r[2][0]) / s
        y = (r[1][2] + r[2][1]) / s
        z = 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    return (x / n, y / n, z / n, w / n)


def ned_frd_euler_to_enu_flu_quat(roll_rad: float, pitch_rad: float, yaw_ned_rad: float):
    """Exact orthogonal transform R_ENU_FLU = P_ENU_NED * R_NED_FRD * C_FRD_FLU."""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_ned_rad), math.sin(yaw_ned_rad)

    # R_NED_FRD = Rz(yaw) * Ry(pitch) * Rx(roll)
    r00 = cy * cp
    r01 = cy * sp * sr - sy * cr
    r02 = cy * sp * cr + sy * sr
    r10 = sy * cp
    r11 = sy * sp * sr + cy * cr
    r12 = sy * sp * cr - cy * sr
    r20 = -sp
    r21 = cp * sr
    r22 = cp * cr

    # P_ENU_NED = [[0,1,0],[1,0,0],[0,0,-1]], C_FRD_FLU = diag(1, -1, -1)
    # Row 0 = +Row1_NED * [1, -1, -1]
    # Row 1 = +Row0_NED * [1, -1, -1]
    # Row 2 = -Row2_NED * [1, -1, -1]
    r_enu_flu = [
        [+r10, -r11, -r12],
        [+r00, -r01, -r02],
        [-r20, +r21, +r22],
    ]
    return mat3_to_quat_xyzw(r_enu_flu)


def detect_win_host_ip() -> str:
    try:
        with open("/etc/resolv.conf", "r", encoding="utf-8") as f:
            for line in f:
                if line.strip().startswith("nameserver"):
                    ip = line.strip().split()[1]
                    if ip and not ip.startswith("127."):
                        return ip
    except OSError:
        pass
    return ""


class VTailMavlinkBridge(Node):
    def __init__(self):
        super().__init__("vtail_mavlink_bridge")
        self.declare_parameter("mavlink_url", "auto")
        self.declare_parameter("stream_hz", 30.0)
        self.declare_parameter("servo2_sign", 1.0)
        self.declare_parameter("servo4_sign", -1.0)
        self.declare_parameter("max_surf_deg", 25.0)
        self.declare_parameter("path_max_len", 800)

        self.mav_url_param = str(self.get_parameter("mavlink_url").value)
        self.stream_hz = float(self.get_parameter("stream_hz").value)
        self.s2_sign = float(self.get_parameter("servo2_sign").value)
        self.s4_sign = float(self.get_parameter("servo4_sign").value)
        self.max_surf_rad = math.radians(float(self.get_parameter("max_surf_deg").value))
        self.path_max = int(self.get_parameter("path_max_len").value)

        self.tf_br = TransformBroadcaster(self)
        self.pub_pose = self.create_publisher(PoseStamped, "/vtail/pose", 20)
        self.pub_path = self.create_publisher(Path, "/vtail/path", 10)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 20)
        self.pub_markers = self.create_publisher(MarkerArray, "/vtail/markers", 10)

        self.pub_gz_l = self.create_publisher(Float64, "/model/vtail_uav/joint/left_ruddervator_joint/cmd_pos", 20)
        self.pub_gz_r = self.create_publisher(Float64, "/model/vtail_uav/joint/right_ruddervator_joint/cmd_pos", 20)

        # Compatibility telemetry topics for vtail_response_plotter
        self.pub_fz_p = self.create_publisher(Float64, "/resp/fuzzy_pitch_deg", 20)
        self.pub_fz_y = self.create_publisher(Float64, "/resp/fuzzy_yaw_deg", 20)
        self.pub_fz_rvl = self.create_publisher(Float64, "/resp/fuzzy_rv_left_deg", 20)
        self.pub_fz_rvr = self.create_publisher(Float64, "/resp/fuzzy_rv_right_deg", 20)
        self.pub_va = self.create_publisher(Float64, "/resp/airspeed_ms", 20)
        self.pub_kp = self.create_publisher(Float64, "/resp/fuzzy_kp_pitch", 20)
        self.pub_ki = self.create_publisher(Float64, "/resp/fuzzy_ki_pitch", 20)
        self.pub_phase = self.create_publisher(String, "/resp/phase", 10)

        self.candidates = self._build_candidates()
        self.cand_idx = 0
        self.mav = None
        self.active_ep = ""
        self.last_connect_try = 0.0
        self.last_msg_ts = 0.0
        self.last_stream_req_ts = 0.0
        self.last_path_ts = 0.0

        self.path_msg = Path()
        self.prop_angle = 0.0
        self.last_tick = time.monotonic()

        # Live telemetry cache
        self.has_local_ned = False
        self.lat0_deg = None
        self.lon0_deg = None
        self.alt0_m = 0.0
        self.pos_enu = [0.0, 0.0, 0.25]
        self.roll_rad = 0.0
        self.pitch_rad = 0.0
        self.yaw_ned_rad = 0.0
        self.servo2_us = 1500
        self.servo3_us = 1000
        self.servo4_us = 1500
        self.airspeed_ms = 0.0
        self.alt_msl = 0.0
        self.mode_name = "WAIT_SITL"
        self.armed = False
        self.kp_pitch = 1.15
        self.ki_pitch = 3.10
        self.gain_text = "Waiting MAVLink..."

        self.get_logger().info(f"MAVLink->ROS2 Visual Bridge started. Candidates: {self.candidates}")
        self.timer = self.create_timer(0.02, self._on_timer)  # 50 Hz visual update

    def _build_candidates(self):
        if self.mav_url_param and self.mav_url_param.lower() != "auto":
            return [self.mav_url_param]
        cands = ["tcp:127.0.0.1:5763", "tcp:127.0.0.1:5763", "tcp:127.0.0.1:5762", "udpin:0.0.0.0:14555"]
        win_ip = detect_win_host_ip()
        if win_ip:
            cands.append(f"tcp:{win_ip}:5763")
            cands.append(f"tcp:{win_ip}:5762")
        return cands

    def _try_connect(self):
        now = time.monotonic()
        if now - self.last_connect_try < 1.2:
            return
        self.last_connect_try = now

        # Poll current open UDP listener first if active, else cycle candidates
        ep = self.candidates[self.cand_idx % len(self.candidates)]
        self.cand_idx += 1
        try:
            conn = mavutil.mavlink_connection(ep, source_system=254, source_component=192)
            try:
                conn.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, 0,
                )
            except Exception:
                pass
            hb = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=0.8 if ep.startswith("udpin") else 1.6)
            if hb is not None and hb.get_srcSystem() > 0:
                conn.target_system = hb.get_srcSystem()
                conn.target_component = hb.get_srcComponent()
                self.mav = conn
                self.active_ep = ep
                self.last_msg_ts = now
                self.last_stream_req_ts = 0.0
                self.get_logger().info(
                    f"Connected live to ArduPilot MAVLink [{ep}] sys={conn.target_system}"
                )
                self._request_streams()
                return
            conn.close()
        except Exception:
            pass

    def _request_streams(self):
        if self.mav is None:
            return
        now = time.monotonic()
        if now - self.last_stream_req_ts < 4.0:
            return
        self.last_stream_req_ts = now
        us = int(1e6 / max(5.0, self.stream_hz))
        mids = [
            mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
            mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
            mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
            mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
            mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD,
        ]
        for mid in mids:
            try:
                self.mav.mav.command_long_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    mid,
                    us,
                    0, 0, 0, 0, 0,
                )
            except Exception:
                pass
        try:
            self.mav.mav.request_data_stream_send(
                self.mav.target_system,
                self.mav.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                int(self.stream_hz),
                1,
            )
        except Exception:
            pass

    def _poll_mavlink(self):
        if self.mav is None:
            self._try_connect()
            return
        now = time.monotonic()
        while True:
            try:
                msg = self.mav.recv_match(blocking=False)
            except Exception:
                msg = None
            if msg is None:
                break
            tp = msg.get_type()
            if tp == "BAD_DATA":
                continue
            self.last_msg_ts = now

            if tp == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.mode_name = MODE_NAMES.get(int(msg.custom_mode), f"MODE_{msg.custom_mode}")
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif tp == "ATTITUDE":
                self.roll_rad = float(msg.roll)
                self.pitch_rad = float(msg.pitch)
                self.yaw_ned_rad = float(msg.yaw)
            elif tp == "LOCAL_POSITION_NED":
                self.has_local_ned = True
                # NED (x=N, y=E, z=D) -> ENU (x=E, y=N, z=U)
                self.pos_enu = [float(msg.y), float(msg.x), max(0.18, float(-msg.z))]
            elif tp == "GLOBAL_POSITION_INT" and not self.has_local_ned:
                lat = msg.lat * 1e-7
                lon = msg.lon * 1e-7
                rel_alt = msg.relative_alt * 1e-3
                if self.lat0_deg is None and abs(lat) > 0.1:
                    self.lat0_deg = lat
                    self.lon0_deg = lon
                    self.alt0_m = rel_alt
                if self.lat0_deg is not None:
                    d_n = (lat - self.lat0_deg) * 111319.5
                    d_e = (lon - self.lon0_deg) * 111319.5 * math.cos(math.radians(self.lat0_deg))
                    self.pos_enu = [d_e, d_n, max(0.18, rel_alt)]
            elif tp == "SERVO_OUTPUT_RAW":
                self.servo2_us = int(msg.servo2_raw)
                self.servo3_us = int(msg.servo3_raw)
                self.servo4_us = int(msg.servo4_raw)
            elif tp == "VFR_HUD":
                self.airspeed_ms = float(msg.airspeed)
                self.alt_msl = float(msg.alt)
            elif tp == "STATUSTEXT":
                txt = msg.text.rstrip("\x00") if isinstance(msg.text, str) else msg.text.decode("ascii", "ignore").rstrip("\x00")
                if "Fuzzy" in txt:
                    self.gain_text = txt
                    m_kp = re.search(r"P\[([0-9.\-]+)", txt)
                    if m_kp:
                        try:
                            self.kp_pitch = float(m_kp.group(1))
                        except ValueError:
                            pass

        self._request_streams()
        if now - self.last_msg_ts > 5.0:
            self.get_logger().warn(f"MAVLink timeout on [{self.active_ep}], reconnecting...")
            try:
                self.mav.close()
            except Exception:
                pass
            self.mav = None
            self.mode_name = "RECONNECTING"

    def _on_timer(self):
        t_wall = time.monotonic()
        dt = max(0.001, min(0.1, t_wall - self.last_tick))
        self.last_tick = t_wall

        self._poll_mavlink()

        now_ros = self.get_clock().now().to_msg()
        qx, qy, qz, qw = ned_frd_euler_to_enu_flu_quat(self.roll_rad, self.pitch_rad, self.yaw_ned_rad)
        x_e, y_n, z_u = self.pos_enu

        # 1. Publish world -> base_link TF & PoseStamped (Gazebo chase camera follows /vtail/pose)
        tf_b = TransformStamped()
        tf_b.header.stamp = now_ros
        tf_b.header.frame_id = "world"
        tf_b.child_frame_id = "base_link"
        tf_b.transform.translation.x = x_e
        tf_b.transform.translation.y = y_n
        tf_b.transform.translation.z = z_u
        tf_b.transform.rotation.x = qx
        tf_b.transform.rotation.y = qy
        tf_b.transform.rotation.z = qz
        tf_b.transform.rotation.w = qw

        # Ground-projected TF for local RViz grid tracking everywhere
        yaw_enu = math.pi * 0.5 - self.yaw_ned_rad
        half_y = 0.5 * yaw_enu
        tf_g = TransformStamped()
        tf_g.header.stamp = now_ros
        tf_g.header.frame_id = "world"
        tf_g.child_frame_id = "vehicle_ground"
        tf_g.transform.translation.x = x_e
        tf_g.transform.translation.y = y_n
        tf_g.transform.translation.z = 0.0
        tf_g.transform.rotation.z = math.sin(half_y)
        tf_g.transform.rotation.w = math.cos(half_y)
        self.tf_br.sendTransform([tf_b, tf_g])

        ps = PoseStamped()
        ps.header.stamp = now_ros
        ps.header.frame_id = "world"
        ps.pose.position.x = x_e
        ps.pose.position.y = y_n
        ps.pose.position.z = z_u
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        self.pub_pose.publish(ps)

        # 2. Trajectory Path (~10 Hz)
        if t_wall - self.last_path_ts >= 0.10:
            self.last_path_ts = t_wall
            self.path_msg.header.stamp = now_ros
            self.path_msg.header.frame_id = "world"
            self.path_msg.poses.append(ps)
            if len(self.path_msg.poses) > self.path_max:
                self.path_msg.poses.pop(0)
            self.pub_path.publish(self.path_msg)

        # 3. Map ArduPlane SERVO2/SERVO4 PWM (1000-2000 us) -> URDF & Gazebo joints
        s2_norm = max(-1.0, min(1.0, (self.servo2_us - 1500.0) / 500.0))
        s4_norm = max(-1.0, min(1.0, (self.servo4_us - 1500.0) / 500.0))
        ql_rad = self.s2_sign * s2_norm * self.max_surf_rad
        qr_rad = self.s4_sign * s4_norm * self.max_surf_rad

        thr_norm = max(0.0, min(1.0, (self.servo3_us - 1000.0) / 1000.0))
        prop_rate = 12.0 + thr_norm * 70.0 if (self.armed or thr_norm > 0.05) else 0.0
        self.prop_angle = (self.prop_angle + prop_rate * dt) % (2.0 * math.pi)

        js = JointState()
        js.header.stamp = now_ros
        js.name = ["left_ruddervator_joint", "right_ruddervator_joint", "propeller_joint"]
        js.position = [ql_rad, qr_rad, self.prop_angle]
        self.pub_js.publish(js)

        self.pub_gz_l.publish(Float64(data=ql_rad))
        self.pub_gz_r.publish(Float64(data=qr_rad))

        # 4. Plotter topics & RViz2 HUD Markers
        self.pub_fz_p.publish(Float64(data=math.degrees(self.pitch_rad)))
        yaw_deg_wrap = (math.degrees(self.yaw_ned_rad) + 180.0) % 360.0 - 180.0
        self.pub_fz_y.publish(Float64(data=yaw_deg_wrap))
        self.pub_fz_rvl.publish(Float64(data=math.degrees(ql_rad)))
        self.pub_fz_rvr.publish(Float64(data=math.degrees(-qr_rad)))
        self.pub_va.publish(Float64(data=self.airspeed_ms))
        self.pub_kp.publish(Float64(data=self.kp_pitch))
        self.pub_ki.publish(Float64(data=self.ki_pitch))
        self.pub_phase.publish(String(data=f"SITL [{self.mode_name}] {'ARMED' if self.armed else 'DISARMED'}"))

        ma = MarkerArray()
        rw_n = Marker()
        rw_n.header.frame_id = "world"
        rw_n.header.stamp = now_ros
        rw_n.ns = "sitl_runway_north"
        rw_n.id = 0
        rw_n.type = Marker.CUBE
        rw_n.action = Marker.ADD
        rw_n.pose.position.x = 0.0
        rw_n.pose.position.y = 1350.0
        rw_n.pose.position.z = -0.05
        rw_n.pose.orientation.w = 1.0
        rw_n.scale.x = 20.0
        rw_n.scale.y = 2900.0
        rw_n.scale.z = 0.08
        rw_n.color.r = 0.16
        rw_n.color.g = 0.18
        rw_n.color.b = 0.22
        rw_n.color.a = 0.85
        ma.markers.append(rw_n)

        hud = Marker()
        hud.header.frame_id = "base_link"
        hud.header.stamp = now_ros
        hud.ns = "sitl_hud"
        hud.id = 1
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.z = 0.48
        hud.pose.orientation.w = 1.0
        hud.scale.z = 0.14
        hud.color.r = 0.95
        hud.color.g = 0.98
        hud.color.b = 1.0
        hud.color.a = 1.0
        hud.text = (
            f"SITL {self.mode_name} | Va={self.airspeed_ms:.1f} m/s | Alt={z_u:.1f} m\n"
            f"R={math.degrees(self.roll_rad):.1f} P={math.degrees(self.pitch_rad):.1f} Y={yaw_deg_wrap:.1f} deg | S2={self.servo2_us} S4={self.servo4_us}"
        )
        ma.markers.append(hud)
        self.pub_markers.publish(ma)


def main():
    rclpy.init()
    node = VTailMavlinkBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
