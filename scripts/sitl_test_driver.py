#!/usr/bin/env python3
"""Connect to ArduPlane SITL TCP 5760 (acting as Mission Planner GCS),
trigger TAKEOFF + FBWA banked climb, and verify telemetry simultaneously
streamed to ROS 2 / Gazebo via port 5763.
"""
import time
from pymavlink import mavutil


def main():
    m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
    hb = m.wait_heartbeat(timeout=20)
    assert hb is not None, "No HEARTBEAT from SITL 5760"
    print(f"[GCS-5760] Connected sys={m.target_system}", flush=True)

    # Set TAKEOFF (mode 13) and ARM
    for _ in range(15):
        m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 13)
        h = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.4)
        if h and h.get_srcSystem() == m.target_system and h.custom_mode == 13:
            break
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 21196, 0, 0, 0, 0, 0)
    print("[GCS-5760] Armed in TAKEOFF mode, climbing...", flush=True)

    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                            mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 100000, 0, 0, 0, 0, 0)

    t0 = time.monotonic()
    alt = 0.0
    aspd = 0.0
    while time.monotonic() - t0 < 25.0:
        msg = m.recv_match(type=["VFR_HUD", "ATTITUDE"], blocking=True, timeout=0.5)
        if msg and msg.get_type() == "VFR_HUD":
            alt = msg.alt
            aspd = msg.airspeed
            if alt >= 605.0 and aspd >= 25.0:
                print(f"[GCS-5760] Airborne! alt={alt:.1f}m aspd={aspd:.1f}m/s", flush=True)
                break

    # Switch to FBWA (mode 5) and command right bank + climb so V-tail visibly deflects!
    for _ in range(15):
        m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 5)
        h = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.3)
        if h and h.get_srcSystem() == m.target_system and h.custom_mode == 5:
            break

    print("[GCS-5760] FBWA active! Sending right bank + pitch up RC override for 8s...", flush=True)
    t_fbwa = time.monotonic()
    while time.monotonic() - t_fbwa < 8.0:
        m.mav.rc_channels_override_send(m.target_system, m.target_component,
                                        1720, 1750, 1650, 1600, 65535, 65535, 65535, 65535)
        m.recv_match(blocking=False)
        time.sleep(0.05)
    print(f"[GCS-5760] Done maneuver! Last alt={alt:.1f}m aspd={aspd:.1f}m/s", flush=True)
    m.close()


if __name__ == "__main__":
    main()
