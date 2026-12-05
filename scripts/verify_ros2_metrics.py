#!/usr/bin/env python3
"""Subscribe to ROS 2 /resp/* topics for 1 full 24s cycle, compute metrics, and save clean plot/JSON."""

import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


class MetricsCollector(Node):
    def __init__(self):
        super().__init__("vtail_metrics_collector")
        self.keys = [
            "ref_pitch_deg", "fuzzy_pitch_deg", "classic_pitch_deg",
            "ref_yaw_deg", "fuzzy_yaw_deg", "classic_yaw_deg",
            "fuzzy_rv_left_deg", "fuzzy_rv_right_deg",
            "classic_rv_left_deg", "classic_rv_right_deg",
            "fuzzy_kp_pitch", "fuzzy_ki_pitch", "fuzzy_kd_pitch",
            "airspeed_ms", "wind_gust_norm", "sim_time_s",
        ]
        self.cur = {k: 0.0 for k in self.keys}
        self.rows = []
        self.phase = ""
        for k in self.keys:
            self.create_subscription(Float64, f"/resp/{k}", lambda m, kk=k: self._set(kk, m.data), 50)
        self.create_subscription(String, "/resp/phase", self._on_phase, 10)
        self.create_timer(0.02, self._tick)

    def _set(self, k, v):
        self.cur[k] = float(v)

    def _on_phase(self, m):
        self.phase = m.data

    def _tick(self):
        if self.phase:
            self.rows.append({"t": self.cur["sim_time_s"], "phase": self.phase, **self.cur})


def main():
    rclpy.init()
    node = MetricsCollector()
    t_start = time.monotonic()
    while rclpy.ok() and (time.monotonic() - t_start) < 26.5:
        rclpy.spin_once(node, timeout_sec=0.01)
        if len(node.rows) > 100 and node.cur["sim_time_s"] >= 23.8:
            break

    rows = node.rows
    node.destroy_node()
    rclpy.shutdown()

    def ph(prefix):
        return [r for r in rows if r["phase"].startswith(prefix)]

    u2b = ph("U-02b")
    u2a = ph("U-02a")
    u3  = ph("U-03")
    u4  = ph("U-04")

    def max_abs(rs, k):
        return round(max(abs(r[k]) for r in rs), 3) if rs else None

    def peak_os(rs, key, target):
        if not rs:
            return None
        mx = max(r[key] for r in rs)
        return round(max(0.0, (mx - target) / max(1e-6, target) * 100.0), 2)

    summary = {
        "total_samples": len(rows),
        "t_range_s": [round(rows[0]["t"], 2), round(rows[-1]["t"], 2)],
        "U02b_PitchStep_OS_pct": {"FuzzyPID": peak_os(u2b, "fuzzy_pitch_deg", 12.0), "ClassicPID": peak_os(u2b, "classic_pitch_deg", 12.0)},
        "U02b_PitchToYaw_MaxCoupling_deg": {"FuzzyPID": max_abs(u2b, "fuzzy_yaw_deg"), "ClassicPID": max_abs(u2b, "classic_yaw_deg")},
        "U02a_YawToPitch_MaxCoupling_deg": {"FuzzyPID": max_abs(u2a, "fuzzy_pitch_deg"), "ClassicPID": max_abs(u2a, "classic_pitch_deg")},
        "U03_Simul_PitchTrackMax_deg": {"FuzzyPID": round(max(r["fuzzy_pitch_deg"] for r in u3), 2) if u3 else None, "ClassicPID": round(max(r["classic_pitch_deg"] for r in u3), 2) if u3 else None},
        "U03_Simul_YawTrackMax_deg": {"FuzzyPID": round(max(r["fuzzy_yaw_deg"] for r in u3), 2) if u3 else None, "ClassicPID": round(max(r["classic_yaw_deg"] for r in u3), 2) if u3 else None},
        "U04_Gust_MaxPitch_deg": {"FuzzyPID": max_abs(u4, "fuzzy_pitch_deg"), "ClassicPID": max_abs(u4, "classic_pitch_deg")},
        "U04_Gust_MaxYaw_deg": {"FuzzyPID": max_abs(u4, "fuzzy_yaw_deg"), "ClassicPID": max_abs(u4, "classic_yaw_deg")},
        "Fuzzy_Kp_Range": [round(min(r["fuzzy_kp_pitch"] for r in rows if r["fuzzy_kp_pitch"] > 0), 3),
                           round(max(r["fuzzy_kp_pitch"] for r in rows), 3)],
        "Fuzzy_Ki_Range": [round(min(r["fuzzy_ki_pitch"] for r in rows if r["fuzzy_ki_pitch"] > 0), 3),
                           round(max(r["fuzzy_ki_pitch"] for r in rows), 3)],
        "Fuzzy_RV_Deg_Range": [round(min(min(r["fuzzy_rv_left_deg"], r["fuzzy_rv_right_deg"]) for r in rows), 2),
                               round(max(max(r["fuzzy_rv_left_deg"], r["fuzzy_rv_right_deg"]) for r in rows), 2)],
    }

    out_json = "/mnt/c/VTail_ROS2_Gazebo_FuzzyPID/ROS2_ClosedLoop_Metrics.json"
    with open(out_json, "w") as f:
        json.dump(summary, f, indent=2)
    print("METRICS JSON:", json.dumps(summary, indent=2))

    t = [r["t"] for r in rows]
    plt.rcParams.update({"font.size": 8.5, "axes.grid": True, "grid.alpha": 0.25})
    fig, axs = plt.subplots(2, 2, figsize=(11.5, 6.8), dpi=180)
    fig.suptitle("ROS 2 C++ Embedded Coder Fuzzy-PID vs Classic PID V-Tail (24s Isolated U-01..U-04)", fontweight="bold")

    axs[0, 0].plot(t, [r["ref_pitch_deg"] for r in rows], "k:", lw=1.3, label="Setpoint Pitch")
    axs[0, 0].plot(t, [r["classic_pitch_deg"] for r in rows], "--", color="#C0392B", lw=1.3, label="Classic PID (Hard Clamp)")
    axs[0, 0].plot(t, [r["fuzzy_pitch_deg"] for r in rows], "-", color="#00529B", lw=1.7, label="Fuzzy-PID (Embedded C)")
    axs[0, 0].set_title("(a) Pitch Tracking, Yaw->Pitch Coupling & Gust", fontweight="bold")
    axs[0, 0].set_ylabel("Pitch (deg)"); axs[0, 0].legend(loc="upper right", fontsize=7.5)

    axs[0, 1].plot(t, [r["ref_yaw_deg"] for r in rows], "k:", lw=1.3, label="Setpoint Yaw")
    axs[0, 1].plot(t, [r["classic_yaw_deg"] for r in rows], "--", color="#C0392B", lw=1.3, label="Classic PID")
    axs[0, 1].plot(t, [r["fuzzy_yaw_deg"] for r in rows], "-", color="#00529B", lw=1.7, label="Fuzzy-PID (Embedded C)")
    axs[0, 1].set_title("(b) Yaw Tracking & Pitch->Yaw Coupling", fontweight="bold")
    axs[0, 1].set_ylabel("Yaw (deg)"); axs[0, 1].legend(loc="upper right", fontsize=7.5)

    axs[1, 0].plot(t, [r["classic_rv_left_deg"] for r in rows], "--", color="#C0392B", alpha=0.75, lw=1.1, label="Classic RV_L")
    axs[1, 0].plot(t, [r["fuzzy_rv_left_deg"] for r in rows], "-", color="#00529B", lw=1.5, label="Fuzzy RV_L")
    axs[1, 0].plot(t, [r["fuzzy_rv_right_deg"] for r in rows], "-", color="#1E8449", lw=1.5, label="Fuzzy RV_R")
    axs[1, 0].axhline(25, color="#666", ls=":", lw=0.8); axs[1, 0].axhline(-25, color="#666", ls=":", lw=0.8)
    axs[1, 0].set_title("(c) V-Tail Ruddervator Deflections (+-25 deg Limit)", fontweight="bold")
    axs[1, 0].set_ylabel("Deflection (deg)"); axs[1, 0].set_xlabel("Time (s)"); axs[1, 0].legend(loc="lower left", fontsize=7.5)

    axs[1, 1].plot(t, [r["fuzzy_kp_pitch"] for r in rows], "-", color="#00529B", lw=1.5, label="Adaptive Kp_p")
    axs[1, 1].plot(t, [r["fuzzy_ki_pitch"] for r in rows], "-", color="#D35400", lw=1.4, label="Adaptive Ki_p")
    axs[1, 1].plot(t, [r["airspeed_ms"] * 0.1 for r in rows], ":", color="#1E8449", lw=1.6, label="Airspeed Va (x10 m/s)")
    axs[1, 1].set_title("(d) Online Mamdani Self-Tuning Gains & V0/Va Envelope", fontweight="bold")
    axs[1, 1].set_ylabel("Gain / Va*0.1"); axs[1, 1].set_xlabel("Time (s)"); axs[1, 1].legend(loc="upper right", fontsize=7.5)

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = "/mnt/c/VTail_ROS2_Gazebo_FuzzyPID/ROS2_VTail_Response_Plot.png"
    fig.savefig(out_png, dpi=180)
    print("SAVED PLOT:", out_png)


if __name__ == "__main__":
    main()
