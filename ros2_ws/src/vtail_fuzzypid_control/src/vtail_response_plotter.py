#!/usr/bin/env python3
"""Live ROS 2 4-panel response monitor for KRTI V-Tail Fuzzy-PID vs Classic PID."""

import collections
import os
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String


class VTailResponsePlotter(Node):
    def __init__(self):
        super().__init__("vtail_response_plotter")
        self.declare_parameter("headless_png", "")
        self.declare_parameter("max_samples", 450)
        self.max_n = int(self.get_parameter("max_samples").value)
        self.headless_png = str(self.get_parameter("headless_png").value)

        self.t0 = time.monotonic()
        self.ts = collections.deque(maxlen=self.max_n)
        self.keys = [
            "ref_pitch_deg", "fuzzy_pitch_deg", "classic_pitch_deg",
            "ref_yaw_deg", "fuzzy_yaw_deg", "classic_yaw_deg",
            "fuzzy_rv_left_deg", "fuzzy_rv_right_deg",
            "classic_rv_left_deg", "classic_rv_right_deg",
            "fuzzy_kp_pitch", "fuzzy_ki_pitch", "fuzzy_kd_pitch",
            "airspeed_ms", "wind_gust_norm",
        ]
        self.cur = {k: 0.0 for k in self.keys}
        self.hist = {k: collections.deque(maxlen=self.max_n) for k in self.keys}
        self.phase = "Initializing..."

        for k in self.keys:
            self.create_subscription(Float64, f"/resp/{k}", lambda msg, kk=k: self._on_val(kk, msg.data), 20)
        self.create_subscription(String, "/resp/phase", self._on_phase, 10)
        self.create_timer(0.05, self._sample_tick)

    def _on_val(self, k, v):
        self.cur[k] = float(v)

    def _on_phase(self, msg):
        self.phase = msg.data

    def _sample_tick(self):
        self.ts.append(time.monotonic() - self.t0)
        for k in self.keys:
            self.hist[k].append(self.cur[k])


def main():
    import matplotlib
    rclpy.init()
    node = VTailResponsePlotter()
    if node.headless_png:
        matplotlib.use("Agg")
    else:
        matplotlib.use("Qt5Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 8.5, "axes.grid": True, "grid.alpha": 0.25})
    fig, axs = plt.subplots(2, 2, figsize=(11.0, 6.8), dpi=110)
    fig.suptitle("ROS 2 Live Closed-Loop V-Tail Responses: Embedded Fuzzy-PID vs Classic PID (250 Hz)", fontweight="bold")

    ax_p, ax_y = axs[0, 0], axs[0, 1]
    ax_rv, ax_g = axs[1, 0], axs[1, 1]

    lp_ref, = ax_p.plot([], [], "k:", lw=1.4, label="Setpoint Pitch")
    lp_cl,  = ax_p.plot([], [], "--", color="#C0392B", lw=1.3, label="Classic PID (Hard Clamp)")
    lp_fz,  = ax_p.plot([], [], "-", color="#00529B", lw=1.8, label="Proposed Fuzzy-PID (ROS2 C++)")
    ax_p.set_title("(a) Respon Pitch & Coupling Yaw->Pitch", fontweight="bold")
    ax_p.set_ylabel("Pitch (deg)")
    ax_p.legend(loc="upper right", fontsize=7.5)

    ly_ref, = ax_y.plot([], [], "k:", lw=1.4, label="Setpoint Yaw")
    ly_cl,  = ax_y.plot([], [], "--", color="#C0392B", lw=1.3, label="Classic PID")
    ly_fz,  = ax_y.plot([], [], "-", color="#00529B", lw=1.8, label="Proposed Fuzzy-PID")
    ax_y.set_title("(b) Respon Yaw & Coupling Pitch->Yaw", fontweight="bold")
    ax_y.set_ylabel("Yaw (deg)")
    ax_y.legend(loc="upper right", fontsize=7.5)

    lrv_cl, = ax_rv.plot([], [], "--", color="#C0392B", alpha=0.7, lw=1.1, label="Classic RV_L")
    lrv_fzl, = ax_rv.plot([], [], "-", color="#00529B", lw=1.6, label="Fuzzy RV_L")
    lrv_fzr, = ax_rv.plot([], [], "-", color="#1E8449", lw=1.6, label="Fuzzy RV_R")
    ax_rv.axhline(25.0, color="#666", ls="--", lw=0.8)
    ax_rv.axhline(-25.0, color="#666", ls="--", lw=0.8)
    ax_rv.set_title("(c) Defleksi Ruddervator V-Tail & Desaturasi", fontweight="bold")
    ax_rv.set_ylabel("Defleksi (deg)")
    ax_rv.set_xlabel("Waktu (s)")
    ax_rv.legend(loc="upper right", fontsize=7.5)

    lg_kp, = ax_g.plot([], [], "-", color="#00529B", lw=1.6, label="Kp Pitch")
    lg_ki, = ax_g.plot([], [], "-", color="#D35400", lw=1.4, label="Ki Pitch")
    lg_va, = ax_g.plot([], [], ":", color="#1E8449", lw=1.5, label="Va (x10 m/s)")
    ax_g.set_title("(d) Adaptasi Gain Fuzzy Mamdani & Airspeed", fontweight="bold")
    ax_g.set_ylabel("Gain / Va*0.1")
    ax_g.set_xlabel("Waktu (s)")
    ax_g.legend(loc="upper right", fontsize=7.5)

    if not node.headless_png:
        plt.ion()
        plt.tight_layout(rect=[0, 0, 1, 0.94])
        plt.show(block=False)

    last_draw = time.monotonic()
    last_save = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            if now - last_draw >= 0.12 and len(node.ts) > 5:
                last_draw = now
                t = list(node.ts)
                lp_ref.set_data(t, list(node.hist["ref_pitch_deg"]))
                lp_cl.set_data(t, list(node.hist["classic_pitch_deg"]))
                lp_fz.set_data(t, list(node.hist["fuzzy_pitch_deg"]))
                ly_ref.set_data(t, list(node.hist["ref_yaw_deg"]))
                ly_cl.set_data(t, list(node.hist["classic_yaw_deg"]))
                ly_fz.set_data(t, list(node.hist["fuzzy_yaw_deg"]))
                lrv_cl.set_data(t, list(node.hist["classic_rv_left_deg"]))
                lrv_fzl.set_data(t, list(node.hist["fuzzy_rv_left_deg"]))
                lrv_fzr.set_data(t, list(node.hist["fuzzy_rv_right_deg"]))
                lg_kp.set_data(t, list(node.hist["fuzzy_kp_pitch"]))
                lg_ki.set_data(t, list(node.hist["fuzzy_ki_pitch"]))
                lg_va.set_data(t, [v * 0.1 for v in node.hist["airspeed_ms"]])

                xmin, xmax = t[0], max(t[-1], t[0] + 1.0)
                for ax in (ax_p, ax_y, ax_rv, ax_g):
                    ax.set_xlim(xmin, xmax)
                    ax.relim()
                    ax.autoscale_view(scalex=False, scaley=True)
                ax_p.set_title(f"(a) Respon Pitch | Fase: {node.phase}", fontweight="bold")

                if node.headless_png and (now - last_save >= 1.0):
                    last_save = now
                    plt.tight_layout(rect=[0, 0, 1, 0.94])
                    fig.savefig(node.headless_png, dpi=140)
                elif not node.headless_png:
                    fig.canvas.draw_idle()
                    plt.pause(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
