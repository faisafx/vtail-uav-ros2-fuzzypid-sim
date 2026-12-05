"""Remote RC USB Joystick & Keyboard Controller for ROS 2 + RViz2 + Gazebo V-Tail Fuzzy-PID."""

import os
import socket
import subprocess
import time
import tkinter as tk
from tkinter import ttk

try:
    import pygame
    HAS_PYGAME = True
except ImportError:
    HAS_PYGAME = False


def detect_wsl_ip():
    try:
        out = subprocess.check_output(
            ["wsl", "-d", "ArduPilotUbuntu", "-e", "hostname", "-I"],
            stderr=subprocess.DEVNULL, text=True, timeout=3.0
        ).strip()
        for tok in out.split():
            if "." in tok and not tok.startswith("127."):
                return tok
    except Exception:
        pass
    return "127.0.0.1"


class VTailRCControllerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Remote RC & Keyboard - V-Tail Fuzzy-PID (ROS 2 / Gazebo / RViz2)")
        self.root.geometry("620x650")
        self.root.resizable(False, False)

        self.wsl_ip = detect_wsl_ip()
        self.targets = [(self.wsl_ip, 14565)]
        if self.wsl_ip != "127.0.0.1":
            self.targets.append(("127.0.0.1", 14565))
        self.active_target = self.targets[0]

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            try:
                self.sock.ioctl(socket.SIO_UDP_CONNRESET, False)
            except OSError:
                pass
        self.sock.bind(("0.0.0.0", 0))
        self.sock.setblocking(False)

        # Flight control variables
        self.mode_auto = tk.IntVar(value=0)       # 0 = Manual RC/Keyboard, 1 = Auto U-01..U-04
        self.bench_hold = tk.IntVar(value=0)      # 0 = Free Flight, 1 = Wind Tunnel Bench Hold
        self.pitch_cmd = tk.DoubleVar(value=0.0)
        self.yaw_cmd = tk.DoubleVar(value=0.0)
        self.roll_cmd = tk.DoubleVar(value=0.0)
        self.va_cmd = tk.DoubleVar(value=40.0)
        self.gust_cmd = tk.DoubleVar(value=0.0)
        self.spring_center = tk.BooleanVar(value=True)
        self.use_usb_joy = tk.BooleanVar(value=False)
        self.inv_pitch = tk.BooleanVar(value=False)

        self.reset_flag = 0
        self.pressed_keys = set()
        self.last_tel_ts = 0.0
        self.joy = None

        if HAS_PYGAME:
            pygame.init()
            pygame.joystick.init()

        self._build_ui()
        self._scan_joystick()
        self._bind_keys()
        self._tick()

    def _build_ui(self):
        pad = {"padx": 10, "pady": 5}

        # Telemetry Header
        hdr = ttk.LabelFrame(self.root, text="Telemetri Real-Time ROS 2 (Embedded Coder Fuzzy-PID vs Classic PID)")
        hdr.pack(fill="x", **pad)
        self.lbl_conn = ttk.Label(hdr, text=f"Menunggu node ROS 2 ({self.wsl_ip}:14565)...", font=("Segoe UI", 9, "bold"))
        self.lbl_conn.pack(anchor="w", padx=8, pady=2)
        self.lbl_att = ttk.Label(hdr, text="Pitch/Yaw/Roll: -", font=("Consolas", 9))
        self.lbl_att.pack(anchor="w", padx=8, pady=2)
        self.lbl_srv = ttk.Label(hdr, text="Ruddervator V-Tail: -", font=("Consolas", 9))
        self.lbl_srv.pack(anchor="w", padx=8, pady=2)
        self.lbl_gain = ttk.Label(hdr, text="Fuzzy Adaptive Gains: -", font=("Consolas", 9), foreground="#0B5394")
        self.lbl_gain.pack(anchor="w", padx=8, pady=3)

        # Mode & View Controls
        mf = ttk.LabelFrame(self.root, text="Mode Terbang & Kamera")
        mf.pack(fill="x", **pad)
        r1 = ttk.Frame(mf)
        r1.pack(fill="x", padx=6, pady=4)
        ttk.Radiobutton(r1, text="Manual RC / Keyboard [M]", variable=self.mode_auto, value=0, takefocus=False).pack(side="left", padx=4)
        ttk.Radiobutton(r1, text="Auto Demo U-01..U-04 [M]", variable=self.mode_auto, value=1, takefocus=False).pack(side="left", padx=6)
        ttk.Checkbutton(r1, text="Wind Tunnel Bench (Diam) [T]", variable=self.bench_hold, takefocus=False).pack(side="right", padx=6)

        r2 = ttk.Frame(mf)
        r2.pack(fill="x", padx=6, pady=4)
        ttk.Button(r2, text="Netral Stik [Space]", takefocus=False, command=self._center_sticks).pack(side="left", padx=3)
        ttk.Button(r2, text="Reset Posisi [C]", takefocus=False, command=self._trigger_reset).pack(side="left", padx=3)
        ttk.Button(r2, text="Step +12° Pitch", takefocus=False, command=lambda: self._preset(12.0, 0.0, 0.0, 0.0)).pack(side="left", padx=3)
        ttk.Button(r2, text="Yaw Kick +15°", takefocus=False, command=lambda: self._preset(0.0, 15.0, 0.0, 0.0)).pack(side="left", padx=3)
        ttk.Button(r2, text="U-03 (+16/+16)", takefocus=False, command=lambda: self._preset(16.0, 16.0, 0.0, 0.0)).pack(side="left", padx=3)

        # Physical USB RC Transmitter Frame
        jf = ttk.LabelFrame(self.root, text="Remote RC USB / Gamepad Fisik (EdgeTX / RadioMaster / FlySky / HID)")
        jf.pack(fill="x", **pad)
        jr = ttk.Frame(jf)
        jr.pack(fill="x", padx=6, pady=4)
        self.lbl_joy = ttk.Label(jr, text="Tidak ada USB RC terdeteksi (pakai Keyboard/Slider)", font=("Segoe UI", 9))
        self.lbl_joy.pack(side="left", padx=4)
        ttk.Button(jr, text="Scan USB RC", takefocus=False, command=self._scan_joystick).pack(side="right", padx=4)
        ttk.Checkbutton(jr, text="Aktifkan Stik USB", variable=self.use_usb_joy, takefocus=False).pack(side="right", padx=4)
        ttk.Checkbutton(jr, text="Invert Pitch", variable=self.inv_pitch, takefocus=False).pack(side="right", padx=4)

        # Sliders
        sf = ttk.LabelFrame(self.root, text="Stik Virtual / Keyboard Live")
        sf.pack(fill="x", **pad)
        specs = [
            ("Pitch [W/S atau Panah Atas/Bawah] (deg)", self.pitch_cmd, -20.0, 20.0, 0.5),
            ("Yaw Ruddervator [Q / E] (deg)", self.yaw_cmd, -25.0, 25.0, 0.5),
            ("Roll Bank / Belok [A / D] (deg)", self.roll_cmd, -35.0, 35.0, 0.5),
            ("Airspeed Va [R / F] (30-50 m/s)", self.va_cmd, 28.0, 52.0, 0.5),
            ("Wind Gust Injection [Tahan G]", self.gust_cmd, -0.5, 0.5, 0.05),
        ]
        for label, var, lo, hi, res in specs:
            row = ttk.Frame(sf)
            row.pack(fill="x", padx=8, pady=3)
            ttk.Label(row, text=label, width=38).pack(side="left")
            ttk.Label(row, textvariable=var, width=6, font=("Consolas", 9, "bold")).pack(side="right")
            tk.Scale(row, from_=lo, to=hi, resolution=res, orient="horizontal",
                     variable=var, showvalue=False, length=190).pack(side="right", padx=4)

        b_row = ttk.Frame(sf)
        b_row.pack(fill="x", padx=8, pady=4)
        ttk.Checkbutton(b_row, text="Auto-Center saat tombol dilepas", variable=self.spring_center, takefocus=False).pack(side="left")
        for lbl, spd in [("30 m/s", 30.0), ("40 m/s", 40.0), ("50 m/s", 50.0)]:
            ttk.Button(b_row, text=lbl, width=7, takefocus=False, command=lambda v=spd: self.va_cmd.set(v)).pack(side="right", padx=3)

        # Help hint
        hf = ttk.LabelFrame(self.root, text="Panduan Singkat Kontrol")
        hf.pack(fill="x", **pad)
        ttk.Label(
            hf,
            text=(
                "• Klik jendela ini agar tombol keyboard aktif: W/S (Pitch), A/D (Bank Turn), Q/E (Yaw), R/F (Speed), G (Gust).\n"
                "• Tekan [T] untuk mode Diam di Depan Kamera (Wind Tunnel) agar defleksi ekor V-Tail terlihat sangat jelas!\n"
                "• Tekan [M] untuk memutar ulang Demo Otomatis Skripsi (U-01..U-04), atau geser tombol preset di atas.\n"
                "• Jika mencolokkan Remote RC via USB (HID Joystick), klik [Scan USB RC] lalu centang [Aktifkan Stik USB]."
            ),
            justify="left",
        ).pack(anchor="w", padx=8, pady=4)

    def _scan_joystick(self):
        if not HAS_PYGAME:
            self.lbl_joy.config(text="pygame tidak tersedia — mode Keyboard/Slider aktif")
            return
        pygame.joystick.quit()
        pygame.joystick.init()
        n = pygame.joystick.get_count()
        if n > 0:
            self.joy = pygame.joystick.Joystick(0)
            self.joy.init()
            self.use_usb_joy.set(True)
            self.lbl_joy.config(text=f"TERDETEKSI: {self.joy.get_name()} ({self.joy.get_numaxes()} axis)", foreground="#1E8449")
        else:
            self.joy = None
            self.use_usb_joy.set(False)
            self.lbl_joy.config(text="USB RC belum terpasang (pakai Keyboard W/S/A/D/Q/E atau Slider)", foreground="#555555")

    def _bind_keys(self):
        self.root.bind("<KeyPress>", self._on_key_press)
        self.root.bind("<KeyRelease>", self._on_key_release)

    def _on_key_press(self, event):
        k = event.keysym.lower()
        if k == "space":
            self._center_sticks()
            return "break"
        if k == "c":
            self._trigger_reset()
            return "break"
        if k == "m":
            self.mode_auto.set(0 if self.mode_auto.get() else 1)
            return "break"
        if k == "t":
            self.bench_hold.set(0 if self.bench_hold.get() else 1)
            return "break"
        if k == "r":
            self.va_cmd.set(min(52.0, round(self.va_cmd.get() + 2.0, 1)))
            return "break"
        if k == "f":
            self.va_cmd.set(max(28.0, round(self.va_cmd.get() - 2.0, 1)))
            return "break"
        if k in ("w", "s", "a", "d", "q", "e", "g", "up", "down", "left", "right"):
            if self.mode_auto.get() == 1:
                self.mode_auto.set(0)
            self.pressed_keys.add(k)
            return "break"
        return None

    def _on_key_release(self, event):
        k = event.keysym.lower()
        self.pressed_keys.discard(k)
        if self.spring_center.get() and k in ("w", "s", "a", "d", "q", "e", "g", "up", "down", "left", "right"):
            if not any(x in self.pressed_keys for x in ("w", "s", "up", "down")):
                self.pitch_cmd.set(0.0)
            if not any(x in self.pressed_keys for x in ("q", "e")):
                self.yaw_cmd.set(0.0)
            if not any(x in self.pressed_keys for x in ("a", "d", "left", "right")):
                self.roll_cmd.set(0.0)
            if "g" not in self.pressed_keys:
                self.gust_cmd.set(0.0)

    def _center_sticks(self):
        self.pressed_keys.clear()
        self.pitch_cmd.set(0.0)
        self.yaw_cmd.set(0.0)
        self.roll_cmd.set(0.0)
        self.gust_cmd.set(0.0)

    def _trigger_reset(self):
        self._center_sticks()
        self.reset_flag = 1

    def _preset(self, p, y, r, g):
        self.mode_auto.set(0)
        self.pitch_cmd.set(p)
        self.yaw_cmd.set(y)
        self.roll_cmd.set(r)
        self.gust_cmd.set(g)

    def _update_inputs(self):
        # 1. USB RC Joystick priority if active
        if self.use_usb_joy.get() and self.joy is not None and HAS_PYGAME:
            pygame.event.pump()
            na = self.joy.get_numaxes()
            def ax(idx):
                v = self.joy.get_axis(idx) if idx < na else 0.0
                return 0.0 if abs(v) < 0.04 else v
            # Typical Mode 2 HID map: ax0=Ail(Roll), ax1=Ele(Pitch), ax2=Thr(Va), ax3=Rud(Yaw)
            r_val = ax(0) * 35.0
            p_val = (-ax(1) if not self.inv_pitch.get() else ax(1)) * 20.0
            t_raw = (self.joy.get_axis(2) if na > 2 else 0.0)
            va_val = 40.0 + (-t_raw) * 10.0
            y_val = (ax(3) if na > 3 else 0.0) * 25.0
            self.roll_cmd.set(round(r_val, 1))
            self.pitch_cmd.set(round(p_val, 1))
            self.va_cmd.set(round(max(28.0, min(52.0, va_val)), 1))
            self.yaw_cmd.set(round(y_val, 1))
            return

        # 2. Keyboard step slewing
        if any(k in self.pressed_keys for k in ("w", "up")):
            self.pitch_cmd.set(min(20.0, round(self.pitch_cmd.get() + 2.5, 1)))
        elif any(k in self.pressed_keys for k in ("s", "down")):
            self.pitch_cmd.set(max(-20.0, round(self.pitch_cmd.get() - 2.5, 1)))

        if "e" in self.pressed_keys:
            self.yaw_cmd.set(min(25.0, round(self.yaw_cmd.get() + 3.0, 1)))
        elif "q" in self.pressed_keys:
            self.yaw_cmd.set(max(-25.0, round(self.yaw_cmd.get() - 3.0, 1)))

        if any(k in self.pressed_keys for k in ("d", "right")):
            self.roll_cmd.set(min(35.0, round(self.roll_cmd.get() + 3.5, 1)))
        elif any(k in self.pressed_keys for k in ("a", "left")):
            self.roll_cmd.set(max(-35.0, round(self.roll_cmd.get() - 3.5, 1)))

        if "g" in self.pressed_keys:
            self.gust_cmd.set(0.35)

    def _tick(self):
        self._update_inputs()

        pkt = f"CMD {self.mode_auto.get()} {self.pitch_cmd.get():.2f} {self.yaw_cmd.get():.2f} {self.roll_cmd.get():.2f} {self.va_cmd.get():.2f} {self.gust_cmd.get():.3f} {self.bench_hold.get()} {self.reset_flag}".encode("ascii")
        self.reset_flag = 0
        for t in self.targets:
            try:
                self.sock.sendto(pkt, t)
            except OSError:
                pass

        while True:
            try:
                data, addr = self.sock.recvfrom(512)
            except BlockingIOError:
                break
            except OSError:
                break
            txt = data.decode("ascii", errors="ignore").strip()
            if txt.startswith("TEL "):
                self.active_target = addr
                self.last_tel_ts = time.monotonic()
                parts = txt.split("|", 1)
                nums = parts[0].split()[1:]
                phase = parts[1] if len(parts) > 1 else ""
                if len(nums) >= 13:
                    fp, fy, fr, cp, cy, rvl, rvr, kp, ki, kd, va, ma, bh = nums[:13]
                    self.lbl_conn.config(text=f"TERHUBUNG ke ROS 2 ({addr[0]}) | {phase}", foreground="#1E8449")
                    self.lbl_att.config(text=f"Fuzzy-PID: Pitch={fp}° Yaw={fy}° Roll={fr}°  |  Classic: Pitch={cp}° Yaw={cy}°")
                    self.lbl_srv.config(text=f"Ruddervator: RV_L={rvl}°  RV_R={rvr}°  |  Airspeed Va={va} m/s")
                    self.lbl_gain.config(text=f"Fuzzy Gains: Kp={kp}  Ki={ki}  Kd={kd}")

        if time.monotonic() - self.last_tel_ts > 2.5 and self.last_tel_ts > 0:
            self.lbl_conn.config(text=f"Koneksi ROS 2 terputus (menunggu {self.wsl_ip}:14565...)", foreground="#B22222")

        self.root.after(40, self._tick)


def main():
    root = tk.Tk()
    VTailRCControllerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
