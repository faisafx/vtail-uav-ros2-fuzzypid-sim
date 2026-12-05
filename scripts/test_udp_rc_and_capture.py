"""Smoke-test RC_Keyboard_Controller_ROS2.py, Windows->WSL2 UDP CMD/TEL, Gazebo Screenshot, and RViz2 window capture."""

import ctypes
import os
import socket
import subprocess
import sys
import time
import tkinter as tk
from PIL import ImageGrab

sys.path.insert(0, r"C:\VTail_ROS2_Gazebo_FuzzyPID")
import RC_Keyboard_Controller_ROS2 as rc_mod  # noqa: E402


def test_rc_gui_smoke():
    root = tk.Tk()
    app = rc_mod.VTailRCControllerApp(root)
    print(f"RC_APP_INIT_OK wsl_ip={app.wsl_ip} targets={app.targets} has_pygame={rc_mod.HAS_PYGAME}")
    root.after(250, root.destroy)
    root.mainloop()
    print("RC_APP_TK_LOOP_OK")


def find_windows_rects():
    user32 = ctypes.windll.user32
    WNDENUMPROC = ctypes.WINFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p)
    found = []

    def cb(hwnd, _):
        if r_ok := (user32.IsWindowVisible(hwnd)):
            pass
        length = user32.GetWindowTextLengthW(hwnd)
        if length <= 0:
            return True
        buf = ctypes.create_unicode_buffer(length + 1)
        user32.GetWindowTextW(hwnd, buf, length + 1)
        title = buf.value
        class RECT(ctypes.Structure):
            _fields_ = [("left", ctypes.c_long), ("top", ctypes.c_long),
                        ("right", ctypes.c_long), ("bottom", ctypes.c_long)]
        rect = RECT()
        user32.GetWindowRect(hwnd, ctypes.byref(rect))
        if (rect.right - rect.left) > 250 and (rect.bottom - rect.top) > 200:
            found.append((title, (rect.left, rect.top, rect.right, rect.bottom)))
        return True

    user32.EnumWindows(WNDENUMPROC(cb), 0)
    return found


def main():
    test_rc_gui_smoke()

    wsl_ip = rc_mod.detect_wsl_ip()
    print(f"Detected WSL IP: {wsl_ip}")

    # Convert line endings & clear capture flag
    subprocess.run(
        ["wsl", "-d", "ArduPilotUbuntu", "-e", "bash", "-lc",
         "sed -i 's/\\r$//' /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/verify_gui_and_rc.sh; rm -f /tmp/do_capture_now"],
        check=True
    )

    # Start ROS 2 + RViz2 + Gazebo GUI verification in background
    proc = subprocess.Popen(
        ["wsl", "-d", "ArduPilotUbuntu", "-e", "bash",
         "/mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/verify_gui_and_rc.sh"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.05)

    tel_samples = []
    t0 = time.monotonic()
    sent_active = False

    try:
        while time.monotonic() - t0 < 22.0:
            # Send Pitch +12 deg, Yaw +15 deg, Roll 0, Va=40 m/s, Gust=0, bench_hold=0, reset=0
            pkt = b"CMD 0 12.00 15.00 0.00 40.00 0.000 0 0"
            for ip in ({wsl_ip, "127.0.0.1"}):
                try:
                    sock.sendto(pkt, (ip, 14565))
                except OSError:
                    pass

            try:
                data, addr = sock.recvfrom(512)
                txt = data.decode("ascii", errors="ignore").strip()
                if txt.startswith("TEL "):
                    tel_samples.append((round(time.monotonic() - t0, 2), addr[0], txt))
                    if len(tel_samples) >= 35 and not sent_active:
                        # Give GUI a moment to stabilize (~10s since launch) before trigger
                        if time.monotonic() - t0 >= 11.5:
                            sent_active = True
                            # Grab desktop / RViz2 window screenshots from Windows side BEFORE stopping!
                            wins = find_windows_rects()
                            print(f"Visible top windows at t={time.monotonic()-t0:.1f}s: {[t for t,_ in wins]}")
                            for idx, (title, box) in enumerate(wins):
                                tl = title.lower()
                                if not any(k in tl for k in ("rviz", "gazebo", "gz", "vtail", "ogre", "sim")):
                                    continue
                                l, t, r, b = box
                                try:
                                    img = ImageGrab.grab(bbox=(max(0, l), max(0, t), r, b), all_screens=True)
                                    fname = "verify_rviz_win.png" if "rviz" in tl else f"verify_win_{idx}.png"
                                    outp = os.path.join(r"C:\VTail_ROS2_Gazebo_FuzzyPID\scripts", fname)
                                    img.save(outp)
                                    print(f"Saved Windows-captured screenshot: {outp} ({r-l}x{b-t})")
                                except Exception as ex:
                                    print(f"Window capture warn ({title}): {ex}")
                            # Tell WSL script to take Gazebo /gui/screenshot & exit cleanly
                            subprocess.run(
                                ["wsl", "-d", "ArduPilotUbuntu", "-e", "touch", "/tmp/do_capture_now"],
                                check=False
                            )
                            break
            except (socket.timeout, OSError):
                pass
            time.sleep(0.05)

        if not sent_active:
            subprocess.run(["wsl", "-d", "ArduPilotUbuntu", "-e", "touch", "/tmp/do_capture_now"], check=False)

        out, _ = proc.communicate(timeout=20)
        print("=== WSL VERIFY OUTPUT ===")
        print(out)
    finally:
        if proc.poll() is None:
            proc.terminate()
        sock.close()

    print(f"Total UDP TEL packets received on Windows: {len(tel_samples)}")
    if tel_samples:
        print(f"First TEL: {tel_samples[0]}")
        print(f"Last  TEL: {tel_samples[-1]}")


if __name__ == "__main__":
    main()
