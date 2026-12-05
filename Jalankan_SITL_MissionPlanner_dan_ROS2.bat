@echo off
title ArduPlane SITL + Mission Planner + ROS 2 / RViz2 / Gazebo 3D Visualizer
echo ============================================================================
echo   LIVE SITL + MISSION PLANNER (AUTO POPUP) + ROS 2 / RViz2 / GAZEBO 3D
echo ============================================================================
echo   1. Mission Planner  : Auto-open ^& Auto-Connect via UDP 14550
echo   2. Remote RC SITL   : Auto-open jendela kontrol Keyboard (TCP Port 5762)
echo   3. RViz2 ^& Gazebo   : Sinkron real-time 30 Hz via MAVLink (TCP Port 5763)
echo ============================================================================
echo.

REM 1. Pop up Mission Planner visibly if not already running
tasklist /FI "IMAGENAME eq MissionPlanner.exe" 2>NUL | find /I "MissionPlanner.exe" >NUL
if errorlevel 1 (
    if exist "C:\Program Files (x86)\Mission Planner\MissionPlanner.exe" (
        echo [1/4] Membuka Mission Planner ke layar depan...
        start "Mission Planner" "C:\Program Files (x86)\Mission Planner\MissionPlanner.exe"
    ) else (
        echo [WARN] MissionPlanner.exe tidak ditemukan di C:\Program Files ^(x86^)\Mission Planner\
    )
) else (
    echo [1/4] Mission Planner sudah terbuka di Windows.
)

REM 2. Start relay TCP 5760 <-> UDP 14550 so Mission Planner AutoConnect links automatically
echo [2/4] Menyalakan relay MAVLink TCP 5760 ^<-^> Mission Planner UDP 14550...
start "SITL->MP UDP 14550 Relay" /MIN python "C:\VTail_ROS2_Gazebo_FuzzyPID\scripts\sitl_mp_udp14550_relay.py"

REM 3. Open Remote RC & Keyboard controller for SITL (Port 5762)
if exist "C:\SKRIPSIKUUU\Remote_RC_Keyboard_SITL.py" (
    echo [3/4] Membuka Remote RC Keyboard SITL ^(Port 5762^)...
    start "Remote RC SITL (Port 5762)" python "C:\SKRIPSIKUUU\Remote_RC_Keyboard_SITL.py"
)

REM 4. Start WSL ArduPlane V-Tail SITL + ROS 2 + RViz2 + Gazebo Harmonic
echo [4/4] Menyalakan SITL V-Tail + ROS 2 + RViz2 + Gazebo Harmonic...
wsl -d ArduPilotUbuntu -e bash -lc "sed -i 's/\r$//' /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/launch_sitl_and_ros2.sh; bash /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/launch_sitl_and_ros2.sh"
pause
