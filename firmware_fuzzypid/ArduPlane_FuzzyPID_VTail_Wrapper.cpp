// ============================================================================
// WRAPPER KONTROLER FUZZY-PID V-TAIL UAV 1400mm UNTUK PIXHAWK 6C (ARDUPLANE)
// Target Firmware : ArduPilot Plane-4.7.3 (Pixhawk6C / STM32H743xx / ChibiOS)
// File            : ArduPlane_FuzzyPID_VTail_Wrapper.cpp
//
// Penulis  : Tim Skripsi UAV Middle-Wing V-Tail (WS 1.40 m, Fuselage 1050 mm)
// Deskripsi: Menghubungkan algoritma Fuzzy-PID & V-Tail Mixer (Simulink Coder)
//            ke subsistem aktuator servo ArduPlane pada frekuensi 250 Hz.
//
// Penyelarasan Resmi ArduPlane V4.7.3 & Proteksi Keselamatan Pixhawk 6C:
//   1. Dideklarasikan sebagai metode anggota `void Plane::vtail_fuzzypid_update()`
//      di `ArduPlane/Plane.h` dan dipanggil di `Plane::servos_output()`
//      (`ArduPlane/servos.cpp`) tepat SETELAH `channel_function_mixer(...)` dan
//      SEBELUM `SRV_Channels::calc_pwm()` agar keluaran `RV_L`/`RV_R` tidak
//      tertimpa mixer bawaan dan langsung terkirim ke PWM di siklus berjalan.
//   2. Tidak meng-#include berkas `.c` secara unity-build agar tidak bentrok
//      simbol ganda di kompilator Waf (`ant_glob(['*.S','*.c','*.cpp'])`).
//   3. Memakai getter publik `ahrs.get_pitch_rad()`, `ahrs.get_yaw_rad()`, dan
//      `ahrs.get_roll_rad()` karena anggota `ahrs.pitch`/`yaw` bersifat private.
//   4. Proteksi penuh (*bumpless transfer*): hanya aktif pada mode FBWA atau
//      STABILIZE tanpa RC failsafe/E-Stop; mode MANUAL dan mode otonom tetap
//      100% asli ArduPlane. Saat di darat/disarmed atau non-aktif, integrator
//      di-nolkan dan target heading terus disinkronkan ke heading aktual.
// ============================================================================

#include "Plane.h"
#include <cmath>

extern "C" {
#include "Pixhawk6C_FuzzyPID_VTail_Embed.h"
}

namespace {
bool fuzzypid_initialized = false;
bool was_active = false;
bool rudder_stick_active = false;
uint32_t last_gcs_gain_log_ms = 0;
float prev_ahrs_yaw_rad = 0.0f;
float meas_yaw_unwrapped_rad = 0.0f;
float yaw_target_rad = 0.0f;
float pitch_target_rad = 0.0f;

constexpr float YAW_STICK_DEADBAND = 0.03f;          // Deadband stick rudder (3%)
constexpr float YAW_MAX_CMD_RATE_RAD_S = radians(45.0f);  // Laju komando rudder pilot (45 deg/s)
constexpr float YAW_MAX_TARGET_LEAD_RAD = radians(18.0f); // Batas anti-windup setpoint yaw (+-18 deg)
constexpr float PITCH_REF_TAU_S = 0.16f;                  // Konstanta waktu pelunak acuan pitch (s)
constexpr float PITCH_MAX_SLEW_RAD_S = radians(45.0f);    // Laju perubahan acuan pitch maksimum (45 deg/s)
constexpr float V0_NOMINAL_MS = 40.0f;                    // Kecepatan desain nominal (rentang 30-50 m/s)
constexpr float ASPD_SCALE_MIN = 0.72f;                   // Batas bawah penguatan di atas 50 m/s (~55 m/s)
constexpr float ASPD_SCALE_MAX = 1.45f;                   // Batas atas penguatan di bawah 30 m/s (~27.5 m/s)
} // namespace

void Plane::vtail_fuzzypid_update(void)
{
    const float pitch_rad = ahrs.get_pitch_rad();
    const float yaw_rad   = ahrs.get_yaw_rad();
    const float roll_rad  = ahrs.get_roll_rad();

    // 1. Inisialisasi otomatis pada siklus pertama
    if (!fuzzypid_initialized) {
        Pixhawk6C_FuzzyPID_VTail_Embed_initialize();
        prev_ahrs_yaw_rad = yaw_rad;
        meas_yaw_unwrapped_rad = 0.0f;
        yaw_target_rad = 0.0f;
        pitch_target_rad = pitch_rad;
        Pixhawk6C_FuzzyPID_VTail_Embed_reset_states((real_T)pitch_rad, (real_T)meas_yaw_unwrapped_rad);
        fuzzypid_initialized = true;
        gcs().send_text(MAV_SEVERITY_INFO, "Fuzzy-PID V-Tail 1.4m (30-50m/s) Ready");
    }

    // 2. Selalu unwrap heading EKF3 secara inkremental (bebas diskontinuitas +-pi)
    const float dyaw = wrap_PI(yaw_rad - prev_ahrs_yaw_rad);
    prev_ahrs_yaw_rad = yaw_rad;
    meas_yaw_unwrapped_rad += dyaw;

    // 3. Gerbang keselamatan mode & E-stop/failsafe (MANUAL selalu 100% pass-through)
    const bool active_mode = (control_mode == &mode_fbwa || control_mode == &mode_stabilize)
                             && !failsafe.rc_failsafe
                             && !SRV_Channels::get_emergency_stop();

    if (!active_mode) {
        yaw_target_rad = meas_yaw_unwrapped_rad;
        pitch_target_rad = pitch_rad;
        Pixhawk6C_FuzzyPID_VTail_Embed_reset_states((real_T)pitch_rad, (real_T)meas_yaw_unwrapped_rad);
        was_active = false;
        rudder_stick_active = false;
        return;
    }

    // Transisi masuk ke FBWA/STABILIZE secara mulus (bumpless entry)
    if (!was_active) {
        yaw_target_rad = meas_yaw_unwrapped_rad;
        pitch_target_rad = pitch_rad;
        Pixhawk6C_FuzzyPID_VTail_Embed_reset_states((real_T)pitch_rad, (real_T)meas_yaw_unwrapped_rad);
        was_active = true;
        rudder_stick_active = false;
    }

    // 4. Proteksi kondisi darat / disarmed / idle sebelum lepas landas (cegah windup)
    const bool on_ground_idle = !arming.is_armed_and_safety_off() ||
                                (is_zero(get_throttle_input()) &&
                                 fabsf(relative_altitude) < 5.0f &&
                                 fabsf(barometer.get_climb_rate()) < 0.5f &&
                                 ahrs.groundspeed() < 3.0f);

    if (on_ground_idle) {
        yaw_target_rad = meas_yaw_unwrapped_rad;
        pitch_target_rad = pitch_rad;
        rudder_stick_active = false;
        Pixhawk6C_FuzzyPID_VTail_Embed_reset_states((real_T)pitch_rad, (real_T)meas_yaw_unwrapped_rad);
    } else {
        // Langkah waktu riil scheduler ArduPlane (nominal 0.004 s pada SCHED_LOOP_RATE = 250)
        const float dt = constrain_float(AP::scheduler().get_loop_period_s(), 0.001f, 0.02f);

        // Pelunak acuan pitch (reference shaper + slew limit 45 deg/s) cegah lonjakan step & windup
        const float raw_pitch_target_rad = radians(nav_pitch_cd * 0.01f);
        const float pitch_dot_cmd = constrain_float(
            (raw_pitch_target_rad - pitch_target_rad) / PITCH_REF_TAU_S,
            -PITCH_MAX_SLEW_RAD_S,
            PITCH_MAX_SLEW_RAD_S
        );
        pitch_target_rad += pitch_dot_cmd * dt;

        // Kompensasi belok terkoordinasi (bank-to-turn) agar kontroler yaw tidak melawan aileron
        if (fabsf(roll_rad) > radians(3.0f)) {
            float aspeed = 0.0f;
            if (!ahrs.airspeed_EAS(aspeed)) {
                aspeed = MAX((float)aparm.airspeed_min.get(), smoothed_airspeed);
            }
            aspeed = MAX(aspeed, 5.0f);
            const float bank_clamped = constrain_float(roll_rad, -radians(65.0f), radians(65.0f));
            const float turn_rate_rad_s = (GRAVITY_MSS / aspeed) * tanf(bank_clamped);
            yaw_target_rad += turn_rate_rad_s * dt;
        }

        // Input kemudi stick rudder pilot (-4500 s.d. +4500 cd) menggeser target heading halus
        const int16_t rudder_in_cd = (channel_rudder != nullptr) ? channel_rudder->get_control_in() : 0;
        const float rudder_norm = constrain_float((float)rudder_in_cd / 4500.0f, -1.0f, 1.0f);
        if (fabsf(rudder_norm) > YAW_STICK_DEADBAND) {
            yaw_target_rad += rudder_norm * YAW_MAX_CMD_RATE_RAD_S * dt;
            rudder_stick_active = true;
        } else if (rudder_stick_active) {
            // Begitu stick rudder dilepas kembali ke tengah, kunci heading saat ini (cegah yaw terus berputar)
            yaw_target_rad = meas_yaw_unwrapped_rad;
            rudder_stick_active = false;
        }

        // Pengaman anti-windup target heading agar tidak melampaui batas kemampuan belok fisik pesawat
        yaw_target_rad = constrain_float(
            yaw_target_rad,
            meas_yaw_unwrapped_rad - YAW_MAX_TARGET_LEAD_RAD,
            meas_yaw_unwrapped_rad + YAW_MAX_TARGET_LEAD_RAD
        );
    }

    // 5. Isi masukan ke model Simulink Embedded Coder
    Pixhawk6C_FuzzyPID_VTail_Embe_U.R_Pitch        = (real_T)pitch_target_rad;
    Pixhawk6C_FuzzyPID_VTail_Embe_U.R_Yaw          = (real_T)yaw_target_rad;
    Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Pitch_Rad = (real_T)pitch_rad;
    Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Yaw_Rad   = (real_T)meas_yaw_unwrapped_rad;

    // 6. Eksekusi 1 langkah Fuzzy-PID 25 aturan & V-Tail Mixer terdesaturasi
    Pixhawk6C_FuzzyPID_VTail_Embed_step();

    // 7. Penjaga keluaran finit & Airspeed Gain-Scheduling (V0 = 40 m/s untuk 30-50 m/s)
    if (!std::isfinite(Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_L) ||
        !std::isfinite(Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R)) {
        yaw_target_rad = meas_yaw_unwrapped_rad;
        pitch_target_rad = pitch_rad;
        Pixhawk6C_FuzzyPID_VTail_Embed_reset_states((real_T)pitch_rad, (real_T)meas_yaw_unwrapped_rad);
        return;
    }

    float aspd_now = 0.0f;
    float aspd_scale = 1.0f;
    if (ahrs.airspeed_EAS(aspd_now) && aspd_now > 5.0f) {
        aspd_scale = constrain_float(V0_NOMINAL_MS / aspd_now, ASPD_SCALE_MIN, ASPD_SCALE_MAX);
    }

    float rv_l_cd = (float)Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_L * aspd_scale;
    float rv_r_cd = (float)Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R * aspd_scale;
    const float max_rv = MAX(fabsf(rv_l_cd), fabsf(rv_r_cd));
    if (max_rv > 4500.0f) {
        const float desat = 4500.0f / max_rv;
        rv_l_cd *= desat;
        rv_r_cd *= desat;
    }
    rv_l_cd = constrain_float(rv_l_cd, -4500.0f, 4500.0f);
    rv_r_cd = constrain_float(rv_r_cd, -4500.0f, 4500.0f);

    SRV_Channels::set_output_scaled(SRV_Channel::k_vtail_left,  rv_l_cd);
    SRV_Channels::set_output_scaled(SRV_Channel::k_vtail_right, rv_r_cd);

    // 8. (Opsional) Log nilai gain adaptif Kp, Ki, Kd & airspeed scaler ke Mission Planner setiap 2 detik
    const uint32_t now_ms = AP_HAL::millis();
    if ((now_ms - last_gcs_gain_log_ms) > 2000U) {
        last_gcs_gain_log_ms = now_ms;
        gcs().send_text(MAV_SEVERITY_DEBUG,
            "Fuzzy-Gain sc=%.2f P[%.2f,%.2f,%.3f] Y[%.2f,%.2f,%.3f]",
            (double)aspd_scale,
            (double)Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[0],
            (double)Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[1],
            (double)Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[2],
            (double)Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Yaw[0],
            (double)Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Yaw[1],
            (double)Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Yaw[2]);
    }
}
