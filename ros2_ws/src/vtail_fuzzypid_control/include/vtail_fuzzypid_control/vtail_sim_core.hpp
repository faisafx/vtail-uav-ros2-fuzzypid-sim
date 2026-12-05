#pragma once

#include <algorithm>
#include <cmath>

namespace vtail_sim {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;
constexpr double kDt = 0.004;               // 250 Hz controller & physics step
constexpr double kCosG = 0.8090169943749474; // cos(36 deg)
constexpr double kSinG = 0.5877852522924731; // sin(36 deg)
constexpr double kV0Nominal = 40.0;          // Nominal design airspeed (m/s)
constexpr double kMaxSurfDeg = 25.0;         // Physical ruddervator max deflection

struct VTailState {
  double theta_rad = 0.0;
  double q_rad_s = 0.0;
  double psi_rad = 0.0;     // Short/Dutch-roll yaw around heading_base
  double r_rad_s = 0.0;
  double heading_base_rad = 0.0; // Bank-to-turn heading accumulation in free flight
  double phi_rad = 0.0;
  double rv_l_norm = 0.0;
  double rv_r_norm = 0.0;
  double pos_x = 0.0;
  double pos_y = 0.0;
  double pos_z = 4.5;
};

struct AeroDeriv {
  double damp_p, wn_p2, abs_m_de, m_dr;
  double damp_y, wn_y2, abs_n_dr, n_de;
};

inline AeroDeriv compute_aero_deriv(double va_ms) {
  const double v = std::max(va_ms, 15.0);
  const double rho = 1.225;
  const double q_bar = 0.5 * rho * v * v;
  const double b = 1.40;
  const double c_bar = 0.215;
  const double S = b * c_bar;
  const double m = 2.15;
  const double Iyy = 0.135;
  const double Izz = 0.210;

  const double Z_alpha = (q_bar * S / (m * v)) * 4.85;
  const double M_alpha = (q_bar * S * c_bar / Iyy) * (-1.15);
  const double M_q     = (q_bar * S * c_bar * c_bar / (2.0 * Iyy * v)) * (-12.4);
  const double M_de    = (q_bar * S * c_bar / Iyy) * (-1.35);
  const double M_dr    = (q_bar * S * c_bar / Iyy) * (-0.18);

  const double Y_beta  = (q_bar * S / (m * v)) * 0.42;
  const double N_beta  = (q_bar * S * b / Izz) * 0.145;
  const double N_r     = (q_bar * S * b * b / (2.0 * Izz * v)) * (-0.185);
  const double N_dr    = (q_bar * S * b / Izz) * (-0.115);
  const double N_de    = (q_bar * S * b / Izz) * 0.045;

  return AeroDeriv{
      Z_alpha - M_q, -M_alpha, std::abs(M_de), M_dr,
      Y_beta - N_r,  N_beta,   std::abs(N_dr), N_de
  };
}

inline void step_actuator_250hz(double cmd_norm, double &state_norm) {
  const double cmd = std::clamp(cmd_norm, -1.0, 1.0);
  const double tau = 0.040;
  const double max_rate = 300.0 / 45.0;
  const double deriv = std::clamp((cmd - state_norm) / tau, -max_rate, max_rate);
  state_norm = std::clamp(state_norm + deriv * kDt, -1.0, 1.0);
}

inline void step_plant_rk4_250hz(
    VTailState &s,
    double cmd_rv_l_norm,
    double cmd_rv_r_norm,
    double cmd_roll_rad,
    double va_ms,
    double gust_pitch_norm,
    double gust_yaw_norm,
    bool bench_hold,
    double bench_y_offset) {
  step_actuator_250hz(cmd_rv_l_norm, s.rv_l_norm);
  step_actuator_250hz(cmd_rv_r_norm, s.rv_r_norm);

  const double de_act = (s.rv_r_norm + s.rv_l_norm) / (2.0 * kCosG);
  const double dr_act = (s.rv_r_norm - s.rv_l_norm) / (2.0 * kSinG);
  const AeroDeriv a = compute_aero_deriv(va_ms);

  const double tau_p = a.abs_m_de * (de_act + gust_pitch_norm) + a.m_dr * dr_act;
  const double tau_y = a.abs_n_dr * (dr_act + gust_yaw_norm) + a.n_de * de_act;

  auto f = [&](double th, double q, double ps, double r,
               double &dth, double &dq, double &dps, double &dr) {
    dth = q;
    dq = -a.damp_p * q - a.wn_p2 * th + tau_p;
    dps = r;
    dr = -a.damp_y * r - a.wn_y2 * ps + tau_y;
  };

  double k1_th, k1_q, k1_ps, k1_r;
  double k2_th, k2_q, k2_ps, k2_r;
  double k3_th, k3_q, k3_ps, k3_r;
  double k4_th, k4_q, k4_ps, k4_r;

  f(s.theta_rad, s.q_rad_s, s.psi_rad, s.r_rad_s, k1_th, k1_q, k1_ps, k1_r);
  f(s.theta_rad + 0.5 * kDt * k1_th, s.q_rad_s + 0.5 * kDt * k1_q,
    s.psi_rad + 0.5 * kDt * k1_ps, s.r_rad_s + 0.5 * kDt * k1_r, k2_th, k2_q, k2_ps, k2_r);
  f(s.theta_rad + 0.5 * kDt * k2_th, s.q_rad_s + 0.5 * kDt * k2_q,
    s.psi_rad + 0.5 * kDt * k2_ps, s.r_rad_s + 0.5 * kDt * k2_r, k3_th, k3_q, k3_ps, k3_r);
  f(s.theta_rad + kDt * k3_th, s.q_rad_s + kDt * k3_q,
    s.psi_rad + kDt * k3_ps, s.r_rad_s + kDt * k3_r, k4_th, k4_q, k4_ps, k4_r);

  s.theta_rad += (kDt / 6.0) * (k1_th + 2.0 * k2_th + 2.0 * k3_th + k4_th);
  s.q_rad_s   += (kDt / 6.0) * (k1_q  + 2.0 * k2_q  + 2.0 * k3_q  + k4_q);
  s.psi_rad   += (kDt / 6.0) * (k1_ps + 2.0 * k2_ps + 2.0 * k3_ps + k4_ps);
  s.r_rad_s   += (kDt / 6.0) * (k1_r  + 2.0 * k2_r  + 2.0 * k3_r  + k4_r);

  // Smooth first-order roll tracking + bank-to-turn yaw coordination
  const double target_phi = (std::abs(cmd_roll_rad) > 0.005)
                                ? cmd_roll_rad
                                : std::clamp(0.45 * s.r_rad_s, -0.45, 0.45);
  s.phi_rad += (target_phi - s.phi_rad) * (kDt / 0.14);

  if (bench_hold) {
    s.pos_x = 0.0;
    s.pos_y = bench_y_offset;
    s.pos_z = 2.0;
  } else {
    if (std::abs(cmd_roll_rad) > 0.005) {
      const double turn_rate = (9.81 / std::max(va_ms, 15.0)) * std::tan(std::clamp(s.phi_rad, -0.8, 0.8));
      s.heading_base_rad += turn_rate * kDt;
    }
    const double total_yaw_ros = -(s.heading_base_rad + s.psi_rad);
    const double ct = std::cos(s.theta_rad);
    const double st = std::sin(s.theta_rad);
    s.pos_x += va_ms * ct * std::cos(total_yaw_ros) * kDt;
    s.pos_y += va_ms * ct * std::sin(total_yaw_ros) * kDt;
    s.pos_z  = std::max(0.8, s.pos_z + va_ms * st * kDt);
  }
}

class ClassicPidVTailController {
 public:
  void reset(double pitch_rad, double yaw_rad) {
    int_i_p_ = 0.0;
    int_i_y_ = 0.0;
    d_lpf_p_ = pitch_rad;
    d_lpf_y_ = yaw_rad;
  }

  void step(double ref_pitch_rad, double ref_yaw_rad,
            double meas_pitch_rad, double meas_yaw_rad,
            double &rv_l_norm, double &rv_r_norm) {
    const double kp_p = 1.15, ki_p = 3.10, kd_p = 0.058;
    const double kp_y = 0.90, ki_y = 2.45, kd_y = 0.048;
    const double inv_tau = 52.6316;
    const double kb = 12.0;

    const double ep = ref_pitch_rad - meas_pitch_rad;
    const double dp_dot = inv_tau * (meas_pitch_rad - d_lpf_p_);
    const double up_unsat = kp_p * ep + int_i_p_ - kd_p * dp_dot;
    const double up = std::clamp(up_unsat, -1.0, 1.0);
    int_i_p_ += kDt * (ki_p * ep + kb * (up - up_unsat));
    d_lpf_p_ += kDt * dp_dot;

    const double ey = ref_yaw_rad - meas_yaw_rad;
    const double dy_dot = inv_tau * (meas_yaw_rad - d_lpf_y_);
    const double uy_unsat = kp_y * ey + int_i_y_ - kd_y * dy_dot;
    const double uy = std::clamp(uy_unsat, -1.0, 1.0);
    int_i_y_ += kDt * (ki_y * ey + kb * (uy - uy_unsat));
    d_lpf_y_ += kDt * dy_dot;

    rv_l_norm = std::clamp(kCosG * up - kSinG * uy, -1.0, 1.0);
    rv_r_norm = std::clamp(kCosG * up + kSinG * uy, -1.0, 1.0);
  }

 private:
  double int_i_p_ = 0.0;
  double int_i_y_ = 0.0;
  double d_lpf_p_ = 0.0;
  double d_lpf_y_ = 0.0;
};

}  // namespace vtail_sim
