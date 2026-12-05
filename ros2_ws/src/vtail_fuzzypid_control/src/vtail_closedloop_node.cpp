#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "vtail_fuzzypid_control/vtail_sim_core.hpp"

extern "C" {
#include "vtail_fuzzypid_control/Pixhawk6C_FuzzyPID_VTail_Embed.h"
}

using namespace std::chrono_literals;

namespace {

struct ScenarioInput {
  std::string phase_label;
  double ref_pitch_deg;
  double ref_yaw_deg;
  double cmd_roll_deg;
  double airspeed_ms;
  double gust_pitch_norm;
  double gust_yaw_norm;
};

ScenarioInput eval_demo_scenario(double t_cyc) {
  if (t_cyc < 2.0) {
    return {"U-01 Trim (40 m/s)", 0.0, 0.0, 0.0, 40.0, 0.0, 0.0};
  } else if (t_cyc < 4.8) {
    return {"U-02b Pitch Step (+12 deg)", 12.0, 0.0, 0.0, 40.0, 0.0, 0.0};
  } else if (t_cyc < 6.6) {
    return {"Settle_Pitch Trim (0 deg)", 0.0, 0.0, 0.0, 40.0, 0.0, 0.0};
  } else if (t_cyc < 9.4) {
    return {"U-02a Yaw Step (+15 deg, Coupling)", 0.0, 15.0, 0.0, 40.0, 0.0, 0.0};
  } else if (t_cyc < 11.2) {
    return {"Settle_Yaw Trim (0 deg)", 0.0, 0.0, 0.0, 40.0, 0.0, 0.0};
  } else if (t_cyc < 14.0) {
    return {"U-03 Simultaneous (+16/+16 deg)", 16.0, 16.0, 0.0, 40.0, 0.0, 0.0};
  } else if (t_cyc < 18.0) {
    const double frac = (t_cyc - 14.0) / 4.0;
    const double va = (frac < 0.5) ? (30.0 + 20.0 * (frac / 0.5)) : 50.0;
    const double yaw_cmd = (frac < 0.75) ? 8.0 : 0.0;
    const double p_cmd = (frac < 0.75) ? 4.0 : 0.0;
    return {"V30->V50 Envelope (Schedule V0/Va)", p_cmd, yaw_cmd, 0.0, va, 0.0, 0.0};
  } else if (t_cyc < 19.8) {
    return {"Settle_Env Trim (0 deg)", 0.0, 0.0, 0.0, 40.0, 0.0, 0.0};
  } else if (t_cyc < 23.0) {
    const double gt = t_cyc - 19.8;
    const bool active = (gt >= 0.3 && gt <= 1.5);
    const double gp = active ? (0.30 + 0.08 * std::sin(12.0 * gt)) : 0.0;
    const double gy = active ? (0.14 * std::cos(9.0 * gt)) : 0.0;
    return {"U-04 Wind Gust Rejection (8 m/s)", 0.0, 0.0, 0.0, 40.0, gp, gy};
  } else {
    return {"Return to Trim", 0.0, 0.0, 0.0, 40.0, 0.0, 0.0};
  }
}

geometry_msgs::msg::Quaternion rpy_aviation_to_ros_quat(double phi, double theta_up, double psi_right) {
  tf2::Quaternion q;
  q.setRPY(phi, -theta_up, -psi_right);
  geometry_msgs::msg::Quaternion gm;
  gm.x = q.x();
  gm.y = q.y();
  gm.z = q.z();
  gm.w = q.w();
  return gm;
}

}  // namespace

class VTailClosedLoopNode : public rclcpp::Node {
 public:
  VTailClosedLoopNode() : Node("vtail_closedloop_node") {
    declare_parameter<std::string>("scenario", "rc_udp");
    declare_parameter<bool>("loop_demo", true);
    declare_parameter<bool>("enable_wrapper_shaper", true);
    declare_parameter<bool>("bench_hold", false);
    declare_parameter<double>("classic_offset_y", -2.2);
    declare_parameter<double>("cmd_pitch_deg", 0.0);
    declare_parameter<double>("cmd_yaw_deg", 0.0);
    declare_parameter<double>("cmd_roll_deg", 0.0);
    declare_parameter<double>("airspeed_ms", 40.0);
    declare_parameter<double>("wind_gust_norm", 0.0);

    init_udp_socket(14565);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    pub_js_fuzzy_     = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
    pub_js_classic_   = create_publisher<sensor_msgs::msg::JointState>("/classic/joint_states", 20);
    pub_pose_fuzzy_   = create_publisher<geometry_msgs::msg::PoseStamped>("/vtail/pose", 20);
    pub_pose_classic_ = create_publisher<geometry_msgs::msg::PoseStamped>("/classic/pose", 20);
    pub_path_fuzzy_   = create_publisher<nav_msgs::msg::Path>("/vtail/path", 10);
    pub_path_classic_ = create_publisher<nav_msgs::msg::Path>("/classic/path", 10);
    pub_markers_      = create_publisher<visualization_msgs::msg::MarkerArray>("/vtail/markers", 10);
    pub_phase_        = create_publisher<std_msgs::msg::String>("/resp/phase", 10);

    pub_gz_fz_l_ = create_publisher<std_msgs::msg::Float64>("/model/vtail_uav/joint/left_ruddervator_joint/cmd_pos", 20);
    pub_gz_fz_r_ = create_publisher<std_msgs::msg::Float64>("/model/vtail_uav/joint/right_ruddervator_joint/cmd_pos", 20);
    pub_gz_cl_l_ = create_publisher<std_msgs::msg::Float64>("/model/vtail_classic/joint/left_ruddervator_joint/cmd_pos", 20);
    pub_gz_cl_r_ = create_publisher<std_msgs::msg::Float64>("/model/vtail_classic/joint/right_ruddervator_joint/cmd_pos", 20);

    pub_ref_p_  = create_publisher<std_msgs::msg::Float64>("/resp/ref_pitch_deg", 50);
    pub_fz_p_   = create_publisher<std_msgs::msg::Float64>("/resp/fuzzy_pitch_deg", 50);
    pub_cl_p_   = create_publisher<std_msgs::msg::Float64>("/resp/classic_pitch_deg", 50);
    pub_ref_y_  = create_publisher<std_msgs::msg::Float64>("/resp/ref_yaw_deg", 50);
    pub_fz_y_   = create_publisher<std_msgs::msg::Float64>("/resp/fuzzy_yaw_deg", 50);
    pub_cl_y_   = create_publisher<std_msgs::msg::Float64>("/resp/classic_yaw_deg", 50);
    pub_fz_rvl_ = create_publisher<std_msgs::msg::Float64>("/resp/fuzzy_rv_left_deg", 50);
    pub_fz_rvr_ = create_publisher<std_msgs::msg::Float64>("/resp/fuzzy_rv_right_deg", 50);
    pub_cl_rvl_ = create_publisher<std_msgs::msg::Float64>("/resp/classic_rv_left_deg", 50);
    pub_cl_rvr_ = create_publisher<std_msgs::msg::Float64>("/resp/classic_rv_right_deg", 50);
    pub_kp_p_   = create_publisher<std_msgs::msg::Float64>("/resp/fuzzy_kp_pitch", 50);
    pub_ki_p_   = create_publisher<std_msgs::msg::Float64>("/resp/fuzzy_ki_pitch", 50);
    pub_kd_p_   = create_publisher<std_msgs::msg::Float64>("/resp/fuzzy_kd_pitch", 50);
    pub_va_     = create_publisher<std_msgs::msg::Float64>("/resp/airspeed_ms", 50);
    pub_gust_   = create_publisher<std_msgs::msg::Float64>("/resp/wind_gust_norm", 50);
    pub_sim_t_  = create_publisher<std_msgs::msg::Float64>("/resp/sim_time_s", 50);

    reset_simulation();
    timer_ = create_wall_timer(20ms, std::bind(&VTailClosedLoopNode::on_timer, this));
    RCLCPP_INFO(get_logger(), "V-Tail Fuzzy-PID 250Hz Node Ready (UDP RC port 14565 listening).");
  }

  ~VTailClosedLoopNode() override {
    if (udp_fd_ >= 0) ::close(udp_fd_);
  }

 private:
  void init_udp_socket(int port) {
    udp_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_fd_ < 0) return;
    int flags = ::fcntl(udp_fd_, F_GETFL, 0);
    ::fcntl(udp_fd_, F_SETFL, flags | O_NONBLOCK);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(udp_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      ::close(udp_fd_);
      udp_fd_ = -1;
    }
  }

  void poll_udp_rc() {
    if (udp_fd_ < 0) return;
    char buf[256];
    sockaddr_in sender{};
    socklen_t slen = sizeof(sender);
    while (true) {
      ssize_t n = ::recvfrom(udp_fd_, buf, sizeof(buf) - 1, 0,
                             reinterpret_cast<sockaddr *>(&sender), &slen);
      if (n <= 0) break;
      buf[n] = '\0';
      rc_client_ = sender;
      has_rc_client_ = true;
      last_rc_rx_ = std::chrono::steady_clock::now();

      int mode = 0, bench = 0, rst = 0;
      double cp = 0.0, cy = 0.0, cr = 0.0, va = 40.0, gust = 0.0;
      if (std::sscanf(buf, "CMD %d %lf %lf %lf %lf %lf %d %d",
                      &mode, &cp, &cy, &cr, &va, &gust, &bench, &rst) >= 7) {
        rc_mode_auto_ = (mode != 0);
        rc_pitch_deg_ = std::clamp(cp, -22.0, 22.0);
        rc_yaw_deg_ = std::clamp(cy, -25.0, 25.0);
        rc_roll_deg_ = std::clamp(cr, -40.0, 40.0);
        rc_airspeed_ms_ = std::clamp(va, 25.0, 55.0);
        rc_gust_norm_ = std::clamp(gust, -0.8, 0.8);
        rc_bench_hold_ = (bench != 0);
        if (rst != 0) {
          reset_simulation();
        }
      }
    }
  }

  void send_udp_telem(const ScenarioInput &sc, double fz_rvl_deg, double fz_rvr_deg, bool bench_hold) {
    if (udp_fd_ < 0 || !has_rc_client_) return;
    char msg[320];
    int len = std::snprintf(
        msg, sizeof(msg),
        "TEL %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.3f %.3f %.4f %.1f %d %d|%s",
        fz_state_.theta_rad * vtail_sim::kRad2Deg,
        fz_state_.psi_rad * vtail_sim::kRad2Deg,
        fz_state_.phi_rad * vtail_sim::kRad2Deg,
        cl_state_.theta_rad * vtail_sim::kRad2Deg,
        cl_state_.psi_rad * vtail_sim::kRad2Deg,
        fz_rvl_deg,
        fz_rvr_deg,
        Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[0],
        Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[1],
        Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[2],
        sc.airspeed_ms,
        rc_mode_auto_ ? 1 : 0,
        bench_hold ? 1 : 0,
        sc.phase_label.c_str());
    if (len > 0) {
      ::sendto(udp_fd_, msg, static_cast<size_t>(len), 0,
               reinterpret_cast<sockaddr *>(&rc_client_), sizeof(rc_client_));
    }
  }

  void reset_simulation() {
    fz_state_ = vtail_sim::VTailState{};
    cl_state_ = vtail_sim::VTailState{};
    fz_state_.pos_z = 4.5;
    cl_state_.pos_z = 4.5;
    cl_state_.pos_y = get_parameter("classic_offset_y").as_double();

    Pixhawk6C_FuzzyPID_VTail_Embed_initialize();
    Pixhawk6C_FuzzyPID_VTail_Embed_reset_states(0.0, 0.0);
    classic_ctrl_.reset(0.0, 0.0);

    shaped_pitch_rad_ = 0.0;
    path_fuzzy_.poses.clear();
    path_classic_.poses.clear();
    sim_time_ = 0.0;
  }

  void publish_float(const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr &pub, double v) {
    std_msgs::msg::Float64 m;
    m.data = v;
    pub->publish(m);
  }

  void on_timer() {
    poll_udp_rc();

    const std::string scen = get_parameter("scenario").as_string();
    const bool loop_demo = get_parameter("loop_demo").as_bool();
    const bool use_shaper = get_parameter("enable_wrapper_shaper").as_bool();
    const double cl_offset_y = get_parameter("classic_offset_y").as_double();
    bool bench_hold = get_parameter("bench_hold").as_bool() || rc_bench_hold_;

    bool use_auto = (scen == "demo_all") || (scen == "rc_udp" && rc_mode_auto_);
    constexpr double kCycleDur = 24.0;
    if (use_auto && loop_demo && sim_time_ >= kCycleDur) {
      reset_simulation();
    }

    ScenarioInput sc;
    if (use_auto) {
      sc = eval_demo_scenario(std::min(sim_time_, kCycleDur - 0.001));
    } else if (scen == "interactive") {
      sc = {"Interactive ROS2",
            get_parameter("cmd_pitch_deg").as_double(),
            get_parameter("cmd_yaw_deg").as_double(),
            get_parameter("cmd_roll_deg").as_double(),
            get_parameter("airspeed_ms").as_double(),
            get_parameter("wind_gust_norm").as_double(),
            0.0};
    } else {
      sc = {bench_hold ? "RC/Keyboard [WIND TUNNEL BENCH]" : "RC/Keyboard [FREE FLIGHT]",
            rc_pitch_deg_, rc_yaw_deg_, rc_roll_deg_, rc_airspeed_ms_, rc_gust_norm_, 0.25 * rc_gust_norm_};
    }

    // In free flight, smoothly wrap back to runway start if aircraft flies past 2.6 km
    if (!bench_hold && fz_state_.pos_x > 2600.0) {
      fz_state_.pos_x = 0.0;
      cl_state_.pos_x = 0.0;
      fz_state_.pos_y = 0.0;
      cl_state_.pos_y = cl_offset_y;
      path_fuzzy_.poses.clear();
      path_classic_.poses.clear();
    }

    const double raw_ref_p = sc.ref_pitch_deg * vtail_sim::kDeg2Rad;
    const double raw_ref_y = sc.ref_yaw_deg * vtail_sim::kDeg2Rad;
    const double cmd_roll_rad = sc.cmd_roll_deg * vtail_sim::kDeg2Rad;

    double fz_rv_l_norm = 0.0, fz_rv_r_norm = 0.0;
    double cl_rv_l_norm = 0.0, cl_rv_r_norm = 0.0;

    for (int sub = 0; sub < 5; ++sub) {
      if (use_shaper) {
        constexpr double tau_ref = 0.16;
        constexpr double max_slew = 45.0 * vtail_sim::kDeg2Rad;
        const double pdot = std::clamp((raw_ref_p - shaped_pitch_rad_) / tau_ref, -max_slew, max_slew);
        shaped_pitch_rad_ += pdot * vtail_sim::kDt;
      } else {
        shaped_pitch_rad_ = raw_ref_p;
      }

      Pixhawk6C_FuzzyPID_VTail_Embe_U.R_Pitch        = shaped_pitch_rad_;
      Pixhawk6C_FuzzyPID_VTail_Embe_U.R_Yaw          = raw_ref_y;
      Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Pitch_Rad = fz_state_.theta_rad;
      Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Yaw_Rad   = fz_state_.psi_rad;
      Pixhawk6C_FuzzyPID_VTail_Embed_step();

      const double aspd_scale = std::clamp(vtail_sim::kV0Nominal / std::max(sc.airspeed_ms, 5.0), 0.72, 1.45);
      double rv_l_cd = Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_L * aspd_scale;
      double rv_r_cd = Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R * aspd_scale;
      const double max_rv = std::max(std::abs(rv_l_cd), std::abs(rv_r_cd));
      if (max_rv > 4500.0) {
        const double desat = 4500.0 / max_rv;
        rv_l_cd *= desat;
        rv_r_cd *= desat;
      }
      fz_rv_l_norm = std::clamp(rv_l_cd / 4500.0, -1.0, 1.0);
      fz_rv_r_norm = std::clamp(rv_r_cd / 4500.0, -1.0, 1.0);

      vtail_sim::step_plant_rk4_250hz(
          fz_state_, fz_rv_l_norm, fz_rv_r_norm, cmd_roll_rad,
          sc.airspeed_ms, sc.gust_pitch_norm, sc.gust_yaw_norm, bench_hold, 0.0);

      classic_ctrl_.step(raw_ref_p, raw_ref_y, cl_state_.theta_rad, cl_state_.psi_rad, cl_rv_l_norm, cl_rv_r_norm);
      vtail_sim::step_plant_rk4_250hz(
          cl_state_, cl_rv_l_norm, cl_rv_r_norm, cmd_roll_rad,
          sc.airspeed_ms, sc.gust_pitch_norm, sc.gust_yaw_norm, bench_hold, cl_offset_y);

      prop_angle_ += (sc.airspeed_ms / 40.0) * 0.22;
      sim_time_ += vtail_sim::kDt;
    }

    const auto now = get_clock()->now();
    auto q_fz = rpy_aviation_to_ros_quat(fz_state_.phi_rad, fz_state_.theta_rad,
                                         fz_state_.heading_base_rad + fz_state_.psi_rad);
    auto q_cl = rpy_aviation_to_ros_quat(cl_state_.phi_rad, cl_state_.theta_rad,
                                         cl_state_.heading_base_rad + cl_state_.psi_rad);

    geometry_msgs::msg::TransformStamped tf_fz;
    tf_fz.header.stamp = now;
    tf_fz.header.frame_id = "world";
    tf_fz.child_frame_id = "base_link";
    tf_fz.transform.translation.x = fz_state_.pos_x;
    tf_fz.transform.translation.y = fz_state_.pos_y;
    tf_fz.transform.translation.z = fz_state_.pos_z;
    tf_fz.transform.rotation = q_fz;
    tf_broadcaster_->sendTransform(tf_fz);

    geometry_msgs::msg::TransformStamped tf_g;
    tf_g.header.stamp = now;
    tf_g.header.frame_id = "world";
    tf_g.child_frame_id = "vehicle_ground";
    tf_g.transform.translation.x = fz_state_.pos_x;
    tf_g.transform.translation.y = fz_state_.pos_y;
    tf_g.transform.translation.z = 0.0;
    tf_g.transform.rotation = rpy_aviation_to_ros_quat(0.0, 0.0, fz_state_.heading_base_rad + fz_state_.psi_rad);
    tf_broadcaster_->sendTransform(tf_g);

    geometry_msgs::msg::TransformStamped tf_cl;
    tf_cl.header.stamp = now;
    tf_cl.header.frame_id = "world";
    tf_cl.child_frame_id = "classic_base_link";
    tf_cl.transform.translation.x = cl_state_.pos_x;
    tf_cl.transform.translation.y = cl_state_.pos_y;
    tf_cl.transform.translation.z = cl_state_.pos_z;
    tf_cl.transform.rotation = q_cl;
    tf_broadcaster_->sendTransform(tf_cl);

    geometry_msgs::msg::PoseStamped ps_fz;
    ps_fz.header.stamp = now;
    ps_fz.header.frame_id = "world";
    ps_fz.pose.position.x = fz_state_.pos_x;
    ps_fz.pose.position.y = fz_state_.pos_y;
    ps_fz.pose.position.z = fz_state_.pos_z;
    ps_fz.pose.orientation = q_fz;
    pub_pose_fuzzy_->publish(ps_fz);

    geometry_msgs::msg::PoseStamped ps_cl = ps_fz;
    ps_cl.pose.position.x = cl_state_.pos_x;
    ps_cl.pose.position.y = cl_state_.pos_y;
    ps_cl.pose.position.z = cl_state_.pos_z;
    ps_cl.pose.orientation = q_cl;
    pub_pose_classic_->publish(ps_cl);

    if (!bench_hold) {
      path_fuzzy_.header.stamp = now;
      path_fuzzy_.header.frame_id = "world";
      path_fuzzy_.poses.push_back(ps_fz);
      if (path_fuzzy_.poses.size() > 600) path_fuzzy_.poses.erase(path_fuzzy_.poses.begin());
      pub_path_fuzzy_->publish(path_fuzzy_);

      path_classic_.header.stamp = now;
      path_classic_.header.frame_id = "world";
      path_classic_.poses.push_back(ps_cl);
      if (path_classic_.poses.size() > 600) path_classic_.poses.erase(path_classic_.poses.begin());
      pub_path_classic_->publish(path_classic_);
    } else {
      path_fuzzy_.poses.clear();
      path_classic_.poses.clear();
      path_fuzzy_.header.stamp = now;
      path_fuzzy_.header.frame_id = "world";
      pub_path_fuzzy_->publish(path_fuzzy_);
      pub_path_classic_->publish(path_classic_);
    }

    const double max_rad = vtail_sim::kMaxSurfDeg * vtail_sim::kDeg2Rad;
    const double fz_ql = +fz_state_.rv_l_norm * max_rad;
    const double fz_qr = -fz_state_.rv_r_norm * max_rad;
    const double cl_ql = +cl_state_.rv_l_norm * max_rad;
    const double cl_qr = -cl_state_.rv_r_norm * max_rad;

    sensor_msgs::msg::JointState js_fz;
    js_fz.header.stamp = now;
    js_fz.name = {"left_ruddervator_joint", "right_ruddervator_joint", "propeller_joint"};
    js_fz.position = {fz_ql, fz_qr, prop_angle_};
    pub_js_fuzzy_->publish(js_fz);

    sensor_msgs::msg::JointState js_cl;
    js_cl.header.stamp = now;
    js_cl.name = {"classic_left_ruddervator_joint", "classic_right_ruddervator_joint", "classic_propeller_joint"};
    js_cl.position = {cl_ql, cl_qr, prop_angle_};
    pub_js_classic_->publish(js_cl);

    publish_float(pub_gz_fz_l_, fz_ql);
    publish_float(pub_gz_fz_r_, fz_qr);
    publish_float(pub_gz_cl_l_, cl_ql);
    publish_float(pub_gz_cl_r_, cl_qr);

    const double fz_rvl_deg = fz_state_.rv_l_norm * vtail_sim::kMaxSurfDeg;
    const double fz_rvr_deg = fz_state_.rv_r_norm * vtail_sim::kMaxSurfDeg;

    publish_float(pub_ref_p_, sc.ref_pitch_deg);
    publish_float(pub_fz_p_,  fz_state_.theta_rad * vtail_sim::kRad2Deg);
    publish_float(pub_cl_p_,  cl_state_.theta_rad * vtail_sim::kRad2Deg);
    publish_float(pub_ref_y_, sc.ref_yaw_deg);
    publish_float(pub_fz_y_,  fz_state_.psi_rad * vtail_sim::kRad2Deg);
    publish_float(pub_cl_y_,  cl_state_.psi_rad * vtail_sim::kRad2Deg);
    publish_float(pub_fz_rvl_, fz_rvl_deg);
    publish_float(pub_fz_rvr_, fz_rvr_deg);
    publish_float(pub_cl_rvl_, cl_state_.rv_l_norm * vtail_sim::kMaxSurfDeg);
    publish_float(pub_cl_rvr_, cl_state_.rv_r_norm * vtail_sim::kMaxSurfDeg);
    publish_float(pub_kp_p_, Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[0]);
    publish_float(pub_ki_p_, Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[1]);
    publish_float(pub_kd_p_, Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[2]);
    publish_float(pub_va_,   sc.airspeed_ms);
    publish_float(pub_gust_, sc.gust_pitch_norm);
    publish_float(pub_sim_t_, sim_time_);

    std_msgs::msg::String ph_msg;
    ph_msg.data = sc.phase_label;
    pub_phase_->publish(ph_msg);

    send_udp_telem(sc, fz_rvl_deg, fz_rvr_deg, bench_hold);
    publish_markers(now, sc, cl_offset_y);
  }

  void publish_markers(const rclcpp::Time &now, const ScenarioInput &sc, double cl_offset_y) {
    visualization_msgs::msg::MarkerArray ma;

    visualization_msgs::msg::Marker rw;
    rw.header.frame_id = "world";
    rw.header.stamp = now;
    rw.ns = "runway";
    rw.id = 0;
    rw.type = visualization_msgs::msg::Marker::CUBE;
    rw.action = visualization_msgs::msg::Marker::ADD;
    rw.pose.position.x = 1350.0;
    rw.pose.position.y = cl_offset_y * 0.5;
    rw.pose.position.z = -0.05;
    rw.pose.orientation.w = 1.0;
    rw.scale.x = 2900.0;
    rw.scale.y = 18.0;
    rw.scale.z = 0.08;
    rw.color.r = 0.16f; rw.color.g = 0.18f; rw.color.b = 0.22f; rw.color.a = 0.85f;
    ma.markers.push_back(rw);

    visualization_msgs::msg::Marker hud;
    hud.header.frame_id = "base_link";
    hud.header.stamp = now;
    hud.ns = "hud_text";
    hud.id = 1;
    hud.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    hud.action = visualization_msgs::msg::Marker::ADD;
    hud.pose.position.z = 0.48;
    hud.pose.orientation.w = 1.0;
    hud.scale.z = 0.14;
    hud.color.r = 0.95f; hud.color.g = 0.97f; hud.color.b = 1.0f; hud.color.a = 1.0f;
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "%s | Va=%.1f m/s\nPitch=%.2f deg | Yaw=%.2f deg | Kp=%.2f Ki=%.2f",
        sc.phase_label.c_str(), sc.airspeed_ms,
        fz_state_.theta_rad * vtail_sim::kRad2Deg,
        fz_state_.psi_rad * vtail_sim::kRad2Deg,
        Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[0],
        Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[1]);
    hud.text = buf;
    ma.markers.push_back(hud);

    visualization_msgs::msg::Marker wind;
    wind.header.frame_id = "base_link";
    wind.header.stamp = now;
    wind.ns = "wind_gust";
    wind.id = 2;
    wind.type = visualization_msgs::msg::Marker::ARROW;
    if (std::abs(sc.gust_pitch_norm) > 0.01) {
      wind.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point p0, p1;
      p0.x = 0.0; p0.y = 0.95; p0.z = 0.0;
      p1.x = 0.0; p1.y = 0.20; p1.z = sc.gust_pitch_norm * 1.4;
      wind.points = {p0, p1};
      wind.scale.x = 0.04; wind.scale.y = 0.09; wind.scale.z = 0.12;
      wind.color.r = 0.1f; wind.color.g = 0.9f; wind.color.b = 1.0f; wind.color.a = 0.95f;
    } else {
      wind.action = visualization_msgs::msg::Marker::DELETE;
    }
    ma.markers.push_back(wind);

    pub_markers_->publish(ma);
  }

  vtail_sim::VTailState fz_state_, cl_state_;
  vtail_sim::ClassicPidVTailController classic_ctrl_;
  double shaped_pitch_rad_ = 0.0;
  double prop_angle_ = 0.0;
  double sim_time_ = 0.0;

  int udp_fd_ = -1;
  sockaddr_in rc_client_{};
  bool has_rc_client_ = false;
  std::chrono::steady_clock::time_point last_rc_rx_{};
  bool rc_mode_auto_ = false;
  bool rc_bench_hold_ = false;
  double rc_pitch_deg_ = 0.0;
  double rc_yaw_deg_ = 0.0;
  double rc_roll_deg_ = 0.0;
  double rc_airspeed_ms_ = 40.0;
  double rc_gust_norm_ = 0.0;

  nav_msgs::msg::Path path_fuzzy_, path_classic_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_js_fuzzy_, pub_js_classic_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_fuzzy_, pub_pose_classic_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_fuzzy_, pub_path_classic_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_phase_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_gz_fz_l_, pub_gz_fz_r_, pub_gz_cl_l_, pub_gz_cl_r_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr
      pub_ref_p_, pub_fz_p_, pub_cl_p_,
      pub_ref_y_, pub_fz_y_, pub_cl_y_,
      pub_fz_rvl_, pub_fz_rvr_, pub_cl_rvl_, pub_cl_rvr_,
      pub_kp_p_, pub_ki_p_, pub_kd_p_, pub_va_, pub_gust_, pub_sim_t_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VTailClosedLoopNode>());
  rclcpp::shutdown();
  return 0;
}
