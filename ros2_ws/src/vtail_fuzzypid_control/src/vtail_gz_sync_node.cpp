#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/cameratrack.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace {
void on_pose_reply(const gz::msgs::Boolean &, const bool) {}

void fill_gz_pose(gz::msgs::Pose *dst, const std::string &name, const geometry_msgs::msg::Pose &src) {
  dst->set_name(name);
  dst->mutable_position()->set_x(src.position.x);
  dst->mutable_position()->set_y(src.position.y);
  dst->mutable_position()->set_z(src.position.z);
  dst->mutable_orientation()->set_x(src.orientation.x);
  dst->mutable_orientation()->set_y(src.orientation.y);
  dst->mutable_orientation()->set_z(src.orientation.z);
  dst->mutable_orientation()->set_w(src.orientation.w);
}
}  // namespace

class VTailGzSyncNode : public rclcpp::Node {
 public:
  VTailGzSyncNode() : Node("vtail_gz_sync_node") {
    declare_parameter<std::string>("world_name", "vtail_world");
    declare_parameter<bool>("hide_classic", false);
    hide_classic_ = get_parameter("hide_classic").as_bool();
    service_name_ = "/world/" + get_parameter("world_name").as_string() + "/set_pose_vector";

    sub_fz_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/vtail/pose", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          if (has_fz_ && std::abs(msg->pose.position.x - pose_fz_.pose.position.x) > 40.0) {
            retrack_ticks_ = 2;
          }
          pose_fz_ = *msg;
          has_fz_ = true;
        });

    sub_cl_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/classic/pose", 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          pose_cl_ = *msg;
          has_cl_ = true;
        });

    track_pub_ = gz_node_.Advertise<gz::msgs::CameraTrack>("/gui/track");
    timer_ = create_wall_timer(25ms, std::bind(&VTailGzSyncNode::on_timer, this));
    RCLCPP_INFO(get_logger(), "Gazebo Harmonic pose + CameraTrack sync node active on [%s].", service_name_.c_str());
  }

 private:
  void send_track() {
    gz::msgs::CameraTrack tr;
    tr.set_track_mode(gz::msgs::CameraTrack_TrackMode_FOLLOW);
    tr.mutable_follow_target()->set_name("vtail_uav");
    tr.mutable_track_target()->set_name("vtail_uav");
    tr.mutable_follow_offset()->set_x(-2.15);
    tr.mutable_follow_offset()->set_y(0.75);
    tr.mutable_follow_offset()->set_z(0.58);
    tr.mutable_track_offset()->set_x(0.15);
    tr.mutable_track_offset()->set_y(-0.35);
    tr.mutable_track_offset()->set_z(0.0);
    tr.set_follow_pgain(1.0);
    tr.set_track_pgain(1.0);
    track_pub_.Publish(tr);
  }

  void on_timer() {
    if (!has_fz_ && !has_cl_) return;
    gz::msgs::Pose_V req;
    if (has_fz_) fill_gz_pose(req.add_pose(), "vtail_uav", pose_fz_.pose);
    if (has_cl_) {
      fill_gz_pose(req.add_pose(), "vtail_classic", pose_cl_.pose);
    } else if (hide_classic_) {
      geometry_msgs::msg::Pose hidden_p;
      hidden_p.position.y = -50000.0;
      hidden_p.position.z = -5000.0;
      hidden_p.orientation.w = 1.0;
      fill_gz_pose(req.add_pose(), "vtail_classic", hidden_p);
    }
    gz_node_.Request(service_name_, req, &on_pose_reply);

    ++ticks_;
    if (ticks_ == 120 || ticks_ == 200 || ticks_ == 280 || ticks_ == 360 || ticks_ % 400 == 0 || retrack_ticks_ > 0) {
      if (retrack_ticks_ > 0) --retrack_ticks_;
      send_track();
    }
  }

  std::string service_name_;
  gz::transport::Node gz_node_;
  gz::transport::Node::Publisher track_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_fz_, sub_cl_;
  rclcpp::TimerBase::SharedPtr timer_;
  geometry_msgs::msg::PoseStamped pose_fz_, pose_cl_;
  bool has_fz_ = false, has_cl_ = false;
  bool hide_classic_ = false;
  int ticks_ = 0;
  int retrack_ticks_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VTailGzSyncNode>());
  rclcpp::shutdown();
  return 0;
}
