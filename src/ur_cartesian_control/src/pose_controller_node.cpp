#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "kdl/frames.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "ur_cartesian_control/ik_solver.hpp"

namespace ur_cartesian_control
{
namespace
{
KDL::Frame toKdl(const geometry_msgs::msg::Pose & pose)
{
  return KDL::Frame(
    KDL::Rotation::Quaternion(
      pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
    KDL::Vector(pose.position.x, pose.position.y, pose.position.z));
}

geometry_msgs::msg::Pose fromKdl(const KDL::Frame & frame)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = frame.p.x();
  pose.position.y = frame.p.y();
  pose.position.z = frame.p.z();
  frame.M.GetQuaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
  return pose;
}

bool finitePose(const geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    return false;
  }
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  return std::isfinite(norm) && norm > 1e-8;
}
}  // namespace

class PoseController : public rclcpp::Node
{
public:
  PoseController()
  : Node("pose_controller"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    tf_prefix_ = declare_parameter<std::string>("tf_prefix", "");
    base_link_ = tf_prefix_ + declare_parameter<std::string>("base_link", "base_link");
    command_frame_ = tf_prefix_ + declare_parameter<std::string>("command_frame", "base");
    tool_frame_ = tf_prefix_ + declare_parameter<std::string>("tool_frame", "tool0");
    action_name_ = declare_parameter<std::string>(
      "joint_trajectory_action", "/joint_trajectory_controller/follow_joint_trajectory");
    control_rate_ = declare_parameter<double>("control_rate", 20.0);
    max_linear_speed_ = declare_parameter<double>("max_linear_speed", 0.08);
    max_angular_speed_ = declare_parameter<double>("max_angular_speed", 0.4);
    max_joint_velocity_ = declare_parameter<double>("max_joint_velocity", 1.0);

    param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "robot_state_publisher");
    action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(this, action_name_);

    const auto description_qos = rclcpp::QoS(1).transient_local();
    description_sub_ = create_subscription<std_msgs::msg::String>(
      "robot_description", description_qos,
      [this](const std_msgs::msg::String & msg) {loadDescription(msg.data);});
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {joints_ = msg;});
    target_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/target_frame", 10,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {target_ = msg;});
    current_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/current_pose", 10);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() {onTimer();});

    RCLCPP_INFO(
      get_logger(),
      "Cartesian pose controller ready. Publish a PoseStamped to %s. Current tool pose is on %s.",
      target_sub_->get_topic_name(), current_pub_->get_topic_name());
  }

private:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

  void loadDescription(const std::string & urdf_xml)
  {
    if (solver_.ready() || urdf_xml.empty()) {
      return;
    }
    std::string error;
    if (!solver_.load(urdf_xml, base_link_, tool_frame_, error)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.c_str());
      return;
    }
    RCLCPP_INFO(
      get_logger(), "Loaded inverse kinematics for %zu joints from %s to %s",
      solver_.jointNames().size(), base_link_.c_str(), tool_frame_.c_str());
  }

  void requestDescription()
  {
    if (solver_.ready() || !param_client_->service_is_ready()) {
      return;
    }
    if (!description_future_.valid()) {
      description_future_ = param_client_->get_parameters({"robot_description"});
      return;
    }
    if (description_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }
    const auto parameters = description_future_.get();
    if (!parameters.empty() && parameters.front().get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      loadDescription(parameters.front().as_string());
    }
  }

  bool currentJoints(std::vector<double> & joints) const
  {
    if (!joints_ || !solver_.ready()) {
      return false;
    }
    joints.assign(solver_.jointNames().size(), 0.0);
    for (std::size_t index = 0; index < solver_.jointNames().size(); ++index) {
      const auto & name = solver_.jointNames()[index];
      const auto found = std::find(joints_->name.begin(), joints_->name.end(), name);
      if (found == joints_->name.end()) {
        return false;
      }
      const auto position_index = static_cast<std::size_t>(std::distance(joints_->name.begin(), found));
      if (position_index >= joints_->position.size()) {
        return false;
      }
      joints[index] = joints_->position[position_index];
    }
    return true;
  }

  bool toBaseLink(const geometry_msgs::msg::PoseStamped & in, KDL::Frame & frame) const
  {
    geometry_msgs::msg::PoseStamped source = in;
    if (source.header.frame_id.empty()) {
      source.header.frame_id = command_frame_;
    }
    source.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    geometry_msgs::msg::PoseStamped transformed;
    try {
      transformed = tf_buffer_.transform(source, base_link_, tf2::durationFromSec(0.05));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Could not transform the target into %s: %s",
        base_link_.c_str(), ex.what());
      return false;
    }
    if (!finitePose(transformed.pose)) {
      return false;
    }
    frame = toKdl(transformed.pose);
    return true;
  }

  KDL::Frame stepToward(const KDL::Frame & current, const KDL::Frame & target) const
  {
    KDL::Frame stepped = target;
    const double linear_step = std::max(0.0, max_linear_speed_) / std::max(1.0, control_rate_);
    const KDL::Vector delta = target.p - current.p;
    const double distance = delta.Norm();
    if (distance > linear_step && distance > 1e-9) {
      stepped.p = current.p + delta * (linear_step / distance);
    }

    const double angular_step = std::max(0.0, max_angular_speed_) / std::max(1.0, control_rate_);
    KDL::Vector axis;
    const double angle = (current.M.Inverse() * target.M).GetRotAngle(axis);
    if (std::abs(angle) > angular_step && std::abs(angle) > 1e-6) {
      stepped.M = current.M * KDL::Rotation::Rot(axis, std::copysign(angular_step, angle));
    }
    return stepped;
  }

  void publishCurrent(const KDL::Frame & tool_in_base_link)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = base_link_;
    pose.pose = fromKdl(tool_in_base_link);
    try {
      pose = tf_buffer_.transform(pose, command_frame_, tf2::durationFromSec(0.01));
    } catch (const tf2::TransformException &) {
      pose.header.frame_id = base_link_;
    }
    current_pub_->publish(pose);
  }

  void sendJoints(const std::vector<double> & current, const std::vector<double> & goal)
  {
    if (!action_client_->action_server_is_ready()) {
      return;
    }
    if (waiting_for_accept_ && std::chrono::steady_clock::now() < accept_deadline_) {
      return;
    }
    waiting_for_accept_ = false;
    double max_delta = 0.0;
    for (std::size_t i = 0; i < goal.size(); ++i) {
      max_delta = std::max(max_delta, std::abs(goal[i] - current[i]));
    }
    if (max_delta < 1e-3) {
      return;
    }

    FollowJointTrajectory::Goal trajectory;
    trajectory.trajectory.joint_names = solver_.jointNames();
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = goal;
    const double duration = std::max(1.5 / control_rate_, max_delta / std::max(0.05, max_joint_velocity_));
    point.time_from_start = rclcpp::Duration::from_seconds(duration);
    trajectory.trajectory.points.push_back(point);

    auto options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    options.goal_response_callback = [this](const auto & handle) {
      waiting_for_accept_ = false;
      if (!handle) {
        RCLCPP_WARN(get_logger(), "Joint trajectory controller rejected the Cartesian goal");
      }
    };
    waiting_for_accept_ = true;
    accept_deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    action_client_->async_send_goal(trajectory, options);
  }

  void onTimer()
  {
    requestDescription();
    if (!solver_.ready()) {
      return;
    }
    std::vector<double> joints;
    if (!currentJoints(joints)) {
      return;
    }
    std::string error;
    KDL::Frame current;
    if (!solver_.forward(joints, current, error)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.c_str());
      return;
    }
    publishCurrent(current);
    if (!target_) {
      return;
    }
    KDL::Frame target;
    if (!toBaseLink(*target_, target)) {
      return;
    }
    const auto stepped = stepToward(current, target);
    std::vector<double> solution;
    if (!solver_.solve(joints, stepped, solution, error)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.c_str());
      return;
    }
    sendJoints(joints, solution);
  }

  std::string tf_prefix_;
  std::string base_link_;
  std::string command_frame_;
  std::string tool_frame_;
  std::string action_name_;
  double control_rate_{20.0};
  double max_linear_speed_{0.08};
  double max_angular_speed_{0.4};
  double max_joint_velocity_{1.0};
  bool waiting_for_accept_{false};
  std::chrono::steady_clock::time_point accept_deadline_{};

  IkSolver solver_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::AsyncParametersClient::SharedPtr param_client_;
  std::shared_future<std::vector<rclcpp::Parameter>> description_future_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr action_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  sensor_msgs::msg::JointState::SharedPtr joints_;
  geometry_msgs::msg::PoseStamped::SharedPtr target_;
};

}  // namespace ur_cartesian_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ur_cartesian_control::PoseController>());
  rclcpp::shutdown();
  return 0;
}
