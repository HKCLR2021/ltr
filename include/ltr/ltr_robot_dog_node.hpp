#ifndef LTR__LTR_ROBOT_DOG_HPP_
#define LTR__LTR_ROBOT_DOG_HPP_

#include <array>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include <deque>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/int8.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <ltr/msg/hardware_state.hpp>
#include <ltr/msg/joint_feedback.hpp>
#include <ltr/msg/motor_feedback.hpp>
#include <ltr/msg/orientation.hpp>
#include <ltr/msg/power_board.hpp>
#include <ltr/msg/raw_imu.hpp>
#include <ltr/msg/sport_mode_cmd.hpp>
#include <ltr/msg/vel_cmd.hpp>

namespace ltr
{

struct FsmQueue
{
  mutable std::mutex mtx;
  std::deque<std::pair<uint8_t, uint8_t>> msgs;

  void push(uint8_t device_id, uint8_t mode)
  {
    std::lock_guard<std::mutex> lk(mtx);
    msgs.emplace_back(device_id, mode);
    if (msgs.size() > 32) 
      msgs.pop_front();
  }

  std::optional<std::pair<uint8_t, uint8_t>> pop()
  {
    std::lock_guard<std::mutex> lk(mtx);
    if (msgs.empty()) 
      return std::nullopt;
    auto out = msgs.front();
    msgs.pop_front();
    return out;
  }
};

class LtrRobotDog : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using State = rclcpp_lifecycle::State;

  explicit LtrRobotDog(const rclcpp::NodeOptions & options);
  ~LtrRobotDog() override = default;

  // ---- old command interface ----
  void vel_cmd(double vx, double vy, double vz,
               double wx, double wy, double wz);
  void sport_mode_cmd(uint8_t device_id, uint8_t mode);
  bool vel_cmd_with_ack(double vx, double vy, double vz,
                        double wx, double wy, double wz);
  bool sport_mode_cmd_with_ack(uint8_t device_id, uint8_t mode);

private:
  // ---- lifecycle overrides ----
  CallbackReturn on_configure(const State & state) override;
  CallbackReturn on_activate(const State & state) override;
  CallbackReturn on_deactivate(const State & state) override;
  CallbackReturn on_cleanup(const State & state) override;
  CallbackReturn on_shutdown(const State & state) override;
  CallbackReturn on_error(const State & state) override;

  bool is_active();

  // ---- QoS helpers ----
  static rclcpp::QoS cmd_qos();
  static rclcpp::QoS ack_qos();

  // ---- old callbacks ----
  void vel_ack_cb(const ltr::msg::VelCmd::SharedPtr msg);
  void sport_mode_ack_cb(const ltr::msg::SportModeCmd::SharedPtr msg);
  void sport_completion_cb(const ltr::msg::SportModeCmd::SharedPtr msg);
  void sport_mode_cb(const std_msgs::msg::UInt8::SharedPtr msg);
  void cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg);
  void cmd_vel_stamped_cb(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  
  void lazy_sub_timer_cb();
  void lazy_pub_timer_cb();
  void pull_fsm_completion_cb();
  void schedule_delayed_sport_mode(int8_t mode, std::chrono::milliseconds delay);
  void apply_pending_sport_mode_cb();
  void cancel_pending_sport_mode_update();
  
  void hardware_state_cb(const ltr::msg::HardwareState::SharedPtr msg);
  void publish_imu(const ltr::msg::RawImu & imu);
  void publish_imu_estimate(const ltr::msg::Orientation & est);
  void update_joint_state_msg(const ltr::msg::HardwareState & state);
  void publish_joint_state();
  void publish_battery(const ltr::msg::PowerBoard & power);
  void publish_static_imu_tf();
  void publish_sport_mode_cb();

  // ---- parameters (declared in ctor, read in on_configure) ----
  std::string vel_topic_;
  std::string sport_topic_;
  std::string vel_ack_topic_;
  std::string sport_ack_topic_;
  int vel_ack_timeout_ms_ = 25;
  int sport_ack_timeout_ms_ = 25;

  std::string hardware_state_topic_;
  std::string imu_topic_;
  std::string imu_estimate_topic_;
  std::string joint_states_topic_;
  std::string battery_state_topic_;
  std::string sport_mode_state_topic_;

  std::string imu_frame_id_;
  std::string base_frame_id_;
  std::string imu_tf_parent_;
  std::string imu_tf_child_;
  std::array<double, 3> imu_tf_xyz_{};
  std::array<double, 3> imu_tf_rpy_{};
  int decimation_ = 10;

  // ---- old members ----
  rclcpp::CallbackGroup::SharedPtr ack_cbg_;

  rclcpp_lifecycle::LifecyclePublisher<ltr::msg::VelCmd>::SharedPtr vel_pub_;
  rclcpp_lifecycle::LifecyclePublisher<ltr::msg::SportModeCmd>::SharedPtr sport_pub_;

  rclcpp::Subscription<ltr::msg::VelCmd>::SharedPtr vel_ack_sub_;
  rclcpp::Subscription<ltr::msg::SportModeCmd>::SharedPtr sport_ack_sub_;
  rclcpp::Subscription<ltr::msg::SportModeCmd>::SharedPtr sport_completion_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sport_mode_sub_;
  
  rclcpp::TimerBase::SharedPtr lazy_sub_timer_;
  rclcpp::TimerBase::SharedPtr lazy_pub_timer_;
  rclcpp::TimerBase::SharedPtr pull_fsm_completion_timer_;
  rclcpp::TimerBase::SharedPtr sport_mode_pub_timer_;
  rclcpp::TimerBase::SharedPtr sport_mode_delay_timer_;

  std::mutex ack_mutex_;
  std::mutex vel_call_mutex_;
  std::mutex sport_call_mutex_;
  std::mutex sport_mode_delay_mutex_;
  std::condition_variable ack_cv_;
  std::optional<ltr::msg::VelCmd> pending_vel_cmd_;
  std::optional<ltr::msg::SportModeCmd> pending_sport_cmd_;
  bool vel_ack_received_ = false;
  bool sport_ack_received_ = false;

  bool pub_imu = false;
  bool pub_imu_estimate = false;
  bool pub_joint_state = false;
  bool pub_battery = false;

  bool joint_state_msg_has_valid_ = false;

  int sport_mode_publish_hz_ = 5;

  FsmQueue fsm_;
  std::atomic<int8_t> current_sport_mode_{-1};
  std::atomic<int8_t> pending_sport_mode_{-1};

  sensor_msgs::msg::JointState joint_state_msg_; 

  // ---- new members ----
  rclcpp::Subscription<ltr::msg::HardwareState>::SharedPtr hardware_state_sub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr imu_estimate_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Int8>::SharedPtr sport_mode_state_pub_;
  tf2_ros::StaticTransformBroadcaster static_tf_broadcaster_;

  uint64_t msg_count_ = 0;
  std::array<std::string, 16> joint_names_;

};

}  // namespace ltr

#endif  // LTR__LTR_ROBOT_DOG_HPP_