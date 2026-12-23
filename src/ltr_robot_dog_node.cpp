#include "ltr/ltr_robot_dog_node.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <limits>

#include <lifecycle_msgs/msg/state.hpp>

using namespace std::chrono_literals;

namespace ltr
{

namespace
{
constexpr double kCmdEps = 1e-4;
constexpr double kPi = 3.14159265358979323846;

constexpr uint8_t kCompletionFlag        = 1;
constexpr uint8_t kFbDeviceStandupDone   = 1;
constexpr uint8_t kFbDeviceSitdownDone   = 2;

constexpr uint8_t kModePassive    = 0;
constexpr uint8_t kModeDumping    = 1;
constexpr uint8_t kModeSitdown    = 2;
constexpr uint8_t kModeStandup    = 3;
constexpr uint8_t kModeNormalWork = 4;
constexpr uint8_t kModeStairWalk  = 5;
constexpr uint8_t kModeCount      = 6;

constexpr std::chrono::milliseconds kSitdownToDumpingDelay{3000};

constexpr std::array<bool, kModeCount> kModeHasCompletionFeedback = {
  /* PASSIVE     */ false,
  /* DUMPING     */ false,
  /* SITDOWN     */ true,
  /* STANDUP     */ true,
  /* NORMAL_WORK */ false,
  /* STAIR_WALK  */ false,
};

inline std::optional<uint8_t> fb_device_to_mode(uint8_t device_id) noexcept
{
  switch (device_id) 
  {
    case kFbDeviceStandupDone: return kModeStandup;
    case kFbDeviceSitdownDone: return kModeSitdown;
    default:                   return std::nullopt;
  }
}

const std::array<std::string, 16> kJointNames = {
  "RF_HAA", "RF_HFE", "RF_KNEE", "RF_WHEEL",
  "LF_HAA", "LF_HFE", "LF_KNEE", "LF_WHEEL",
  "RH_HAA", "RH_HFE", "RH_KNEE", "RH_WHEEL",
  "LH_HAA", "LH_HFE", "LH_KNEE", "LH_WHEEL",
};

constexpr uint8_t kDeviceType = 1;
constexpr double kUnknownCovariance = -1.0;

ltr::msg::VelCmd make_vel_msg(double vx, double vy, double vz,
                              double wx, double wy, double wz)
{
  ltr::msg::VelCmd m;
  m.lin_vx = static_cast<float>(vx);
  m.lin_vy = static_cast<float>(vy);
  m.lin_vz = static_cast<float>(vz);
  m.ang_wx = static_cast<float>(wx);
  m.ang_wy = static_cast<float>(wy);
  m.ang_wz = static_cast<float>(wz);
  return m;
}

bool vel_cmd_equal(const ltr::msg::VelCmd& a, const ltr::msg::VelCmd& b) noexcept
{
  return std::fabs(a.lin_vx - b.lin_vx) < kCmdEps &&
         std::fabs(a.lin_vy - b.lin_vy) < kCmdEps &&
         std::fabs(a.lin_vz - b.lin_vz) < kCmdEps &&
         std::fabs(a.ang_wx - b.ang_wx) < kCmdEps &&
         std::fabs(a.ang_wy - b.ang_wy) < kCmdEps &&
         std::fabs(a.ang_wz - b.ang_wz) < kCmdEps;
}

bool sport_cmd_equal(const ltr::msg::SportModeCmd& a,
                     const ltr::msg::SportModeCmd& b) noexcept
{
  return a.device_id == b.device_id && a.mode == b.mode;
}

std::string format_joint_positions(
  const std::array<ltr::msg::JointFeedback, 16> & joints)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "[";
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (i > 0) oss << ", ";
    oss << joints[i].position_rad;
  }
  oss << "]";
  return oss.str();
}
}  // namespace

// ---------- QoS ----------
rclcpp::QoS LtrRobotDog::cmd_qos()
{
  return rclcpp::QoS(rclcpp::KeepLast(1))
    .reliable()
    .durability_volatile()
    .lifespan(rclcpp::Duration(100ms));
}

rclcpp::QoS LtrRobotDog::ack_qos()
{
  return rclcpp::QoS(rclcpp::KeepLast(1))
    .reliable()
    .durability_volatile();
}

// ---------- ctor ----------
LtrRobotDog::LtrRobotDog(const rclcpp::NodeOptions& opts)
: rclcpp_lifecycle::LifecycleNode("ltr_robot_dog", opts),
  static_tf_broadcaster_(this)
{
  // Declare all parameters once in the constructor; they persist across
  // lifecycle state transitions. Values are read in on_configure().
  vel_topic_            = declare_parameter<std::string>("vel_cmd_topic",    "/ltr/vel_cmd");
  sport_topic_          = declare_parameter<std::string>("sport_mode_topic", "/ltr/sportmode_cmd");
  vel_ack_topic_        = declare_parameter<std::string>("vel_ack_topic",    "/ltr/vel_cmd_received");
  sport_ack_topic_      = declare_parameter<std::string>("sport_ack_topic",  "/ltr/sportmode_cmd_received");
  hardware_state_topic_ = declare_parameter<std::string>("hardware_state_topic", "/ltr/hardware_state");
  
  imu_topic_              = declare_parameter<std::string>("imu_topic", "/robot_dog/imu");
  imu_estimate_topic_     = declare_parameter<std::string>("imu_estimate_topic", "/robot_dog/imu_estimate");
  joint_states_topic_     = declare_parameter<std::string>("joint_states_topic", "/robot_dog/joint_states");
  battery_state_topic_    = declare_parameter<std::string>("battery_state_topic", "/robot_dog/battery_state");
  sport_mode_state_topic_ = declare_parameter<std::string>("sport_mode_state_topic", "/robot_dog/sport_mode");

  vel_ack_timeout_ms_   = declare_parameter<int>("vel_ack_timeout_ms",   25);
  sport_ack_timeout_ms_ = declare_parameter<int>("sport_ack_timeout_ms", 25);

  sport_mode_publish_hz_ = declare_parameter<int>("sport_mode_publish_hz", 5);

  imu_frame_id_  = declare_parameter<std::string>("imu_frame_id", "robot_dog_imu_link");
  base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_link");

  imu_tf_parent_ = declare_parameter<std::string>("imu_tf_parent", "base_link");
  imu_tf_child_  = declare_parameter<std::string>("imu_tf_child", "robot_dog_imu_link");

  // TODO: fill in the real IMU mount geometry on the robot.
  const auto xyz = declare_parameter<std::vector<double>>("imu_tf_xyz", std::vector<double>{0.0, 0.0, 0.0});
  const auto rpy = declare_parameter<std::vector<double>>("imu_tf_rpy", std::vector<double>{0.0, 0.0, 0.0});

  if (sport_mode_publish_hz_ <= 0) 
  {
    RCLCPP_WARN(get_logger(), "sport_mode_publish_hz <= 0; forcing to 5");
    sport_mode_publish_hz_ = 5;
  }

  if (xyz.size() != 3 || rpy.size() != 3) 
  {
    throw std::runtime_error("imu_tf_xyz and imu_tf_rpy must each have 3 elements");
  }
  imu_tf_xyz_ = {xyz[0], xyz[1], xyz[2]};
  imu_tf_rpy_ = {rpy[0], rpy[1], rpy[2]};

  decimation_ = declare_parameter<int>("decimation", 10);
  if (decimation_ < 1) 
  {
    RCLCPP_WARN(get_logger(), "decimation < 1; forcing to 1");
    decimation_ = 1;
  }

  joint_names_ = kJointNames;

  joint_state_msg_.name = std::vector<std::string>(joint_names_.begin(), joint_names_.end());
  joint_state_msg_.position.assign(joint_names_.size(), 0.0);
  joint_state_msg_.velocity.assign(joint_names_.size(), 0.0);
  joint_state_msg_.effort.assign(joint_names_.size(), 0.0);
  joint_state_msg_.header.frame_id = base_frame_id_;
  
  pending_sport_mode_.store(-1);
  sport_mode_delay_timer_.reset();
  
  RCLCPP_INFO(get_logger(), "LtrRobotDog created (unconfigured)");
}

// ---------- lifecycle state helpers ----------
bool LtrRobotDog::is_active()
{
  return get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

// ---------- lifecycle transitions ----------
LtrRobotDog::CallbackReturn LtrRobotDog::on_configure(const State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "on_configure");

  // --- old command interface ---
  ack_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  const auto cmdq = cmd_qos();
  const auto ackq = ack_qos();

  vel_pub_   = create_publisher<ltr::msg::VelCmd>       (vel_topic_,   cmdq);
  sport_pub_ = create_publisher<ltr::msg::SportModeCmd> (sport_topic_, cmdq);

  imu_pub_              = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, rclcpp::SensorDataQoS());
  imu_estimate_pub_     = create_publisher<sensor_msgs::msg::Imu>(imu_estimate_topic_, rclcpp::SensorDataQoS());
  joint_state_pub_      = create_publisher<sensor_msgs::msg::JointState>(joint_states_topic_, rclcpp::QoS(50));
  battery_pub_          = create_publisher<sensor_msgs::msg::BatteryState>(battery_state_topic_, 1);
  sport_mode_state_pub_ = create_publisher<std_msgs::msg::Int8>(sport_mode_state_topic_, 1);
  
  rclcpp::SubscriptionOptions ack_sub_options;
  ack_sub_options.callback_group = ack_cbg_;

  vel_ack_sub_ = create_subscription<ltr::msg::VelCmd>(
    vel_ack_topic_, ackq,
    std::bind(&LtrRobotDog::vel_ack_cb, this, std::placeholders::_1),
    ack_sub_options);

  sport_ack_sub_ = create_subscription<ltr::msg::SportModeCmd>(
    sport_ack_topic_, ackq,
    std::bind(&LtrRobotDog::sport_mode_ack_cb, this, std::placeholders::_1),
    ack_sub_options);

  sport_completion_sub_ = create_subscription<ltr::msg::SportModeCmd>(
    "/fsm_action_completion",
    1,
    std::bind(&LtrRobotDog::sport_completion_cb, this, std::placeholders::_1));

  hardware_state_sub_ = create_subscription<ltr::msg::HardwareState>(
    hardware_state_topic_, rclcpp::SensorDataQoS(),
    std::bind(&LtrRobotDog::hardware_state_cb, this, std::placeholders::_1));

  lazy_sub_timer_ = create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&LtrRobotDog::lazy_sub_timer_cb, this));

  lazy_pub_timer_ = create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&LtrRobotDog::lazy_pub_timer_cb, this));

  pull_fsm_completion_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&LtrRobotDog::pull_fsm_completion_cb, this));
    
  sport_mode_pub_timer_ = create_wall_timer(
    std::chrono::milliseconds(1000 / sport_mode_publish_hz_),
    std::bind(&LtrRobotDog::publish_sport_mode_cb, this));

  if (lazy_sub_timer_)
    lazy_sub_timer_->cancel();
  if (lazy_pub_timer_)
    lazy_pub_timer_->cancel();
  if (pull_fsm_completion_timer_)
    pull_fsm_completion_timer_->cancel();
  if (sport_mode_pub_timer_)
    sport_mode_pub_timer_->cancel();

  msg_count_ = 0;
  current_sport_mode_ = static_cast<int8_t>(kModePassive);

  return CallbackReturn::SUCCESS;
}

LtrRobotDog::CallbackReturn LtrRobotDog::on_activate(const State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "on_activate");

  vel_pub_->on_activate();
  sport_pub_->on_activate();
  imu_pub_->on_activate();
  imu_estimate_pub_->on_activate();
  joint_state_pub_->on_activate();
  battery_pub_->on_activate();
  sport_mode_state_pub_->on_activate();

  if (lazy_sub_timer_) 
    lazy_sub_timer_->reset();
  
  if (lazy_pub_timer_) 
    lazy_pub_timer_->reset();
  
  if (pull_fsm_completion_timer_) 
    pull_fsm_completion_timer_->reset();
  
  if (sport_mode_pub_timer_) 
    sport_mode_pub_timer_->reset();

  publish_static_imu_tf();

  return CallbackReturn::SUCCESS;
}

LtrRobotDog::CallbackReturn LtrRobotDog::on_deactivate(const State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "on_deactivate");

  vel_pub_->on_deactivate();
  sport_pub_->on_deactivate();
  imu_pub_->on_deactivate();
  imu_estimate_pub_->on_deactivate();
  joint_state_pub_->on_deactivate();
  battery_pub_->on_deactivate();
  sport_mode_state_pub_->on_deactivate();

  if (lazy_sub_timer_) 
    lazy_sub_timer_->cancel();
  
  if (lazy_pub_timer_) 
    lazy_pub_timer_->cancel();
  
  if (pull_fsm_completion_timer_) 
    pull_fsm_completion_timer_->cancel();

  if (sport_mode_pub_timer_)
    sport_mode_pub_timer_->cancel();

  cancel_pending_sport_mode_update(); 

  // Destroy command-side subscriptions created by the lazy timer so that
  // an inactive node does not accept external cmd_vel / sport_mode input.
  cmd_vel_sub_.reset();
  cmd_vel_stamped_sub_.reset();
  sport_mode_sub_.reset();

  return CallbackReturn::SUCCESS;
}

LtrRobotDog::CallbackReturn LtrRobotDog::on_cleanup(const State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "on_cleanup");

  vel_pub_.reset();
  sport_pub_.reset();
  imu_pub_.reset();
  imu_estimate_pub_.reset();
  joint_state_pub_.reset();
  battery_pub_.reset();
  sport_mode_state_pub_.reset();

  vel_ack_sub_.reset();
  sport_ack_sub_.reset();
  hardware_state_sub_.reset();
  cmd_vel_sub_.reset();
  cmd_vel_stamped_sub_.reset();
  sport_mode_sub_.reset();

  lazy_sub_timer_.reset();
  lazy_pub_timer_.reset();
  pull_fsm_completion_timer_.reset();
  sport_mode_pub_timer_.reset();
  cancel_pending_sport_mode_update();

  return CallbackReturn::SUCCESS;
}

LtrRobotDog::CallbackReturn LtrRobotDog::on_shutdown(const State & state)
{
  RCLCPP_INFO(get_logger(), "on_shutdown (from %s)", state.label().c_str());
  return on_cleanup(state);
}

LtrRobotDog::CallbackReturn LtrRobotDog::on_error(const State & state)
{
  RCLCPP_ERROR(get_logger(), "on_error (in %s)", state.label().c_str());
  return CallbackReturn::SUCCESS;
}

// ---------- old command interface ----------
void LtrRobotDog::vel_cmd(double vx, double vy, double vz,
                          double wx, double wy, double wz)
{
  if (!is_active()) 
  {
    RCLCPP_WARN_ONCE(get_logger(), "vel_cmd called while inactive; ignoring");
    return;
  }
  vel_pub_->publish(make_vel_msg(vx, vy, vz, wx, wy, wz));
}

void LtrRobotDog::sport_mode_cmd(uint8_t device_id, uint8_t mode)
{
  if (!is_active()) 
  {
    RCLCPP_WARN_ONCE(get_logger(), "sport_mode_cmd called while inactive; ignoring");
    return;
  }

  if (mode >= kModeCount) 
  {
    RCLCPP_WARN(get_logger(),
      "sport_mode_cmd: mode=%u out of range (0..%u); rejecting",
      static_cast<unsigned>(mode),
      static_cast<unsigned>(kModeCount - 1));
    return;
  }

  ltr::msg::SportModeCmd msg;
  msg.device_id = device_id;
  msg.mode      = mode;
  sport_pub_->publish(msg);

  if (!kModeHasCompletionFeedback[mode]) 
  {
    const int8_t new_mode = static_cast<int8_t>(mode);
    const int8_t old_mode = current_sport_mode_.load();

    if (old_mode == static_cast<int8_t>(kModeSitdown) && mode == kModeDumping) 
    {
      RCLCPP_INFO(get_logger(),
        "sport_mode (no-ack): SITDOWN -> DUMPING; scheduling %ld ms delay",
        static_cast<long>(kSitdownToDumpingDelay.count()));
      schedule_delayed_sport_mode(new_mode, kSitdownToDumpingDelay);
    } 
    else 
    {
      cancel_pending_sport_mode_update();
      const int8_t old = current_sport_mode_.exchange(new_mode);
      if (old != new_mode) 
      {
        RCLCPP_INFO(get_logger(),
          "sport_mode (no-ack): mode=%u has no completion feedback; "
          "optimistically set sport_mode %d -> %d",
          static_cast<unsigned>(mode),
          static_cast<int>(old),
          static_cast<int>(new_mode));
      }
    }
  } else {
    // completion 模式:新命令取代任何待处理的延迟更新
    cancel_pending_sport_mode_update();
  }
}

bool LtrRobotDog::vel_cmd_with_ack(double vx, double vy, double vz,
                                   double wx, double wy, double wz)
{
  if (!is_active()) {
    RCLCPP_WARN(get_logger(), "vel_cmd_with_ack called while inactive; returning false");
    return false;
  }

  std::lock_guard<std::mutex> call_lock(vel_call_mutex_);
  const auto msg = make_vel_msg(vx, vy, vz, wx, wy, wz);

  {
    std::lock_guard<std::mutex> lk(ack_mutex_);
    pending_vel_cmd_  = msg;
    vel_ack_received_ = false;
  }

  const auto t_start = std::chrono::steady_clock::now();
  vel_pub_->publish(msg);

  bool ok = false;
  {
    std::unique_lock<std::mutex> lk(ack_mutex_);
    ok = ack_cv_.wait_for(
      lk, std::chrono::milliseconds(vel_ack_timeout_ms_),
      [this] { return vel_ack_received_; });
    pending_vel_cmd_.reset();
  }

  const auto ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t_start).count();

  if (ok) 
  {
    RCLCPP_INFO(get_logger(),
      "vel_cmd_with_ack(lin=[%.2f,%.2f,%.2f], ang=[%.2f,%.2f,%.2f]): ack in %.2f ms",
      vx, vy, vz, wx, wy, wz, ms);
  } 
  else 
  {
    RCLCPP_WARN(get_logger(),
      "vel_cmd_with_ack(lin=[%.2f,%.2f,%.2f], ang=[%.2f,%.2f,%.2f]): TIMEOUT after %.2f ms (limit %d ms)",
      vx, vy, vz, wx, wy, wz, ms, vel_ack_timeout_ms_);
  }

  return ok;
}

bool LtrRobotDog::sport_mode_cmd_with_ack(uint8_t device_id, uint8_t mode)
{
  if (!is_active()) 
  {
    RCLCPP_WARN(get_logger(), "sport_mode_cmd_with_ack called while inactive; returning false");
    return false;
  }

  if (mode >= kModeCount) 
  {
    RCLCPP_WARN(get_logger(),
      "sport_mode_cmd_with_ack: mode=%u out of range (0..%u); rejecting",
      static_cast<unsigned>(mode), static_cast<unsigned>(kModeCount - 1));
    return false;
  }

  std::lock_guard<std::mutex> call_lock(sport_call_mutex_);
  ltr::msg::SportModeCmd msg;
  msg.device_id = device_id;
  msg.mode      = mode;

  {
    std::lock_guard<std::mutex> lk(ack_mutex_);
    pending_sport_cmd_  = msg;
    sport_ack_received_ = false;
  }

  const auto t_start = std::chrono::steady_clock::now();
  sport_pub_->publish(msg);

  bool ok = false;
  {
    std::unique_lock<std::mutex> lk(ack_mutex_);
    ok = ack_cv_.wait_for(
      lk, std::chrono::milliseconds(sport_ack_timeout_ms_),
      [this] { return sport_ack_received_; });
    pending_sport_cmd_.reset();
  }

  const auto ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t_start).count();

  if (ok) 
  {
    RCLCPP_INFO(get_logger(),
      "sport_mode_cmd_with_ack(device_id=%u, mode=%u): ack in %.2f ms",
      static_cast<unsigned>(device_id), static_cast<unsigned>(mode), ms);

    if (!kModeHasCompletionFeedback[mode]) 
    {
      const int8_t new_mode = static_cast<int8_t>(mode);
      const int8_t old_mode = current_sport_mode_.load();

      if (old_mode == static_cast<int8_t>(kModeSitdown) && mode == kModeDumping) 
      {
        RCLCPP_INFO(get_logger(),
          "sport_mode: SITDOWN -> DUMPING; scheduling %ld ms delay",
          static_cast<long>(kSitdownToDumpingDelay.count()));
        schedule_delayed_sport_mode(new_mode, kSitdownToDumpingDelay);
      } 
      else 
      {
        cancel_pending_sport_mode_update();
        const int8_t old = current_sport_mode_.exchange(new_mode);
        if (old != new_mode) 
        {
          RCLCPP_INFO(get_logger(),
            "sport_mode: mode=%u has no completion feedback; "
            "set sport_mode %d -> %d directly",
            static_cast<unsigned>(mode),
            static_cast<int>(old),
            static_cast<int>(new_mode));
        }
        else 
        {
          RCLCPP_DEBUG(get_logger(),
            "sport_mode: mode=%u already current; no-op",
            static_cast<unsigned>(mode));
        }
      }
    } 
    else 
    {
      cancel_pending_sport_mode_update();
      RCLCPP_DEBUG(get_logger(),
        "sport_mode: mode=%u awaits completion feedback; "
        "current_sport_mode_ unchanged (%d)",
        static_cast<unsigned>(mode),
        static_cast<int>(current_sport_mode_.load()));
    }
  }
  else 
  {
    RCLCPP_WARN(get_logger(),
      "sport_mode_cmd_with_ack(device_id=%u, mode=%u): "
      "TIMEOUT after %.2f ms (limit %d ms) — "
      "command may or may not have been executed by FSM; "
      "current_sport_mode_ NOT updated",
      static_cast<unsigned>(device_id), static_cast<unsigned>(mode), ms,
      sport_ack_timeout_ms_);
  }

  return ok;
}

void LtrRobotDog::sport_completion_cb(const ltr::msg::SportModeCmd::SharedPtr msg)
{
  fsm_.push(msg->device_id, msg->mode);
}

// ---------- old callbacks ----------
void LtrRobotDog::vel_ack_cb(const ltr::msg::VelCmd::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(ack_mutex_);
  
  if (!pending_vel_cmd_) 
    return;

  if (vel_cmd_equal(*msg, *pending_vel_cmd_)) 
  {
    vel_ack_received_ = true;
    ack_cv_.notify_all();
  }
}

void LtrRobotDog::sport_mode_ack_cb(const ltr::msg::SportModeCmd::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(ack_mutex_);

  if (!pending_sport_cmd_) 
    return;

  if (sport_cmd_equal(*msg, *pending_sport_cmd_)) 
  {
    sport_ack_received_ = true;
    ack_cv_.notify_all();
  }
}

void LtrRobotDog::sport_mode_cb(const std_msgs::msg::UInt8::SharedPtr msg)
{
  sport_mode_cmd(kDeviceType, msg->data);
}

void LtrRobotDog::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  vel_cmd(msg->linear.x,  msg->linear.y,  msg->linear.z,
          msg->angular.x, msg->angular.y, msg->angular.z);
}

void LtrRobotDog::cmd_vel_stamped_cb(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  vel_cmd(msg->twist.linear.x,  msg->twist.linear.y,  msg->twist.linear.z,
          msg->twist.angular.x, msg->twist.angular.y, msg->twist.angular.z);
}

void LtrRobotDog::lazy_sub_timer_cb()
{
  if (!is_active()) 
    return;

  const auto vel_subs   = vel_pub_->get_subscription_count();
  const auto sport_subs = sport_pub_->get_subscription_count();

  if (vel_subs > 0 && !cmd_vel_sub_)
  {
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_pure", 1,
      std::bind(&LtrRobotDog::cmd_vel_cb, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(),
      "cmd_vel_ltr subscription CREATED (%zu downstream on %s) [%s]",
      vel_subs, vel_topic_.c_str(), cmd_vel_sub_->get_topic_name());
  }
  else if (vel_subs == 0 && cmd_vel_sub_)
  {
    RCLCPP_INFO(get_logger(),
      "cmd_vel_ltr subscription DESTROYED (no downstream on %s) [%s]",
      vel_topic_.c_str(), cmd_vel_sub_->get_topic_name());
    cmd_vel_sub_.reset();
  }

  if (vel_subs > 0 && !cmd_vel_stamped_sub_)
  {
    cmd_vel_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", 1,
      std::bind(&LtrRobotDog::cmd_vel_stamped_cb, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(),
      "cmd_vel_ltr subscription CREATED (%zu downstream on %s) [%s]",
      vel_subs, vel_topic_.c_str(), cmd_vel_stamped_sub_->get_topic_name());
  }
  else if (vel_subs == 0 && cmd_vel_stamped_sub_)
  {
    RCLCPP_INFO(get_logger(),
      "cmd_vel_ltr subscription DESTROYED (no downstream on %s) [%s]",
      vel_topic_.c_str(), cmd_vel_stamped_sub_->get_topic_name());
    cmd_vel_stamped_sub_.reset();
  }

  if (sport_subs > 0 && !sport_mode_sub_) 
  {
    sport_mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "sport_mode", 1,
      std::bind(&LtrRobotDog::sport_mode_cb, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(),
      "sport_mode_ltr subscription CREATED (%zu downstream on %s)",
      sport_subs, sport_topic_.c_str());
  } 
  else if (sport_subs == 0 && sport_mode_sub_) 
  {
    sport_mode_sub_.reset();
    RCLCPP_INFO(get_logger(),
      "sport_mode_ltr subscription DESTROYED (no downstream on %s)",
      sport_topic_.c_str());
  }
}

void LtrRobotDog::lazy_pub_timer_cb()
{
  if (!is_active()) 
    return;

  pub_imu          = imu_pub_          && imu_pub_->get_subscription_count()          > 0;
  pub_imu_estimate = imu_estimate_pub_ && imu_estimate_pub_->get_subscription_count() > 0;
  pub_joint_state  = joint_state_pub_  && joint_state_pub_->get_subscription_count()  > 0;
  pub_battery      = battery_pub_      && battery_pub_->get_subscription_count()      > 0;
}

void LtrRobotDog::pull_fsm_completion_cb()
{
  if (!is_active())
    return;

  while (auto opt = fsm_.pop()) 
  {
    const uint8_t device_id = std::get<0>(*opt);
    const uint8_t mode      = std::get<1>(*opt);

    if (mode != kCompletionFlag) 
    {
      RCLCPP_DEBUG(get_logger(),
        "fsm_action_completion ignored (not completion): "
        "device_id=%u mode=%u",
        static_cast<unsigned>(device_id), static_cast<unsigned>(mode));
      continue;
    }

    const auto new_mode_opt = fb_device_to_mode(device_id);
    if (!new_mode_opt) 
    {
      RCLCPP_DEBUG(get_logger(),
        "fsm_action_completion for unsupported device_id=%u; ignoring",
        static_cast<unsigned>(device_id));
      continue;
    }
    const int8_t new_mode = static_cast<int8_t>(*new_mode_opt);
    cancel_pending_sport_mode_update();
    const int8_t old_mode = current_sport_mode_.exchange(new_mode);
    if (old_mode == new_mode) 
    {
      RCLCPP_DEBUG(get_logger(),
        "fsm_action_completion: device_id=%u -> mode=%d (unchanged)",
        static_cast<unsigned>(device_id), static_cast<int>(new_mode));
      continue;
    }

    RCLCPP_INFO(get_logger(),
      "fsm_action_completion: device_id=%u mode=%u -> sport_mode %d -> %d",
      static_cast<unsigned>(device_id),
      static_cast<unsigned>(mode),
      static_cast<int>(old_mode),
      static_cast<int>(new_mode));
  }
}

void LtrRobotDog::publish_sport_mode_cb()
{
  if (!is_active())
    return;

  if (!sport_mode_state_pub_)
    return;

  if (sport_mode_state_pub_->get_subscription_count() == 0)
    return;

  std_msgs::msg::Int8 msg;
  msg.data = current_sport_mode_.load();
  sport_mode_state_pub_->publish(msg);
}

void LtrRobotDog::schedule_delayed_sport_mode(int8_t mode, std::chrono::milliseconds delay)
{
  std::lock_guard<std::mutex> lk(sport_mode_delay_mutex_);

  if (pending_sport_mode_.load() == mode) 
  {
    RCLCPP_DEBUG(get_logger(),
      "schedule_delayed_sport_mode: mode=%d already pending; keeping timer",
      static_cast<int>(mode));
    return;
  }

  if (sport_mode_delay_timer_) 
  {
    sport_mode_delay_timer_->cancel();
    sport_mode_delay_timer_.reset();
  }

  pending_sport_mode_.store(mode);

  RCLCPP_INFO(get_logger(),
    "schedule_delayed_sport_mode: mode=%d will be applied in %ld ms",
    static_cast<int>(mode), static_cast<long>(delay.count()));

  sport_mode_delay_timer_ = create_wall_timer(
    delay,
    std::bind(&LtrRobotDog::apply_pending_sport_mode_cb, this));
}

void LtrRobotDog::apply_pending_sport_mode_cb()
{
  std::shared_ptr<rclcpp::TimerBase> my_timer;
  int8_t mode = -1;
  {
    std::lock_guard<std::mutex> lk(sport_mode_delay_mutex_);
    my_timer = sport_mode_delay_timer_;
    mode = pending_sport_mode_.exchange(-1);
  }

  if (mode < 0) 
  {
    {
      std::lock_guard<std::mutex> lk(sport_mode_delay_mutex_);
      if (my_timer && sport_mode_delay_timer_ == my_timer) 
      {
        my_timer->cancel();
        sport_mode_delay_timer_.reset();
      }
    }
    RCLCPP_DEBUG(get_logger(),
      "apply_pending_sport_mode_cb: pending was cancelled; nothing to do");
    return;
  }

  const int8_t old_mode = current_sport_mode_.exchange(mode);
  if (old_mode != mode) 
  {
    RCLCPP_INFO(get_logger(),
      "sport_mode: delayed update applied: %d -> %d",
      static_cast<int>(old_mode), static_cast<int>(mode));
  }

  {
    std::lock_guard<std::mutex> lk(sport_mode_delay_mutex_);
    if (my_timer && sport_mode_delay_timer_ == my_timer) 
    {
      my_timer->cancel();
      sport_mode_delay_timer_.reset();
    }
  }
}

void LtrRobotDog::cancel_pending_sport_mode_update()
{
  std::lock_guard<std::mutex> lk(sport_mode_delay_mutex_);

  const int8_t existing = pending_sport_mode_.exchange(-1);
  if (existing >= 0) 
  {
    RCLCPP_DEBUG(get_logger(),
      "cancel_pending_sport_mode_update: cancelled pending mode=%d",
      static_cast<int>(existing));
  }
  if (sport_mode_delay_timer_) 
  {
    sport_mode_delay_timer_->cancel();
    sport_mode_delay_timer_.reset();
  }
}

// ---------- new sensor-bridge callbacks ----------
void LtrRobotDog::hardware_state_cb(const ltr::msg::HardwareState::SharedPtr msg)
{
  if (!is_active())
    return;

  const uint64_t count = msg_count_++;

  // ---- 1 Hz throttled summary logs ----
  if (msg->imu.valid) {
    // q = [w, x, y, z]  (same convention as publish_imu)
    const double w = msg->imu.q[0], x = msg->imu.q[1];
    const double y = msg->imu.q[2], z = msg->imu.q[3];

    const double roll = std::atan2(
      2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    const double sinp = 2.0 * (w * y - z * x);
    const double pitch = std::fabs(sinp) >= 1.0
      ? std::copysign(kPi / 2.0, sinp)
      : std::asin(sinp);
    const double yaw = std::atan2(
      2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));

    RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
      "IMU rpy=[%.3f, %.3f, %.3f] rad", roll, pitch, yaw);
  }

  if (msg->power_board.valid) {
    RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
      "Battery voltage=%.2f V current=%.2f A",
      msg->power_board.input_voltage, msg->power_board.output_current);
  }

  if (pub_joint_state) {
    RCLCPP_DEBUG_STREAM_THROTTLE(get_logger(), *get_clock(), 1000,
      "Joints pos=" << format_joint_positions(msg->joints));
  }

  // ---- existing publish calls ----
  if (pub_imu && (count % 5) == 0)
    publish_imu(msg->imu);
  if (pub_imu_estimate && (count % 5) == 0)
    publish_imu_estimate(msg->imu_estimate);

  if (pub_joint_state) 
  {
    update_joint_state_msg(*msg);
  }
  if (pub_joint_state && (count % 10) == 0) 
  {
    publish_joint_state();
  }

  if (pub_battery && (count % 100) == 0)
    publish_battery(msg->power_board);
}
void LtrRobotDog::publish_imu(const ltr::msg::RawImu & imu)
{
  if (!imu.valid) 
    return;

  sensor_msgs::msg::Imu out;
  out.header.stamp = get_clock()->now();
  out.header.frame_id = imu_frame_id_;

  out.orientation.w = imu.q[0];
  out.orientation.x = imu.q[1];
  out.orientation.y = imu.q[2];
  out.orientation.z = imu.q[3];

  out.angular_velocity.x = imu.gyro[0];
  out.angular_velocity.y = imu.gyro[1];
  out.angular_velocity.z = imu.gyro[2];

  out.linear_acceleration.x = imu.accel[0];
  out.linear_acceleration.y = imu.accel[1];
  out.linear_acceleration.z = imu.accel[2];

  out.orientation_covariance[0] = kUnknownCovariance;
  out.angular_velocity_covariance[0] = kUnknownCovariance;
  out.linear_acceleration_covariance[0] = kUnknownCovariance;

  imu_pub_->publish(out);
}

void LtrRobotDog::publish_imu_estimate(const ltr::msg::Orientation & est)
{
  if (!est.valid) 
    return;

  sensor_msgs::msg::Imu out;
  out.header.stamp = get_clock()->now();
  out.header.frame_id = imu_frame_id_;

  out.orientation.w = est.q_ori[0];
  out.orientation.x = est.q_ori[1];
  out.orientation.y = est.q_ori[2];
  out.orientation.z = est.q_ori[3];

  out.angular_velocity.x = est.omega_b[0];
  out.angular_velocity.y = est.omega_b[1];
  out.angular_velocity.z = est.omega_b[2];

  out.linear_acceleration.x = est.a_b[0];
  out.linear_acceleration.y = est.a_b[1];
  out.linear_acceleration.z = est.a_b[2];

  out.orientation_covariance[0] = kUnknownCovariance;
  out.angular_velocity_covariance[0] = kUnknownCovariance;
  out.linear_acceleration_covariance[0] = kUnknownCovariance;

  imu_estimate_pub_->publish(out);
}

void LtrRobotDog::update_joint_state_msg(const ltr::msg::HardwareState & state)
{
  bool any_valid = false;
  for (std::size_t i = 0; i < state.joints.size(); ++i) 
  {
    if (!state.joints[i].valid) 
      continue;
    joint_state_msg_.position[i] = state.joints[i].position_rad;
    joint_state_msg_.velocity[i] = state.joints[i].velocity_rad_s;
    joint_state_msg_.effort[i] = state.joints[i].torque_valid
      ? state.joints[i].torque_nm
      : std::numeric_limits<double>::quiet_NaN();
    any_valid = true;
  }
  joint_state_msg_.header.stamp = get_clock()->now();
  joint_state_msg_has_valid_ = any_valid;
}

void LtrRobotDog::publish_joint_state()
{
  if (!joint_state_msg_has_valid_) 
    return;
  joint_state_pub_->publish(joint_state_msg_);
}

void LtrRobotDog::publish_battery(const ltr::msg::PowerBoard & power)
{
  if (!power.valid) 
    return;

  sensor_msgs::msg::BatteryState out;
  out.header.stamp = get_clock()->now();
  out.header.frame_id = base_frame_id_;

  out.voltage = power.input_voltage;
  out.current = power.output_current;
  out.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  out.present = true;

  battery_pub_->publish(out);
}

void LtrRobotDog::publish_static_imu_tf()
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = get_clock()->now();
  tf.header.frame_id = imu_tf_parent_;
  tf.child_frame_id = imu_tf_child_;

  tf.transform.translation.x = imu_tf_xyz_[0];
  tf.transform.translation.y = imu_tf_xyz_[1];
  tf.transform.translation.z = imu_tf_xyz_[2];

  tf2::Quaternion q;
  q.setRPY(imu_tf_rpy_[0], imu_tf_rpy_[1], imu_tf_rpy_[2]);
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  tf.transform.rotation.w = q.w();

  static_tf_broadcaster_.sendTransform(tf);
}

}  // namespace ltr