#include "pixi_kuka_ros2/joint_follower.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace pixi_kuka_ros2 {

// Joint impedance to the joints of another arm, which a JointState topic reports.
//
// Sunrise's joint stiffness is zero and FRI repeats its last torque, so an activation or an update
// that fails leaves the arm with nothing that holds it: neither does.
class JointFollowController : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override {
    try {
      const JointFollowerParams defaults;
      auto_declare<std::vector<std::string>>("joints", {});
      auto_declare<std::string>("source_topic", "/leader/joint_states");
      auto_declare<double>("source_timeout_s", 0.05);
      declare_joints("stiffness", defaults.stiffness);
      declare_joints("damping", defaults.damping);
      declare_joints("max_torque", defaults.max_torque);
      declare_joints("max_speed", defaults.max_speed);
      auto_declare<double>("align_speed", defaults.align_speed);
      auto_declare<double>("aligned_rad", defaults.aligned_rad);
      auto_declare<double>("max_delta_tau", defaults.max_delta_tau);
      gains_callback_ = get_node()->add_on_set_parameters_callback(
          [this](const std::vector<rclcpp::Parameter> &parameters) {
            return set_gains(parameters);
          });
    } catch (const std::exception &exception) {
      RCLCPP_ERROR(get_node()->get_logger(), "Initialization failed: %s", exception.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration configuration;
    configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto &joint : joints_) {
      configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
    }
    return configuration;
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    controller_interface::InterfaceConfiguration configuration;
    configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto *interface :
         {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY}) {
      for (const auto &joint : joints_) {
        configuration.names.push_back(joint + "/" + interface);
      }
    }
    return configuration;
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    const auto node = get_node();
    joints_ = node->get_parameter("joints").as_string_array();
    if (joints_.size() != kJoints) {
      RCLCPP_ERROR(node->get_logger(), "Parameter 'joints' must name %zu joints.", kJoints);
      return controller_interface::CallbackReturn::ERROR;
    }
    JointVector *const vectors[] = {&params_.stiffness, &params_.damping, &params_.max_torque,
                                    &params_.max_speed};
    const char *const names[] = {"stiffness", "damping", "max_torque", "max_speed"};
    for (std::size_t index = 0; index < 4; ++index) {
      if (!to_joints(node->get_parameter(names[index]).as_double_array(), vectors[index])) {
        RCLCPP_ERROR(node->get_logger(), "%s", invalid(names[index]).c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    params_.align_speed = node->get_parameter("align_speed").as_double();
    params_.aligned_rad = node->get_parameter("aligned_rad").as_double();
    params_.max_delta_tau = node->get_parameter("max_delta_tau").as_double();
    params_buffer_.writeFromNonRT(params_);
    source_timeout_ =
        std::chrono::duration<double>(node->get_parameter("source_timeout_s").as_double());

    source_subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
        node->get_parameter("source_topic").as_string(), rclcpp::SensorDataQoS().keep_last(1),
        [this](const sensor_msgs::msg::JointState::ConstSharedPtr message) {
          receive(*message);
        });

    state_publisher_ = std::make_unique<StatePublisher>(
        node->create_publisher<std_msgs::msg::Float64MultiArray>(
            "~/state", rclcpp::SystemDefaultsQoS()));
    state_publisher_->lock();
    auto &message = state_publisher_->msg_;
    message.layout.dim.resize(1);
    message.layout.dim[0].label = "aligned,stale,q_ref[7],tau[7]";
    message.layout.dim[0].size = kStateSize;
    message.layout.dim[0].stride = kStateSize;
    message.data.assign(kStateSize, 0.0);
    state_publisher_->unlock();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    started_ = false;
    dq_.setZero();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time &,
                                           const rclcpp::Duration &) override {
    const bool positions_read = read_state();
    if (!started_) {
      follower_.activate(q_);
      started_ = positions_read;
    }

    const Source &source = *source_buffer_.readFromRT();
    const bool stale = std::chrono::steady_clock::now() - source.received > source_timeout_;
    if (started_) {
      // The nominal period: a late cycle must not become a large step of the reference.
      follower_.update(*params_buffer_.readFromRT(), q_, dq_, 1.0 / get_update_rate(),
                       stale ? nullptr : &source.joints);
    }
    for (std::size_t index = 0; index < kJoints; ++index) {
      (void)command_interfaces_[index].set_value(follower_.tau()[index]);
    }
    publish_state(stale);
    return controller_interface::return_type::OK;
  }

 private:
  static constexpr std::size_t kJoints = JointVector::SizeAtCompileTime;
  static constexpr std::uint32_t kStateSize = 2 + 2 * kJoints;

  struct Source {
    JointSource joints;
    std::chrono::steady_clock::time_point received;
  };
  using StatePublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>;

  void declare_joints(const std::string &name, const JointVector &values) {
    auto_declare<std::vector<double>>(name, {values.begin(), values.end()});
  }

  static bool to_joints(const std::vector<double> &values, JointVector *joints) {
    if (values.size() != kJoints) {
      return false;
    }
    *joints = Eigen::Map<const JointVector>(values.data());
    return joints->allFinite() && joints->minCoeff() >= 0.0;
  }

  static std::string invalid(const std::string &name) {
    return name + " needs " + std::to_string(kJoints) + " finite values of at least 0";
  }

  rcl_interfaces::msg::SetParametersResult set_gains(
      const std::vector<rclcpp::Parameter> &parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    JointFollowerParams params = params_;
    for (const auto &parameter : parameters) {
      const auto &name = parameter.get_name();
      if (name != "stiffness" && name != "damping") {
        continue;
      }
      auto &gains = name == "stiffness" ? params.stiffness : params.damping;
      if (!to_joints(parameter.as_double_array(), &gains)) {
        result.successful = false;
        result.reason = invalid(name);
        return result;
      }
    }
    params_ = params;
    params_buffer_.writeFromNonRT(params_);
    return result;
  }

  void receive(const sensor_msgs::msg::JointState &message) {
    const auto &names = message.name;
    if (message.position.size() != names.size() || message.velocity.size() != names.size()) {
      return;
    }
    Source source;
    for (std::size_t index = 0; index < kJoints; ++index) {
      const std::size_t from =
          std::find(names.begin(), names.end(), joints_[index]) - names.begin();
      if (from == names.size()) {
        return;
      }
      source.joints.q[index] = message.position[from];
      source.joints.dq[index] = message.velocity[from];
    }
    if (!source.joints.q.allFinite() || !source.joints.dq.allFinite()) {
      return;
    }
    source.received = std::chrono::steady_clock::now();
    source_buffer_.writeFromNonRT(source);
  }

  // False if a position is missing. What is missing keeps its last value.
  bool read_state() {
    bool positions_read = true;
    for (std::size_t index = 0; index < kJoints; ++index) {
      positions_read &= read(index, &q_[index]);
      read(kJoints + index, &dq_[index]);
    }
    return positions_read;
  }

  bool read(std::size_t interface, double *value) {
    const auto measured = state_interfaces_[interface].get_optional();
    if (!measured.has_value() || !std::isfinite(*measured)) {
      return false;
    }
    *value = *measured;
    return true;
  }

  void publish_state(bool stale) {
    if (!state_publisher_->trylock()) {
      return;
    }
    auto &data = state_publisher_->msg_.data;
    data[0] = follower_.aligned() ? 1.0 : 0.0;
    data[1] = stale ? 1.0 : 0.0;
    Eigen::Map<JointVector>(data.data() + 2) = follower_.q_ref();
    Eigen::Map<JointVector>(data.data() + 2 + kJoints) = follower_.tau();
    state_publisher_->unlockAndPublish();
  }

  std::vector<std::string> joints_;
  JointFollower follower_;
  JointVector q_ = JointVector::Zero();
  JointVector dq_ = JointVector::Zero();
  // The reference starts at the first complete reading of the joints after an activation.
  bool started_ = false;

  JointFollowerParams params_;
  realtime_tools::RealtimeBuffer<JointFollowerParams> params_buffer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr gains_callback_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr source_subscription_;
  realtime_tools::RealtimeBuffer<Source> source_buffer_;
  std::chrono::duration<double> source_timeout_{0.0};

  std::unique_ptr<StatePublisher> state_publisher_;
};

}  // namespace pixi_kuka_ros2

PLUGINLIB_EXPORT_CLASS(
    pixi_kuka_ros2::JointFollowController,
    controller_interface::ControllerInterface)
