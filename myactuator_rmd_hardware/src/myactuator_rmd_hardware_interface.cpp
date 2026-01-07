#include "myactuator_rmd_hardware/myactuator_rmd_hardware_interface.hpp"

#include <atomic>
#include <chrono>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#if __has_include(<pthread.h>) && __has_include(<sched.h>)
  #include <pthread.h>
  #include <sched.h>
  #define MYACTUATOR_RMD_HARDWARE__THREAD_PRIORITY
#endif

#include <hardware_interface/actuator_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <myactuator_rmd/actuator_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <transmission_interface/handle.hpp>
#include <transmission_interface/transmission.hpp>
#include <transmission_interface/transmission_loader.hpp>


#include "myactuator_rmd_hardware/conversions.hpp"
#include "myactuator_rmd_hardware/low_pass_filter.hpp"


namespace myactuator_rmd_hardware {

  using CallbackReturn = MyActuatorRmdHardwareInterface::CallbackReturn;

  MyActuatorRmdHardwareInterface::~MyActuatorRmdHardwareInterface() {
    // If the controller manager is shutdown with Ctrl + C the on_deactivate methods won't be called!
    // We therefore shut down the actuator here.
    on_cleanup(rclcpp_lifecycle::State());
    return;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_configure(rclcpp_lifecycle::State const& /*previous_state*/) {
    if (info_.hardware_parameters.find("ifname") != info_.hardware_parameters.end()) {
      ifname_ = info_.hardware_parameters["ifname"];
    } else {
      RCLCPP_FATAL(getLogger(), "Could not parse CAN interface name!");
      return CallbackReturn::ERROR;
    }
    if (info_.hardware_parameters.find("actuator_id") != info_.hardware_parameters.end()) {
      actuator_id_ = std::stoi(info_.hardware_parameters["actuator_id"]);
    } else {
      RCLCPP_FATAL(getLogger(), "Could not parse CAN actuator id!");
      return CallbackReturn::ERROR;
    }
    if (info_.hardware_parameters.find("torque_constant") != info_.hardware_parameters.end()) {
      torque_constant_ = std::stod(info_.hardware_parameters["torque_constant"]);
    } else {
      torque_constant_ = std::numeric_limits<double>::quiet_NaN();
      RCLCPP_ERROR(getLogger(), "Could not parse torque constant, won't be able to use torque interface!");
    }
    if (info_.hardware_parameters.find("max_velocity") != info_.hardware_parameters.end()) {
      max_velocity_ = std::stod(info_.hardware_parameters["max_velocity"]);
    } else {
      max_velocity_ = 720.0;
      RCLCPP_INFO(getLogger(), "Max velocity not set, defaulting to '%f'.", max_velocity_);
    }
    if (info_.hardware_parameters.find("velocity_alpha") != info_.hardware_parameters.end()) {
      auto const velocity_alpha {std::stod(info_.hardware_parameters["velocity_alpha"])};
      velocity_low_pass_filter_ = std::make_unique<LowPassFilter>(velocity_alpha);
      RCLCPP_INFO(getLogger(), "Using velocity low-pass filter with filter constant '%f'.", velocity_alpha);
    } else {
      velocity_low_pass_filter_ = nullptr;
      RCLCPP_INFO(getLogger(), "Not using velocity low-pass filter.");
    }
    if (info_.hardware_parameters.find("effort_alpha") != info_.hardware_parameters.end()) {
      auto const effort_alpha {std::stod(info_.hardware_parameters["effort_alpha"])};
      effort_low_pass_filter_ = std::make_unique<LowPassFilter>(effort_alpha);
      RCLCPP_INFO(getLogger(), "Using effort low-pass filter with filter constant '%f'.", effort_alpha);
    } else {
      effort_low_pass_filter_ = nullptr;
      RCLCPP_INFO(getLogger(), "Not using effort low-pass filter.");
    }
    if (info_.hardware_parameters.find("cycle_time") != info_.hardware_parameters.end()) {
      cycle_time_ = std::chrono::milliseconds(std::stol(info_.hardware_parameters["cycle_time"]));
    } else {
      cycle_time_ = std::chrono::milliseconds(2);
      RCLCPP_INFO(getLogger(), "Cycle time not set, defaulting to '%ld' ms.", cycle_time_.count());
    }
    if (info_.hardware_parameters.find("timeout") != info_.hardware_parameters.end()) {
      timeout_= std::chrono::milliseconds(std::stoi(info_.hardware_parameters["timeout"]));
    } else {
      timeout_ = std::chrono::milliseconds(0);
      RCLCPP_INFO(getLogger(), "Timeout not set, defaulting to '%ld' ms", timeout_.count());
    }
    if (timeout_ == std::chrono::milliseconds(0)) {
      RCLCPP_INFO(getLogger(), "Timeout set to 0ms, it will not be used!");
    }
    driver_ = std::make_unique<myactuator_rmd::CanDriver>(ifname_);
    actuator_interface_ = std::make_unique<myactuator_rmd::ActuatorInterface>(*driver_, actuator_id_);
    if (!actuator_interface_) {
      RCLCPP_INFO(getLogger(), "Failed to create actuator interface!");
      return CallbackReturn::ERROR;
    }
    std::string const motor_model {actuator_interface_->getMotorModel()};
    RCLCPP_INFO(getLogger(), "Started actuator interface for actuator model '%s'!", motor_model.c_str());
    stop_async_thread_.store(false);
    if (!startAsyncThread(cycle_time_)) {
      RCLCPP_FATAL(getLogger(), "Failed to start async thread!");
      return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
  }
      
  CallbackReturn MyActuatorRmdHardwareInterface::on_cleanup(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    if (actuator_interface_) {
      actuator_interface_->shutdownMotor();
    }
    return CallbackReturn::SUCCESS;
  }
  
  CallbackReturn MyActuatorRmdHardwareInterface::on_shutdown(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    if (actuator_interface_) {
      actuator_interface_->shutdownMotor();
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_activate(rclcpp_lifecycle::State const& /*previous_state*/) {
    RCLCPP_INFO(getLogger(), "Actuator successfully started!");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_deactivate(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    if (actuator_interface_) {
      actuator_interface_->stopMotor();
    }
    RCLCPP_INFO(getLogger(), "Actuator successfully stopped!");
    return CallbackReturn::SUCCESS;
  }
  
  CallbackReturn MyActuatorRmdHardwareInterface::on_error(rclcpp_lifecycle::State const& /*previous_state*/) {
    stopAsyncThread();
    if (actuator_interface_) {
      actuator_interface_->stopMotor();
      actuator_interface_->reset();
      RCLCPP_INFO(getLogger(), "Actuator reset!");
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn MyActuatorRmdHardwareInterface::on_init(
    hardware_interface::HardwareComponentInterfaceParams const& params) {
    if (hardware_interface::ActuatorInterface::on_init(params) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }

    position_state_ = 0.0;
    velocity_state_ = 0.0;
    effort_state_ = 0.0;
    position_command_ = 0.0;
    velocity_command_ = 0.0;
    effort_command_ = 0.0;
    actuator_position_state_ = 0.0;
    actuator_velocity_state_ = 0.0;
    actuator_effort_state_ = 0.0;
    actuator_position_command_ = 0.0;
    actuator_velocity_command_ = 0.0;
    actuator_effort_command_ = 0.0;

    position_interface_running_.store(false);
    velocity_interface_running_.store(false);
    effort_interface_running_.store(false);

    if (info_.joints.size() != 1) {
      RCLCPP_FATAL(getLogger(), "Expected a single joint but got %zu joints.", info_.joints.size());
      return CallbackReturn::ERROR;
    }
    hardware_interface::ComponentInfo const& joint = info_.joints.at(0);

    if (joint.command_interfaces.size() != 3) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has %zu command interfaces found. 3 expected.",
        joint.name.c_str(), joint.command_interfaces.size()
      );
      return CallbackReturn::ERROR;
    }
    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION &&
        joint.command_interfaces[1].name != hardware_interface::HW_IF_VELOCITY &&
        joint.command_interfaces[2].name != hardware_interface::HW_IF_EFFORT) {
      RCLCPP_FATAL(getLogger(),
        "Joint '%s' has unexpected command interface '%s'. Expected '%s', '%s' and '%s' ",
        joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
        hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
        hardware_interface::HW_IF_EFFORT
      );
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 3) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has %zu state interfaces. 3 expected.",
        joint.name.c_str(), joint.state_interfaces.size()
      );
      return CallbackReturn::ERROR;
    }
    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has unexpected state interface '%s'. Expected '%s'",
        joint.name.c_str(), joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION
      );
      return CallbackReturn::ERROR;
    }
    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has unexpected state interface '%s'. Expected '%s'",
        joint.name.c_str(), joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY
      );
      return CallbackReturn::ERROR;
    }
    if (joint.state_interfaces[2].name != hardware_interface::HW_IF_EFFORT) {
      RCLCPP_FATAL(getLogger(), "Joint '%s' has unexpected state interface '%s'. Expected '%s'",
        joint.name.c_str(), joint.state_interfaces[2].name.c_str(), hardware_interface::HW_IF_EFFORT
      );
      return CallbackReturn::ERROR;
    }

    try {
      transmission_loader_ = std::make_unique<pluginlib::ClassLoader<transmission_interface::TransmissionLoader>>(
        "transmission_interface", "transmission_interface::TransmissionLoader");
      transmissions_loaded_ = load_transmissions_from_urdf();
      if (transmissions_loaded_) {
        RCLCPP_INFO(getLogger(), "Loaded %zu transmission(s) from URDF.", state_transmissions_.size());
      } else {
        RCLCPP_INFO(getLogger(), "No transmissions configured; using identity mapping between joint and actuator.");
      }
    } catch (std::exception const& e) {
      RCLCPP_ERROR(getLogger(), "Failed to create transmission loader: %s", e.what());
      transmissions_loaded_ = false;
    }

    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> MyActuatorRmdHardwareInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces {};
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_POSITION, &position_state_)
    );
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_VELOCITY, &velocity_state_)
    );
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_EFFORT, &effort_state_)
    );
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface> MyActuatorRmdHardwareInterface::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces {};
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_POSITION, &position_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_VELOCITY, &velocity_command_)
    );
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints.at(0).name, hardware_interface::HW_IF_EFFORT, &effort_command_)
    );
    return command_interfaces;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::prepare_command_mode_switch(
    std::vector<std::string> const& start_interfaces, std::vector<std::string> const& stop_interfaces) {
    bool position_interface_claimed {position_interface_running_.load()};
    bool velocity_interface_claimed {velocity_interface_running_.load()};
    bool effort_interface_claimed {effort_interface_running_.load()};

    for (auto const& stop_interface: stop_interfaces) {
      if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        position_interface_claimed = false;
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        velocity_interface_claimed = false;
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        effort_interface_claimed = false;
      }
    }

    for (auto const& start_interface: start_interfaces) {
      if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        if (velocity_interface_claimed || effort_interface_claimed) {
          RCLCPP_ERROR(getLogger(), "Can't claim position interface: Conflicting interface!");
          return hardware_interface::return_type::ERROR;
        }
        position_interface_claimed = true;
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        if (position_interface_claimed || effort_interface_claimed) {
          RCLCPP_ERROR(getLogger(), "Can't claim velocity interface: Conflicting interface!");
          return hardware_interface::return_type::ERROR;
        }
        velocity_interface_claimed = true;
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        if (std::isnan(torque_constant_)) {
          RCLCPP_ERROR(getLogger(), "Can't claim effort interface: Invalid torque constant!");
          return hardware_interface::return_type::ERROR;
        } else if (position_interface_claimed || velocity_interface_claimed) {
          RCLCPP_ERROR(getLogger(), "Can't claim effort interface: Conflicting interface!");
          return hardware_interface::return_type::ERROR;
        }
        effort_interface_claimed = true;
      }
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::perform_command_mode_switch(
    std::vector<std::string> const& start_interfaces, std::vector<std::string> const& stop_interfaces) {
    for (auto const& stop_interface: stop_interfaces) {
      if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        position_interface_running_.store(false);
        RCLCPP_INFO(getLogger(), "Stopping position interface...");
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        velocity_interface_running_.store(false);
        RCLCPP_INFO(getLogger(), "Stopping velocity interface...");
      } else if (stop_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        effort_interface_running_.store(false);
        RCLCPP_INFO(getLogger(), "Stopping effort interface...");
      }
    }

    for (auto const& start_interface: start_interfaces) {
      if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_POSITION) {
        position_interface_running_.store(true);
        RCLCPP_INFO(getLogger(), "Starting position interface...");
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_VELOCITY) {
        velocity_interface_running_.store(true);
        RCLCPP_INFO(getLogger(), "Starting velocity interface...");
      } else if (start_interface == info_.joints.at(0).name + "/" + hardware_interface::HW_IF_EFFORT) {
        effort_interface_running_.store(true);
        RCLCPP_INFO(getLogger(), "Starting effort interface...");
      }
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::read(rclcpp::Time const& /*time*/,
    rclcpp::Duration const& /*period*/) {
    actuator_position_state_ = async_position_state_.load();
    actuator_velocity_state_ = async_velocity_state_.load();
    actuator_effort_state_ = async_effort_state_.load();

    if (transmissions_loaded_) {
      try {
        for (auto& tx: state_transmissions_) {
          if (tx) {
            tx->actuator_to_joint();
          }
        }
      } catch (std::exception const& e) {
        RCLCPP_ERROR(getLogger(), "Transmission state propagation failed: %s", e.what());
        return hardware_interface::return_type::ERROR;
      }
    } else {
      position_state_ = actuator_position_state_;
      velocity_state_ = actuator_velocity_state_;
      effort_state_ = actuator_effort_state_;
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type MyActuatorRmdHardwareInterface::write(rclcpp::Time const& /*time*/,
    rclcpp::Duration const& /*period*/) {
    // TODO: Make sure that all commands are finite
    actuator_position_command_ = 0.0;
    actuator_velocity_command_ = 0.0;
    actuator_effort_command_ = 0.0;

    if (transmissions_loaded_) {
      try {
        for (auto& tx: command_transmissions_) {
          if (tx) {
            tx->joint_to_actuator();
          }
        }
      } catch (std::exception const& e) {
        RCLCPP_ERROR(getLogger(), "Transmission command propagation failed: %s", e.what());
        return hardware_interface::return_type::ERROR;
      }
    } else {
      actuator_position_command_ = position_command_;
      actuator_velocity_command_ = velocity_command_;
      actuator_effort_command_ = effort_command_;
    }

    if (position_interface_running_) {
      async_position_command_.store(actuator_position_command_);
    } else if (velocity_interface_running_) {
      async_velocity_command_.store(actuator_velocity_command_);
    } else if (effort_interface_running_) {
      async_effort_command_.store(actuator_effort_command_);
    }
    return hardware_interface::return_type::OK;
  }

  rclcpp::Logger MyActuatorRmdHardwareInterface::getLogger() {
    return rclcpp::get_logger("MyActuatorRmdHardwareInterface");
  }

  void MyActuatorRmdHardwareInterface::asyncThread(std::chrono::milliseconds const& cycle_time) {
    actuator_interface_->setTimeout(timeout_);
    while (!stop_async_thread_) {
      auto const now {std::chrono::steady_clock::now()};
      auto const wakeup_time {now + cycle_time};
      if (position_interface_running_) {
        feedback_ = actuator_interface_->sendPositionAbsoluteSetpoint(radToDeg(async_position_command_.load()), max_velocity_);
      } else if (velocity_interface_running_) {
        feedback_ = actuator_interface_->sendVelocitySetpoint(radToDeg(async_velocity_command_.load()));
      } else if (effort_interface_running_) {
        feedback_ = actuator_interface_->sendTorqueSetpoint(async_effort_command_.load(), torque_constant_);
      } else {
        feedback_ = actuator_interface_->getMotorStatus2();
      }

      double const position_state {feedback_.shaft_angle};
      double velocity_state {feedback_.shaft_speed};
      if (velocity_low_pass_filter_) {
        velocity_state = velocity_low_pass_filter_->apply(velocity_state);
      }
      double current_state {feedback_.current};
      if (effort_low_pass_filter_) {
        current_state = effort_low_pass_filter_->apply(current_state);
      }
      async_position_state_.store(degToRad(position_state));
      async_velocity_state_.store(degToRad(velocity_state));
      async_effort_state_.store(currentToTorque(current_state, torque_constant_));

      std::this_thread::sleep_until(wakeup_time);
    }
    actuator_interface_->setTimeout(std::chrono::milliseconds(0));
    return;
  }

  bool MyActuatorRmdHardwareInterface::startAsyncThread(std::chrono::milliseconds const& cycle_time) {
    if (!async_thread_.joinable()) {
      async_thread_ = std::thread(&MyActuatorRmdHardwareInterface::asyncThread, this, cycle_time);
    } else {
      RCLCPP_WARN(getLogger(), "Could not start command thread, command thread already running!");
      return false;
    }

#ifdef MYACTUATOR_RMD_HARDWARE__THREAD_PRIORITY
    std::ifstream realtime_file {"/sys/kernel/realtime", std::ios::in};
    bool has_realtime {false};
    if (realtime_file.is_open()) {
      realtime_file >> has_realtime;
    }

    int policy {};
    struct ::sched_param param {};
    ::pthread_getschedparam(async_thread_.native_handle(), &policy, &param);
    if (has_realtime) {
      policy = SCHED_FIFO;
      RCLCPP_INFO(getLogger(), "Real-time system detected: Setting policy to 'SCHED_FIFO'...");
    }
    int const max_thread_priority {::sched_get_priority_max(policy)};
    if (max_thread_priority != -1) {
      param.sched_priority = max_thread_priority;
      if (::pthread_setschedparam(async_thread_.native_handle(), policy, &param) == 0) {
        RCLCPP_INFO(getLogger(), "Set thread priority '%d' and policy '%d' to async thread!",
          param.sched_priority, policy);
      } else {
        RCLCPP_WARN(getLogger(), "Failed to set thread priority '%d' and policy '%d' to async thread!",
          param.sched_priority, policy);
      }
    } else {
      RCLCPP_WARN(getLogger(), "Could not set thread priority to async thread: Failed to get max priority!");
    }
#endif  // MYACTUATOR_RMD_HARDWARE__THREAD_PRIORITY

    return true;
  }

  void MyActuatorRmdHardwareInterface::stopAsyncThread() {
    if (async_thread_.joinable()) {
      stop_async_thread_.store(true);
      async_thread_.join();
    } else {
      RCLCPP_WARN(getLogger(), "Could not stop command thread: Not running!");
    }
    return;
  }

  double* MyActuatorRmdHardwareInterface::get_value_ptr(bool joint, bool state, std::string const& interface_name) {
    if (joint && state) {
      if (interface_name == hardware_interface::HW_IF_POSITION) {
        return &position_state_;
      }
      if (interface_name == hardware_interface::HW_IF_VELOCITY) {
        return &velocity_state_;
      }
      if (interface_name == hardware_interface::HW_IF_EFFORT) {
        return &effort_state_;
      }
    } else if (joint && !state) {
      if (interface_name == hardware_interface::HW_IF_POSITION) {
        return &position_command_;
      }
      if (interface_name == hardware_interface::HW_IF_VELOCITY) {
        return &velocity_command_;
      }
      if (interface_name == hardware_interface::HW_IF_EFFORT) {
        return &effort_command_;
      }
    } else if (!joint && state) {
      if (interface_name == hardware_interface::HW_IF_POSITION) {
        return &actuator_position_state_;
      }
      if (interface_name == hardware_interface::HW_IF_VELOCITY) {
        return &actuator_velocity_state_;
      }
      if (interface_name == hardware_interface::HW_IF_EFFORT) {
        return &actuator_effort_state_;
      }
    } else {
      if (interface_name == hardware_interface::HW_IF_POSITION) {
        return &actuator_position_command_;
      }
      if (interface_name == hardware_interface::HW_IF_VELOCITY) {
        return &actuator_velocity_command_;
      }
      if (interface_name == hardware_interface::HW_IF_EFFORT) {
        return &actuator_effort_command_;
      }
    }

    RCLCPP_WARN(getLogger(), "Unsupported interface '%s' in transmission mapping", interface_name.c_str());
    return nullptr;
  }

  bool MyActuatorRmdHardwareInterface::build_transmission_handles(
    hardware_interface::TransmissionInfo const& info,
    bool for_state,
    std::vector<transmission_interface::JointHandle>& joint_handles,
    std::vector<transmission_interface::ActuatorHandle>& actuator_handles) {
    joint_handles.clear();
    actuator_handles.clear();

    for (auto const& joint: info.joints) {
      auto const& iface_list = for_state ? joint.state_interfaces : joint.command_interfaces;
      std::string const iface = iface_list.empty() ? hardware_interface::HW_IF_POSITION : iface_list.front();
      double* ptr = get_value_ptr(true, for_state, iface);
      if (!ptr) {
        RCLCPP_ERROR(getLogger(), "Failed to build joint handle for '%s/%s'", joint.name.c_str(), iface.c_str());
        return false;
      }
      joint_handles.emplace_back(joint.name, iface, ptr);
    }

    for (auto const& actuator: info.actuators) {
      auto const& iface_list = for_state ? actuator.state_interfaces : actuator.command_interfaces;
      std::string const iface = iface_list.empty() ? hardware_interface::HW_IF_POSITION : iface_list.front();
      double* ptr = get_value_ptr(false, for_state, iface);
      if (!ptr) {
        RCLCPP_ERROR(getLogger(), "Failed to build actuator handle for '%s/%s'", actuator.name.c_str(), iface.c_str());
        return false;
      }
      actuator_handles.emplace_back(actuator.name, iface, ptr);
    }

    return true;
  }

  bool MyActuatorRmdHardwareInterface::load_transmissions_from_urdf() {
    state_transmissions_.clear();
    command_transmissions_.clear();
    state_actuator_handles_.clear();
    state_joint_handles_.clear();
    command_actuator_handles_.clear();
    command_joint_handles_.clear();

    if (!transmission_loader_) {
      return false;
    }

    if (info_.transmissions.empty()) {
      return false;
    }

    for (auto const& tx_info: info_.transmissions) {
      std::shared_ptr<transmission_interface::TransmissionLoader> loader_inst;
      try {
        loader_inst = transmission_loader_->createSharedInstance(tx_info.type);
      } catch (std::exception const& e) {
        RCLCPP_ERROR(getLogger(), "Failed to instantiate transmission loader '%s': %s", tx_info.type.c_str(), e.what());
        return false;
      }

      auto tx_state = loader_inst->load(tx_info);
      auto tx_command = loader_inst->load(tx_info);
      if (!tx_state || !tx_command) {
        RCLCPP_ERROR(getLogger(), "Transmission loader returned null for '%s'", tx_info.name.c_str());
        return false;
      }

      std::vector<transmission_interface::JointHandle> joint_state_handles;
      std::vector<transmission_interface::ActuatorHandle> actuator_state_handles;
      if (!build_transmission_handles(tx_info, true, joint_state_handles, actuator_state_handles)) {
        return false;
      }

      std::vector<transmission_interface::JointHandle> joint_command_handles;
      std::vector<transmission_interface::ActuatorHandle> actuator_command_handles;
      if (!build_transmission_handles(tx_info, false, joint_command_handles, actuator_command_handles)) {
        return false;
      }

      try {
        tx_state->configure(joint_state_handles, actuator_state_handles);
        tx_command->configure(joint_command_handles, actuator_command_handles);
      } catch (std::exception const& e) {
        RCLCPP_ERROR(getLogger(), "Failed to configure transmission '%s': %s", tx_info.name.c_str(), e.what());
        return false;
      }

      state_transmissions_.push_back(tx_state);
      command_transmissions_.push_back(tx_command);
      state_joint_handles_.push_back(joint_state_handles);
      state_actuator_handles_.push_back(actuator_state_handles);
      command_joint_handles_.push_back(joint_command_handles);
      command_actuator_handles_.push_back(actuator_command_handles);
    }

    return true;
  }

}  // namespace myactuator_rmd_hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(myactuator_rmd_hardware::MyActuatorRmdHardwareInterface, hardware_interface::ActuatorInterface)
