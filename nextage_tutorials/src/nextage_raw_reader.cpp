#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <omniORB4/Naming.hh>
#include <omniORB4/omniORB.h>

#include "RTC.hh"
#include "RobotHardwareService.hh"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace
{
using HardwareService = OpenHRP::RobotHardwareService;
using HardwareServiceVar = OpenHRP::RobotHardwareService_var;
using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

constexpr int qnx_service_port = 2810;
constexpr std::array joint_names = {
  "CHEST_JOINT0", "HEAD_JOINT0", "HEAD_JOINT1",
  "RARM_JOINT0", "RARM_JOINT1", "RARM_JOINT2", "RARM_JOINT3", "RARM_JOINT4", "RARM_JOINT5",
  "LARM_JOINT0", "LARM_JOINT1", "LARM_JOINT2", "LARM_JOINT3", "LARM_JOINT4", "LARM_JOINT5"};

class RawReader : public rclcpp::Node
{
public:
  explicit RawReader(CORBA::ORB_ptr orb)
  : Node("nextage_raw_reader"), orb_(CORBA::ORB::_duplicate(orb))
  {
    nameservice_ = declare_parameter<std::string>(
      "nameservice", "corbaloc:iiop:127.0.0.1:31505/NameService");
    qnx_host_ = declare_parameter<std::string>("qnx_host", "192.168.128.10");
    forwarded_port_ = declare_parameter<int>("forwarded_service_port", 32810);
    const auto poll_hz = declare_parameter<double>("poll_hz", 100.0);
    if (!std::isfinite(poll_hz) || poll_hz <= 0.0 || poll_hz > 200.0 ||
      forwarded_port_ < 0 || forwarded_port_ > 65535)
    {
      throw std::invalid_argument("poll_hz must be in (0, 200] and forwarded_service_port in [0, 65535]");
    }
    joint_states_ = create_publisher<sensor_msgs::msg::JointState>(
      declare_parameter<std::string>("joint_states_topic", "/joint_states"), 10);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/nextage_raw/diagnostics", 10);
    poll_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / poll_hz), [this] { poll(); });
  }

private:
  CORBA::Object_var route_reference(CORBA::Object_ptr object)
  {
    if (forwarded_port_ == 0) {
      return CORBA::Object::_duplicate(object);
    }
    CORBA::String_var reference = orb_->object_to_string(object);
    const std::string ior = reference.in();
    if (ior.rfind("IOR:", 0) != 0 || (ior.size() - 4) % 2 != 0) {
      throw std::runtime_error("Invalid CORBA object reference");
    }

    std::vector<CORBA::Octet> bytes;
    bytes.reserve((ior.size() - 4) / 2);
    for (std::size_t i = 4; i < ior.size(); i += 2) {
      bytes.push_back(static_cast<CORBA::Octet>(std::stoul(ior.substr(i, 2), nullptr, 16)));
    }
    cdrEncapsulationStream input(bytes.data(), bytes.size());
    IOP::IOR decoded;
    decoded <<= input;
    for (CORBA::ULong i = 0; i < decoded.profiles.length(); ++i) {
      const auto& profile = decoded.profiles[i];
      if (profile.tag != IOP::TAG_INTERNET_IOP) {
        continue;
      }
      IIOP::ProfileBody address;
      IIOP::unmarshalProfile(profile, address);
      if (qnx_host_ != address.address.host.in() || address.address.port != qnx_service_port) {
        continue;
      }

      static constexpr char hex[] = "0123456789ABCDEF";
      std::string uri = "corbaloc:iiop:";
      uri += std::to_string(address.version.major) + "." + std::to_string(address.version.minor);
      uri += "@127.0.0.1:" + std::to_string(forwarded_port_) + "/";
      for (CORBA::ULong j = 0; j < address.object_key.length(); ++j) {
        const auto octet = address.object_key[j];
        uri += '%';
        uri += hex[octet >> 4];
        uri += hex[octet & 0x0F];
      }
      return orb_->string_to_object(uri.c_str());
    }
    throw std::runtime_error("QNX object does not advertise " + qnx_host_ + ":2810");
  }

  HardwareServiceVar find_hardware(const RTC::ConnectorProfile& profile)
  {
    for (CORBA::ULong i = 0; i < profile.properties.length(); ++i) {
      const auto& property = profile.properties[i];
      const std::string key = property.name.in();
      const char* value = nullptr;
      if (key.find("RobotHardwareService") == std::string::npos ||
        !(property.value >>= value) || value == nullptr || std::string(value).rfind("IOR:", 0) != 0)
      {
        continue;
      }
      CORBA::Object_var raw = orb_->string_to_object(value);
      CORBA::Object_var reachable = route_reference(raw);
      HardwareServiceVar service = HardwareService::_narrow(reachable);
      if (!CORBA::is_nil(service)) {
        return service;
      }
    }
    return HardwareService::_nil();
  }

  HardwareServiceVar connect_hardware()
  {
    CORBA::Object_var raw = orb_->string_to_object(nameservice_.c_str());
    CosNaming::NamingContext_var naming = CosNaming::NamingContext::_narrow(raw);
    if (CORBA::is_nil(naming)) {
      throw std::runtime_error("CORBA NameService unavailable");
    }
    CosNaming::Name name;
    name.length(1);
    name[0].id = "RobotHardware0";
    name[0].kind = "rtc";
    CORBA::Object_var rtc_ref = naming->resolve(name);
    CORBA::Object_var reachable = route_reference(rtc_ref);
    RTC::RTObject_var rtc = RTC::RTObject::_narrow(reachable);
    if (CORBA::is_nil(rtc)) {
      throw std::runtime_error("RobotHardware0.rtc is not an RT component");
    }
    RTC::ComponentProfile_var component = rtc->get_component_profile();
    for (CORBA::ULong i = 0; i < component->port_profiles.length(); ++i) {
      const auto& profile = component->port_profiles[i];
      for (CORBA::ULong j = 0; j < profile.interfaces.length(); ++j) {
        const auto& interface = profile.interfaces[j];
        if (std::string(interface.type_name.in()) != "RobotHardwareService" ||
          interface.polarity != RTC::PROVIDED)
        {
          continue;
        }

        CORBA::Object_var port_ref = route_reference(profile.port_ref);
        RTC::PortService_var port = RTC::PortService::_narrow(port_ref);
        if (CORBA::is_nil(port)) {
          continue;
        }
        RTC::ConnectorProfileList_var connectors = port->get_connector_profiles();
        for (CORBA::ULong k = 0; k < connectors->length(); ++k) {
          HardwareServiceVar service = find_hardware(connectors[k]);
          if (!CORBA::is_nil(service)) {
            return service;
          }
        }

        // The legacy CorbaPort exports service references through its connector profile.
        // Use a temporary connector if the legacy bridge has not already created one.
        RTC::ConnectorProfile discovery;
        discovery.name = "nextage_raw_reader";
        discovery.connector_id = "";
        discovery.ports.length(1);
        discovery.ports[0] = RTC::PortService::_duplicate(profile.port_ref);
        if (port->connect(discovery) != RTC::RTC_OK) {
          throw std::runtime_error("RobotHardwareService connector discovery failed");
        }
        HardwareServiceVar service;
        try {
          service = find_hardware(discovery);
        } catch (...) {
          port->disconnect(discovery.connector_id);
          throw;
        }
        if (port->disconnect(discovery.connector_id) != RTC::RTC_OK) {
          throw std::runtime_error("Could not release temporary RobotHardwareService connector");
        }
        if (!CORBA::is_nil(service)) {
          return service;
        }
      }
    }
    throw std::runtime_error("RobotHardwareService reference unavailable");
  }

  void report_status(const rclcpp::Time& stamp, const HardwareService::RobotState* state,
    const std::string& error = "")
  {
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = stamp;
    auto& status = message.status.emplace_back();
    status.name = "NEXTAGE raw: RobotHardware";
    status.hardware_id = qnx_host_;
    if (state == nullptr) {
      status.level = DiagnosticStatus::STALE;
      status.message = error;
    } else {
      std::size_t calibrated = 0;
      std::size_t enabled = 0;
      std::size_t powered = 0;
      std::size_t alarms = 0;
      std::size_t reported = 0;
      for (CORBA::ULong i = 0; i < state->servoState.length(); ++i) {
        if (state->servoState[i].length() == 0) {
          continue;
        }
        const auto bits = static_cast<std::uint32_t>(state->servoState[i][0]);
        ++reported;
        calibrated += (bits & HardwareService::CALIB_STATE_MASK) != 0;
        enabled += (bits & HardwareService::SERVO_STATE_MASK) != 0;
        powered += (bits & HardwareService::POWER_STATE_MASK) != 0;
        alarms += (bits & HardwareService::SERVO_ALARM_MASK) != 0;
      }
      status.level = alarms ? DiagnosticStatus::ERROR :
        (reported != joint_names.size() ? DiagnosticStatus::WARN : DiagnosticStatus::OK);
      status.message = alarms ? "Servo alarm reported" :
        (reported != joint_names.size() ? "Incomplete servo status" : "Receiving hardware state");
      for (const auto& [key, value] : {
          std::pair{"joints_reporting_servo_status", reported},
          std::pair{"calibrated_joints", calibrated}, std::pair{"servo_enabled_joints", enabled},
          std::pair{"powered_joints", powered}, std::pair{"joints_with_servo_alarm", alarms}})
      {
        auto& field = status.values.emplace_back();
        field.key = key;
        field.value = std::to_string(value);
      }
    }
    diagnostics_->publish(message);
  }

  void poll()
  {
    const auto elapsed = std::chrono::steady_clock::now();
    if (elapsed < retry_at_) {
      return;
    }
    try {
      if (CORBA::is_nil(hardware_)) {
        hardware_ = connect_hardware();
      }
      HardwareService::RobotState_var state;
      hardware_->getStatus(state.out());
      const auto stamp = now();
      if (state->angle.length() != joint_names.size()) {
        throw std::runtime_error("Expected 15 joint angles from RobotHardwareService");
      }
      sensor_msgs::msg::JointState message;
      message.header.stamp = stamp;
      message.name.assign(joint_names.begin(), joint_names.end());
      for (CORBA::ULong i = 0; i < state->angle.length(); ++i) {
        if (!std::isfinite(state->angle[i])) {
          throw std::runtime_error("RobotHardwareService returned a non-finite joint angle");
        }
        message.position.push_back(state->angle[i]);
      }
      joint_states_->publish(message);
      if (elapsed >= next_diagnostics_) {
        report_status(stamp, state.operator->());
        next_diagnostics_ = elapsed + std::chrono::seconds(1);
      }
    } catch (const CORBA::Exception& error) {
      on_failure(error._name());
    } catch (const std::exception& error) {
      on_failure(error.what());
    }
  }

  void on_failure(const std::string& error)
  {
    hardware_ = HardwareService::_nil();
    retry_at_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    next_diagnostics_ = retry_at_;
    report_status(now(), nullptr, error);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "QNX state unavailable: %s", error.c_str());
  }

  CORBA::ORB_var orb_;
  HardwareServiceVar hardware_;
  std::string nameservice_;
  std::string qnx_host_;
  int forwarded_port_;
  std::chrono::steady_clock::time_point retry_at_{};
  std::chrono::steady_clock::time_point next_diagnostics_{};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
};
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int orb_argc = 1;
  char* orb_argv[] = {argv[0], nullptr};
  CORBA::ORB_var orb = CORBA::ORB_init(orb_argc, orb_argv);
  omniORB::setClientConnectTimeout(500);
  omniORB::setClientCallTimeout(500);
  rclcpp::spin(std::make_shared<RawReader>(orb));
  orb->destroy();
  rclcpp::shutdown();
  return 0;
}
