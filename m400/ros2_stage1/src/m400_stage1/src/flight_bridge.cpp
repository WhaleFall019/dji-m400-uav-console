#include "backend.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <m400_control_interfaces/action/flight_transition.hpp>
#include <m400_control_interfaces/msg/control_authority.hpp>
#include <m400_control_interfaces/msg/control_status.hpp>
#include <m400_control_interfaces/msg/yaw_setpoint.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace m400 {
namespace interfaces = m400_control_interfaces;
using Flight = interfaces::action::FlightTransition;
using Handle = rclcpp_action::ServerGoalHandle<Flight>;
using Trigger = std_srvs::srv::Trigger;
using Vec = geometry_msgs::msg::TwistStamped;
using Yaw = interfaces::msg::YawSetpoint;

namespace {
enum class Mode { None, Velocity, Heading, Hover };
const char *modeName(Mode mode) {
  switch (mode) {
    case Mode::Velocity: return "velocity";
    case Mode::Heading: return "heading";
    case Mode::Hover: return "hover";
    default: return "idle";
  }
}
bool motionSafe(const Status &state) {
  return state.fresh && state.flight == kInAir && state.gps >= 3 && state.gps <= 5 &&
      (state.display == kGpsMode || state.display == kSdkMode);
}
struct Transition {
  std::shared_ptr<Handle> handle;
  bool takeoff;
  Clock::time_point deadline;
  bool sent = false;
  bool cancellation_sent = false;
  uint64_t last_sample = 0;
  int stable_samples = 0;
};
struct Motion {
  Mode mode = Mode::None;
  Setpoint setpoint;
  Clock::time_point expires{};
};
}

class FlightBridge : public rclcpp::Node {
 public:
  FlightBridge() : Node("m400_flight_bridge") {
    kind_ = fixed("backend", std::string("disabled"));
    const auto socket = fixed("previous_psdk_socket", std::string("/workspace/m400/app/control-ipc/psdk.sock"));
    const int hz = limit("joystick_hz", 20, 10, 50);
    timeout_ms_ = limit("command_timeout_ms", 350, 150, 1000);
    authority_idle_ms_ = limit("authority_idle_ms", 3000, timeout_ms_, 10000);
    action_seconds_ = limit("action_timeout_s", 40, 5, 120);
    hover_ms_ = limit("hover_ms", 1000, timeout_ms_, authority_idle_ms_);
    xy_max_ = limit("max_horizontal_mps", 1.0, 0.05, 2.0);
    z_max_ = limit("max_vertical_mps", 0.5, 0.05, 1.0);
    yaw_max_ = limit("max_yaw_rate_radps", 0.2617993878, 0.01, 0.52);
    backend_ = makeBackend(kind_, socket);

    status_pub_ = create_publisher<interfaces::msg::ControlStatus>("/drone/control_status", 10);
    authority_pub_ = create_publisher<interfaces::msg::ControlAuthority>(
        "/drone/control_authority", rclcpp::QoS(1).reliable().transient_local());
    obtain_service_ = create_service<Trigger>("/drone/obtain_control",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) { obtain(*response); });
    release_service_ = create_service<Trigger>("/drone/release_control",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          const auto s = backend_->status();
          if (transition_) {
            response->message = note("flight_transition_active");
            return;
          }
          if (!held_ && !waiting_) {
            response->message = note("no_bridge_authority");
            return;
          }
          response->success = release(s, "released_by_request");
          response->message = reason_;
        });
    hover_service_ = create_service<Trigger>("/drone/hover",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          const auto s = backend_->status();
          if (!canMotion(s)) {
            response->message = note("hover_requires_healthy_airborne_authority");
            return;
          }
          motion_ = {Mode::Hover, {}, Clock::now() + std::chrono::milliseconds(hover_ms_)};
          response->success = true;
          response->message = note("hover_setpoint_accepted");
        });

    rclcpp::QoS setpoint_qos(1);
    setpoint_qos.best_effort().durability_volatile();
    velocity_sub_ = create_subscription<Vec>("/drone/cmd_vel", setpoint_qos,
        [this](Vec::ConstSharedPtr message) { velocity(*message); });
    yaw_sub_ = create_subscription<Yaw>("/drone/cmd_yaw", setpoint_qos,
        [this](Yaw::ConstSharedPtr message) { heading(*message); });
    takeoff_server_ = createTransitionServer("/drone/takeoff", true);
    land_server_ = createTransitionServer("/drone/land", false);
    timer_ = create_wall_timer(std::chrono::milliseconds(1000 / hz), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "M400 Stage 1 backend=%s, joystick_hz=%d, timeout_ms=%d",
                kind_.c_str(), hz, timeout_ms_);
  }
  ~FlightBridge() override {
    if (backend_ && (held_ || waiting_)) release(backend_->status(), "bridge_shutdown");
  }

 private:
  template <typename T> T fixed(const std::string &key, T value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(key, value, descriptor);
  }
  template <typename T> T limit(const std::string &key, T value, T low, T high) {
    T result = fixed(key, value);
    if (result < low || result > high || !std::isfinite(result)) {
      throw std::runtime_error("Parameter outside Stage 1 limits: " + key);
    }
    return result;
  }
  std::string note(const std::string &reason, uint64_t code = 0) {
    if (reason_ != reason || sdk_code_ != code) {
      RCLCPP_INFO(get_logger(), "control: %s, sdk_code=0x%llx", reason.c_str(),
                  static_cast<unsigned long long>(code));
    }
    reason_ = reason;
    sdk_code_ = code;
    return reason;
  }
  bool owns(const Status &s) const {
    return held_ && s.owner == kSdkOwner && s.event_sequence == held_sequence_;
  }
  bool canMotion(const Status &s) const {
    return owns(s) && !transition_ && motionSafe(s);
  }
  void obtain(Trigger::Response &response) {
    const auto s = backend_->status();
    if (!s.connected || !s.fresh || s.aircraft_type != kM400) {
      response.message = note("m400_telemetry_unavailable");
      return;
    }
    if (held_ || waiting_ || s.owner == kSdkOwner || transition_) {
      response.message = note("authority_request_busy");
      return;
    }
    if (s.flight != kGround && !motionSafe(s)) {
      response.message = note("authority_request_flight_condition");
      return;
    }
    const auto code = backend_->obtain();
    if (code != 0) {
      response.message = note("authority_request_rejected", code);
      return;
    }
    waiting_ = true;
    obtain_sequence_ = s.event_sequence;
    authority_deadline_ = Clock::now() + std::chrono::seconds(2);
    response.success = true;
    response.message = note("authority_request_accepted_waiting_event");
  }
  bool release(const Status &s, const std::string &reason) {
    const bool can_brake = owns(s) && motionSafe(s) && motion_.mode != Mode::None;
    const bool release_request = owns(s) || (waiting_ && s.event_sequence <= obtain_sequence_) ||
        (waiting_ && s.owner == kSdkOwner);
    const auto brake = can_brake ? backend_->send({}) : 0;
    const auto code = release_request ? backend_->release() : 0;
    held_ = waiting_ = false;
    motion_ = {};
    if (code || brake) {
      note(code ? "authority_release_unconfirmed" : "zero_setpoint_unconfirmed", code ? code : brake);
      return false;
    }
    note(reason);
    return true;
  }
  enum class Outcome { Success, Abort, Cancel };
  void endTransition(Outcome outcome, const std::string &reason, uint64_t code = 0) {
    auto result = std::make_shared<Flight::Result>();
    result->reached = outcome == Outcome::Success;
    result->reason = note(reason, code);
    result->sdk_code = code;
    auto handle = transition_->handle;
    transition_.reset();
    if (outcome == Outcome::Success) handle->succeed(result);
    else if (outcome == Outcome::Cancel) handle->canceled(result);
    else handle->abort(result);
    idle_deadline_ = Clock::now() + std::chrono::milliseconds(authority_idle_ms_);
  }
  rclcpp_action::Server<Flight>::SharedPtr createTransitionServer(const std::string &name, bool takeoff) {
    return rclcpp_action::create_server<Flight>(this, name,
        [this, takeoff](const rclcpp_action::GoalUUID &, std::shared_ptr<const Flight::Goal> goal) {
          const auto s = backend_->status();
          if (!goal->confirm || transition_ || motion_.mode != Mode::None || !owns(s) ||
              !s.fresh || (takeoff ? s.flight != kGround || s.gps < 3 || s.gps > 5 : s.flight != kInAir)) {
            note("flight_goal_rejected");
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<Handle> &goal) {
          if (!transition_ || transition_->handle != goal || (transition_->takeoff && transition_->sent)) {
            note("flight_cancel_not_available");
            return rclcpp_action::CancelResponse::REJECT;
          }
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this, takeoff](const std::shared_ptr<Handle> &handle) {
          transition_ = Transition{handle, takeoff, Clock::now() + std::chrono::seconds(action_seconds_)};
          note(takeoff ? "takeoff_queued" : "land_queued");
        });
  }
  void transitionTick(const Status &s, Clock::time_point now) {
    auto &t = *transition_;
    if (now >= t.deadline) {
      endTransition(Outcome::Abort, "flight_feedback_timeout");
      release(s, "authority_released_after_transition_timeout");
      return;
    }
    if (!t.sent) {
      if (t.handle->is_canceling()) {
        endTransition(Outcome::Cancel, "canceled_before_sdk");
        return;
      }
      if (t.takeoff ? s.flight != kGround || s.gps < 3 || s.gps > 5 : s.flight != kInAir) {
        endTransition(Outcome::Abort, "flight_state_changed_before_sdk");
        return;
      }
      const auto code = backend_->startFlight(t.takeoff);
      if (code) {
        endTransition(Outcome::Abort, t.takeoff ? "takeoff_sdk_rejected" : "land_sdk_rejected", code);
        return;
      }
      t.sent = true;
      t.last_sample = s.flight_sequence;
      note(t.takeoff ? "takeoff_waiting_telemetry" : "land_waiting_telemetry");
      return;
    }
    if (t.handle->is_canceling() && !t.cancellation_sent) {
      const auto code = backend_->cancelLanding();
      if (code) {
        endTransition(Outcome::Abort, "land_cancel_sdk_rejected", code);
        return;
      }
      t.cancellation_sent = true;
      t.stable_samples = 0;
      t.last_sample = s.flight_sequence;
    }
    auto feedback = std::make_shared<Flight::Feedback>();
    feedback->flight_state = s.flight;
    feedback->display_mode = s.display;
    feedback->telemetry_fresh = s.fresh;
    t.handle->publish_feedback(feedback);
    if (s.flight_sequence == t.last_sample) return;
    t.last_sample = s.flight_sequence;
    const bool reached = t.cancellation_sent ? s.flight == kInAir && s.display != kLandingMode :
        t.takeoff ? s.flight == kInAir && s.display != kTakeoffMode : s.flight == kGround;
    t.stable_samples = reached ? t.stable_samples + 1 : 0;
    if (t.stable_samples >= 3) {
      if (t.cancellation_sent) endTransition(Outcome::Cancel, "landing_cancel_confirmed");
      else endTransition(Outcome::Success, t.takeoff ? "airborne_confirmed" : "landed_confirmed");
    }
  }
  bool validStamp(const builtin_interfaces::msg::Time &stamp, rclcpp::Time &last) {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000) return false;
    const rclcpp::Time sample(stamp, get_clock()->get_clock_type());
    const int64_t age = (now() - sample).nanoseconds();
    if (sample.nanoseconds() == 0 || sample <= last || age < -50000000LL ||
        age > timeout_ms_ * 1000000LL) return false;
    last = sample;
    return true;
  }
  bool admit(const Status &s, Mode mode) {
    return canMotion(s) && (motion_.mode == Mode::None || motion_.mode == mode);
  }
  void velocity(const Vec &message) {
    const auto s = backend_->status();
    const auto &v = message.twist.linear;
    const auto &a = message.twist.angular;
    if (!admit(s, Mode::Velocity) || message.header.frame_id != "base_link" ||
        !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
        a.x != 0 || a.y != 0 || !std::isfinite(a.z) ||
        std::hypot(v.x,v.y) > xy_max_ || std::abs(v.z) > z_max_ || std::abs(a.z) > yaw_max_ ||
        !validStamp(message.header.stamp, last_velocity_)) {
      if (rejected_mode_ != Mode::Velocity)
        RCLCPP_WARN(get_logger(), "cmd_vel rejected: authority, state, frame, stamp, limit, or competing command");
      rejected_mode_ = Mode::Velocity;
      return;
    }
    rejected_mode_ = Mode::None;
    motion_ = {Mode::Velocity, {v.x,v.y,v.z,a.z,false}, Clock::now() + std::chrono::milliseconds(timeout_ms_)};
    note("velocity_setpoint_accepted");
  }
  void heading(const Yaw &message) {
    const auto s = backend_->status();
    if (!admit(s, Mode::Heading) || message.header.frame_id != "map" ||
        !std::isfinite(message.yaw_rad) || std::abs(message.yaw_rad) > 3.141592653589793 ||
        !validStamp(message.header.stamp, last_heading_)) {
      if (rejected_mode_ != Mode::Heading)
        RCLCPP_WARN(get_logger(), "cmd_yaw rejected: authority, state, frame, stamp, limit, or competing command");
      rejected_mode_ = Mode::Heading;
      return;
    }
    rejected_mode_ = Mode::None;
    motion_ = {Mode::Heading, {0,0,0,message.yaw_rad,true}, Clock::now() + std::chrono::milliseconds(timeout_ms_)};
    note("heading_setpoint_accepted");
  }
  void tick() {
    const auto now = Clock::now();
    const auto s = backend_->status();
    if (waiting_ && s.event_sequence > obtain_sequence_) {
      if (s.owner == kSdkOwner && s.owner_event == 3 && s.fresh) {
        held_ = true;
        held_sequence_ = s.event_sequence;
        idle_deadline_ = now + std::chrono::milliseconds(authority_idle_ms_);
        waiting_ = false;
        note("authority_confirmed");
      } else {
        release(s, "authority_denied_or_preempted");
      }
    }
    if (waiting_ && now >= authority_deadline_) release(s, "authority_confirmation_timeout");
    if (held_ && !owns(s)) {
      held_ = false;
      motion_ = {};
      if (transition_) endTransition(Outcome::Abort, "authority_lost");
      else note("authority_lost");
    }
    if (held_ && !s.fresh) {
      if (transition_) endTransition(Outcome::Abort, "telemetry_timeout");
      release(s, "telemetry_timeout");
    }
    if (held_ && transition_) {
      transitionTick(s, now);
    } else if (held_ && motion_.mode != Mode::None) {
      if (!motionSafe(s) || now >= motion_.expires) {
        release(s, motionSafe(s) ? "command_timeout" : "motion_condition_lost");
      } else {
        const auto code = backend_->send(motion_.setpoint);
        if (code) {
          note("joystick_sdk_rejected", code);
          const bool handed_back = release(s, "released_after_joystick_error");
          if (handed_back) note("joystick_sdk_rejected", code);
        }
      }
    } else if (held_ && now >= idle_deadline_) {
      release(s, "authority_idle_timeout");
    }
    if (++ticks_ % 4 == 0 || s.event_sequence != published_authority_) publish(s);
  }
  void publish(const Status &s) {
    interfaces::msg::ControlStatus status;
    status.header.stamp = now();
    status.backend = kind_;
    status.aircraft_connected = kind_ == "psdk" && s.connected && s.fresh;
    status.aircraft_type = s.aircraft_type;
    status.aircraft_firmware = s.firmware;
    status.telemetry_fresh = s.fresh;
    status.flight_state = s.flight;
    status.display_mode = s.display;
    status.gps_control_level = s.gps;
    status.command = transition_ ? (transition_->takeoff ? "takeoff" : "land") : modeName(motion_.mode);
    status.authority_held = owns(s);
    status.sdk_code = sdk_code_;
    status.reason = reason_;
    status_pub_->publish(status);
    interfaces::msg::ControlAuthority authority;
    authority.header = status.header;
    authority.owner = s.owner;
    authority.event_reason = s.owner_event;
    authority.event_sequence = s.event_sequence;
    authority.held_by_bridge = status.authority_held;
    authority_pub_->publish(authority);
    published_authority_ = s.event_sequence;
  }

  std::unique_ptr<Backend> backend_;
  std::string kind_, reason_ = "waiting_for_aircraft";
  uint64_t sdk_code_ = 0, held_sequence_ = 0, obtain_sequence_ = 0;
  uint64_t published_authority_ = std::numeric_limits<uint64_t>::max();
  unsigned ticks_ = 0;
  int timeout_ms_, authority_idle_ms_, action_seconds_, hover_ms_;
  double xy_max_, z_max_, yaw_max_;
  bool held_ = false, waiting_ = false;
  Mode rejected_mode_ = Mode::None;
  Motion motion_;
  std::optional<Transition> transition_;
  Clock::time_point authority_deadline_{}, idle_deadline_{};
  rclcpp::Time last_velocity_{0,0,RCL_ROS_TIME}, last_heading_{0,0,RCL_ROS_TIME};
  rclcpp::Publisher<interfaces::msg::ControlAuthority>::SharedPtr authority_pub_;
  rclcpp::Publisher<interfaces::msg::ControlStatus>::SharedPtr status_pub_;
  rclcpp::Service<Trigger>::SharedPtr obtain_service_, release_service_, hover_service_;
  rclcpp::Subscription<Vec>::SharedPtr velocity_sub_;
  rclcpp::Subscription<Yaw>::SharedPtr yaw_sub_;
  rclcpp_action::Server<Flight>::SharedPtr takeoff_server_, land_server_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}

int main(int argc, char **argv) {
  rclcpp::init(argc,argv);
  int code = 0;
  try {
    auto bridge = std::make_shared<m400::FlightBridge>();
    rclcpp::spin(bridge);
    bridge.reset();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("m400_flight_bridge"), "%s", error.what());
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return code;
}
