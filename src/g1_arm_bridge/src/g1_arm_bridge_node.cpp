// g1_arm_bridge: MoveIt (FollowJointTrajectory) -> Unitree G1 29-DoF + Dex3.
//
//  Body : subscribes /lowstate, publishes /lowcmd at 500 Hz for motors 0-28 (29-34 zeroed). Legs + waist hold the position captured from
//         the first lowstate; arms track the active trajectory (cubic Hermite, dq as feed-forward) or hold the last target.
//  Hands: publishes /dex3/{left,right}/cmd (unitree_hg/HandCmd, DDS rt/dex3/*/cmd) at 100 Hz in the real Dex3 format.
//  Also : /joint_states (29 body + 14 hand joints, URDF names) and the four FollowJointTrajectory action servers used by MoveIt.
//
// output_mode arm_sdk (real robot, Unitree's controller keeps running): publishes /arm_sdk (or /arm_sdk_dryrun with dry_run) for motors
// 12-28 with the blend weight in motor_cmd[29].q. Nothing is published until ~/engage. States:
//   WAIT_STATE -> IDLE -> RAMP_IN (weight 0->1, 3 s) -> ACTIVE -> RETURNING (back to the engage pose) -> RAMP_OUT (->0) -> ZERO (0.5 s) -> IDLE
// RETURNING (startReturn) never drives back into the engage pose, where the hands may rest on the hips: shoulder rolls out to
// return_shoulder_roll first, then elbow / wrists back, then shoulder yaw, then pitch, a roll further out comes in to that angle last; the rolls are not brought in under
// power: RAMP_OUT takes kp to 0 and the arms sink on the damping kd. An arm already at the engage pose except for its roll does not move.
// Normal release (~/release, first SIGINT/SIGTERM) goes through RETURNING; faults (stale /lowstate, foreign command messages) hold and ramp
// out over 3 s; a second signal ramps out over 2 s at once.
//
// output_mode lowcmd, lowcmd_profile real (default; robot suspended, in debug mode): same engage/release states. RAMP_IN ramps the gains
// 0->1 at the pose captured at engage (legs + waist keep holding it). Normal release returns to that pose and then DAMPING (kp 0, small kd,
// tau 0, all 29 motors, >= 0.5 s; kp and tau_ff ramp down over 1 s first). Faults (stale /lowstate, foreign /lowcmd) and a second signal go to DAMPING at once. Starts only after
// /lowcmd has been SILENT for >= 1.5 s (message flow, own messages ignored; idle publisher endpoints do not matter, as in the lab's code);
// any foreign message later means damping and exit. dry_run publishes /lowcmd_dryrun only and merely logs that it would have refused.
// lowcmd_profile sim (set by sim.launch.py): the previous behaviour (publishes at once, holds).
//
// Link-loss watchdog (arm_sdk and real lowcmd, parameter require_heartbeat, default true): the operator side publishes ~/heartbeat at 10 Hz.
// Arm joint |command - measured| > tracking_error_limit for tracking_error_time (ACTIVE or RETURNING) -> TRACKING_ABORT, same hold and exits.
// REMOTE E-STOP (every output mode with command publishers): L2+B in /lowstate.wireless_remote on 2 consecutive samples -> damping (kp 0, tau 0,
// kd arm_damping_kd on the arms, damping_kd elsewhere) for damping_time, STOPPED latched, nothing else published until the bridge is restarted.
// engage needs a fresh one. In ACTIVE, none for heartbeat_timeout (1 s) -> LINK_LOST: goals aborted, the joints of an aborted trajectory hold
// the pose measured at that moment (an arm without one keeps its command, so it does not move), new goals rejected. Stays there until the heartbeat is back AND ~/engage is called (-> ACTIVE), or ~/release (-> RETURNING).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <future>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "g1_arm_bridge/gravity_comp.hpp"
#include "g1_arm_bridge/joint_map.hpp"
#include "g1_arm_bridge/output.hpp"
#include "g1_arm_bridge/safe_return.hpp"
#include "g1_arm_bridge/trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "unitree_hg/msg/hand_cmd.hpp"
#include "unitree_hg/msg/hand_state.hpp"
#include "unitree_hg/msg/low_cmd.hpp"
#include "unitree_hg/msg/low_state.hpp"
#include "urdf/model.h"

using namespace std::chrono_literals;
using namespace g1_arm_bridge;
using FJT = control_msgs::action::FollowJointTrajectory;
using GoalHandle = rclcpp_action::ServerGoalHandle<FJT>;

namespace {
// Dex3 per-motor mode byte: bits 0-3 motor id, bits 4-6 status (1 = enable), bit 7 timeout (1 = stop). As in the Unitree examples.
uint8_t dex3Mode(int id, bool timeout = false) {
  return static_cast<uint8_t>((id & 0x0F) | ((0x01 & 0x07) << 4) | ((timeout ? 1 : 0) << 7));
}
enum class ArmState { WAIT_STATE, IDLE, RAMP_IN, ACTIVE, RETURNING, RAMP_OUT, ZERO, DAMPING, LINK_LOST, TRACKING_ABORT, STOPPED };
const char *stateName(ArmState s) {
  static const char *n[] = {"WAIT_STATE", "IDLE", "RAMP_IN", "ACTIVE", "RETURNING", "RAMP_OUT", "ZERO", "DAMPING", "LINK_LOST", "TRACKING_ABORT", "STOPPED"};
  return n[static_cast<int>(s)];
}
constexpr int kFirstArmSdkMotor = 12;   // arm_sdk drives waist (12-14) + arms (15-28)
volatile std::sig_atomic_t g_signals = 0;
}  // namespace

struct Controller {
  std::string name;
  std::set<int> allowed;                       // unified joint indices this controller owns
  rclcpp_action::Server<FJT>::SharedPtr server;
  std::shared_ptr<GoalHandle> goal;            // active goal (nullptr = idle -> hold last target)
  std::vector<int> goal_idx;                   // unified index of each joint of the active goal
  JointTrajectory traj;
  std::vector<double> final_q, tol, path_tol;
  double goal_time_tol{1.0};
  rclcpp::Time start{0, 0, RCL_ROS_TIME}, finish_start{0, 0, RCL_ROS_TIME};
  bool finishing{false};
  double max_err{0.0};
  double traj_t{0.0};                          // arm_sdk: trajectory clock, slowed when the velocity cap would be exceeded
};

class G1ArmBridge : public rclcpp::Node {
 public:
  G1ArmBridge() : Node("g1_arm_bridge") {
    const auto output_mode = declare_parameter<std::string>("output_mode", "lowcmd");
    arm_sdk_ = output_mode == "arm_sdk";
    const auto profile = declare_parameter<std::string>("lowcmd_profile", "real");
    if (profile != "real" && profile != "sim") throw std::runtime_error("lowcmd_profile must be 'real' or 'sim'");
    real_lowcmd_ = output_mode == "lowcmd" && profile == "real";
    managed_ = arm_sdk_ || real_lowcmd_;   // engage / release state machine, velocity cap, diagnostics
    hand_state_source_ = declare_parameter<std::string>("hand_state_source", "command_echo");
    hand_kp_ = declare_parameter<double>("hand_kp", 1.5);
    hand_kd_ = declare_parameter<double>("hand_kd", 0.1);
    hand_ramp_time_ = std::max(0.0, declare_parameter<double>("hand_ramp_time", 2.0));   // s: hand kp rises 0 -> hand_kp from the first command of each hand
    const double control_rate = declare_parameter<double>("control_rate", 500.0);
    const double hand_rate = declare_parameter<double>("hand_rate", 100.0);
    const double js_rate = declare_parameter<double>("joint_state_rate", 100.0);
    lowstate_timeout_ = declare_parameter<double>("lowstate_timeout", managed_ ? 0.05 : 0.1);
    start_tol_ = declare_parameter<double>("start_tolerance", managed_ ? 0.05 : 0.1);
    default_goal_tol_ = declare_parameter<double>("default_goal_tolerance", real_lowcmd_ ? 0.15 : (arm_sdk_ ? 0.1 : 0.03));   // no gravity comp by default: kp 40/60 sags
    default_goal_time_tol_ = declare_parameter<double>("default_goal_time_tolerance", 1.0);
    gravity_comp_ = declare_parameter<bool>("gravity_comp", false);
    gravity_comp_scale_ = std::clamp(declare_parameter<double>("gravity_comp_scale", 1.0), 0.0, 1.0);
    gravity_comp_waist_ = declare_parameter<bool>("gravity_comp_waist", true);
    gravity_scale_target_ = gravity_comp_scale_;
    const std::string urdf_xml = declare_parameter<std::string>("robot_description", "");

    // Gains from unitree_ros2 example g1_low_level_example.cpp (stage 1): kp 100 for motors 0-12 (legs + waist yaw), 50 for the rest
    // (waist roll/pitch + arms), kd 1.0 everywhere.
    std::vector<double> kp_def(kNumBody, 50.0), kd_def(kNumBody, 1.0);
    for (int i = 0; i < 13; ++i) kp_def[i] = 100.0;
    if (real_lowcmd_) {   // unitree_sdk2 example/g1/low_level/g1_ankle_swing_example.cpp lines 67-82
      kp_def = {60, 60, 60, 100, 40, 40, 60, 60, 60, 100, 40, 40, 60, 40, 40, 40, 40, 40, 40, 40, 40, 40, 40, 40, 40, 40, 40, 40, 40};
      kd_def = {1, 1, 1, 2, 1, 1, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    }
    auto kp = declare_parameter<std::vector<double>>("body_kp", kp_def);
    auto kd = declare_parameter<std::vector<double>>("body_kd", kd_def);
    if (static_cast<int>(kp.size()) != kNumBody || static_cast<int>(kd.size()) != kNumBody)
      throw std::runtime_error("body_kp / body_kd must have 29 entries");
    for (int i = 0; i < kNumBody; ++i) { kp_[i] = kp[i]; kd_[i] = kd[i]; }

    // arm_sdk mode (gains of Unitree's g1_arm7_sdk_dds_example); hands off unless asked for
    dry_run_ = declare_parameter<bool>("dry_run", false);
    auto_engage_ = declare_parameter<bool>("auto_engage", false);
    hands_enabled_ = declare_parameter<bool>("hands_enabled", !managed_);
    damping_kd_ = std::clamp(declare_parameter<double>("damping_kd", 1.0), 0.1, 5.0);
    arm_damping_kd_ = std::clamp(declare_parameter<double>("arm_damping_kd", 8.0), 0.1, 8.0);   // arm joints in DAMPING (Unitree's own deploy code damps with kd 8)
    tracking_limit_ = declare_parameter<double>("tracking_error_limit", 0.25);   // rad, 0 = off. Modelled sag without gravity comp reaches 0.22
    if (tracking_limit_ != 0.0) tracking_limit_ = std::clamp(tracking_limit_, 0.05, 0.6);
    tracking_time_ = std::clamp(declare_parameter<double>("tracking_error_time", 0.2), 0.05, 1.0);
    damping_time_ = std::max(0.5, declare_parameter<double>("damping_time", 1.0));
    const double sdk_kp = declare_parameter<double>("arm_sdk_kp", 60.0), sdk_kd = declare_parameter<double>("arm_sdk_kd", 1.5);
    max_vel_ = std::clamp(declare_parameter<double>("max_joint_velocity", 0.5), 0.01, 0.5);
    max_step_ = std::clamp(declare_parameter<double>("max_joint_step", 0.002), 1e-4, 0.002);
    require_heartbeat_ = declare_parameter<bool>("require_heartbeat", true) && managed_;
    heartbeat_timeout_ = std::clamp(declare_parameter<double>("heartbeat_timeout", 1.0), 0.2, 1.0);
    if (arm_sdk_)
      for (int i = kFirstArmSdkMotor; i < kNumBody; ++i) { kp_[i] = sdk_kp; kd_[i] = sdk_kd; }
    control_period_ = 1.0 / control_rate;

    if (hand_state_source_ != "command_echo" && hand_state_source_ != "topic")
      throw std::runtime_error("hand_state_source must be 'command_echo' or 'topic'");
    if (urdf_xml.empty()) throw std::runtime_error("parameter robot_description (URDF xml) is required for joint limits");
    loadLimits(urdf_xml);
    output_mode_ = output_mode;
    // output_mode: "lowcmd" (rt/lowcmd, implemented), "arm_sdk" (rt/arm_sdk, NOT implemented yet), "none" (observer: /lowstate + Dex3 state ->
    // /joint_states only; NO command publishers and NO action servers, i.e. MoveIt goals cannot be executed against it)
    none_mode_ = output_mode_ == "none";
    if (output_mode_ != "lowcmd" && !none_mode_ && !arm_sdk_) throw std::runtime_error("unknown output_mode '" + output_mode_ + "' (lowcmd | arm_sdk | none)");
    hand_state_topic_[0] = declare_parameter<std::string>("hand_state_topic_left", "/dex3/left/state");
    hand_state_topic_[1] = declare_parameter<std::string>("hand_state_topic_right", "/dex3/right/state");
    // single-publisher guard: /lowcmd and /dex3/*/cmd publishers are created only after the startup check passed (activatePublishers),
    // so a second instance that refuses to start never shows up as a publisher and cannot disturb the running one.
    guard_enabled_ = declare_parameter<bool>("single_publisher_guard", true);
    guard_startup_wait_ = declare_parameter<double>("guard_startup_wait", 1.0);
    lowcmd_silence_ = std::max(1.5, declare_parameter<double>("lowcmd_silence", 1.5));
    guard_period_ = declare_parameter<double>("guard_period", 0.1);
    return_roll_ = std::clamp(declare_parameter<double>("return_shoulder_roll", 0.85), 0.5, 1.5);   // outward shoulder roll of the return pose [rad]
    const std::string gm_xml = declare_parameter<std::string>("gravity_model_description", "");   // empty: use robot_description
    gc_ = std::make_unique<GravityCompensator>(gm_xml.empty() ? urdf_xml : gm_xml);
    gravity_model_is_robot_ = gm_xml.empty();

    for (int i = 0; i < kNumJoints; ++i) name_to_idx_[jointName(i)] = i;
    for (int i = 0; i < kNumJoints; ++i) target_[i] = 0.0;
    if (managed_) {   // the return's collision check needs the meshes: fail at startup, not at release
      const std::string share = ament_index_cpp::get_package_share_directory("g1_description");
      return_checker_ = std::make_unique<ReturnChecker>(urdf_xml, std::vector<std::string>{share.substr(0, share.find_last_of('/'))});
    }

    lowstate_sub_ = create_subscription<unitree_hg::msg::LowState>(
        "/lowstate", 10, [this](unitree_hg::msg::LowState::SharedPtr m) { onLowState(*m); });
    if (hand_state_source_ == "topic") {
      hand_state_sub_[0] = create_subscription<unitree_hg::msg::HandState>(
          hand_state_topic_[0], 10, [this](unitree_hg::msg::HandState::SharedPtr m) { onHandState(0, *m); });
      hand_state_sub_[1] = create_subscription<unitree_hg::msg::HandState>(
          hand_state_topic_[1], 10, [this](unitree_hg::msg::HandState::SharedPtr m) { onHandState(1, *m); });
    }
    js_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    track_pub_ = create_publisher<std_msgs::msg::Float64>("~/arm_tracking_error", 10);
    dev_pub_ = create_publisher<std_msgs::msg::Float64>("~/leg_waist_deviation", 10);
    last_goal_err_pub_ = create_publisher<std_msgs::msg::Float64>("~/last_goal_max_tracking_error", 10);
    gc_pub_ = create_publisher<sensor_msgs::msg::JointState>("~/gravity_check", 10);   // position = model tau_g, velocity = applied torque, effort = feed-forward tau
    hold_pub_ = create_publisher<sensor_msgs::msg::JointState>("~/hold_q", rclcpp::QoS(1).transient_local().reliable());  // legs+waist hold reference

    if (!none_mode_) {   // none: no action servers, no command timers
      makeController("left_arm_controller", kFirstArmMotor, 7);
      makeController("right_arm_controller", kFirstArmMotor + 7, 7);
      if (hands_enabled_) {
        makeController("left_hand_controller", kLeftHand, kNumHandMotors);
        makeController("right_hand_controller", kRightHand, kNumHandMotors);
      }
      diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics", 10);
      diag_timer_ = create_wall_timer(20ms, [this] { diagnosticsTick(); });
      if (require_heartbeat_) {
        heartbeat_sub_ = create_subscription<std_msgs::msg::Empty>("~/heartbeat", rclcpp::QoS(1).best_effort(),
            [this](std_msgs::msg::Empty::SharedPtr) { last_heartbeat_ = std::chrono::steady_clock::now(); heartbeat_seen_ = true; });
        RCLCPP_INFO(get_logger(), "link watchdog: ~/engage needs ~/heartbeat; none for %.1f s while ACTIVE holds the arms until it returns and ~/engage is called", heartbeat_timeout_);
      } else if (managed_) {
        RCLCPP_WARN(get_logger(), "link watchdog is OFF (require_heartbeat false)");
      }
      if (managed_) {
        using Trigger = std_srvs::srv::Trigger;
        engage_srv_ = create_service<Trigger>("~/engage", [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> r) { r->success = engage(r->message); });
        release_srv_ = create_service<Trigger>("~/release", [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> r) { release(); r->success = !stopped_; r->message = std::string("state ") + stateName(state_) + (stopped_ ? ": remote e-stop, already damped, nothing to release" : ""); });
      }
      control_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / control_rate), [this] { controlTick(); });
      if (hands_enabled_) hand_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hand_rate), [this] { handTick(); });
    }
    js_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / js_rate), [this] { jointStateTick(); });

    // runtime parameter whitelist (every mode, also through zenoh set_parameters): everything else is rejected and logged. Registered after all declarations.
    pre_param_cb_ = add_pre_set_parameters_callback([this](std::vector<rclcpp::Parameter> &ps) {
      // rclcpp refuses these itself, before onSetParameters: log them here
      for (const auto &p : ps) {
        const std::string &name = p.get_name();
        const char *why = nullptr;
        if (!has_parameter(name)) why = "not a parameter of this node";
        else if (describe_parameter(name).read_only) why = "read-only";
        else if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) why = "parameters cannot be deleted";
        else if (p.get_type() != get_parameter(name).get_type()) why = "wrong type (a double is written 1.0, not 1)";
        if (why) RCLCPP_WARN(get_logger(), "parameter change REJECTED: %s: %s", name.c_str(), why);
      }
    });
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &ps) { return onSetParameters(ps); });

    logStartup(output_mode);
    guard_start_ = now();
    if (none_mode_) {
      RCLCPP_INFO(get_logger(), "output_mode none: observer only, no command publishers, no action servers; foreign publishers on %s will be listed after %.1f s (information only)", "/lowcmd, /arm_sdk, /dex3/*/cmd", guard_startup_wait_);
      guard_timer_ = create_wall_timer(std::chrono::duration<double>(0.1), [this] { guardTick(); });
    } else {
      watchCommandTopics();
      RCLCPP_INFO(get_logger(), "%s: listening %.1f s before creating the command publishers", arm_sdk_ ? "arm_sdk guard (message flow)" : "single-publisher guard", guard_startup_wait_);
      if (real_lowcmd_) RCLCPP_INFO(get_logger(), "lowcmd REAL profile%s: legs/waist hold + arms, max %.2f rad/s, damping kd arms %.1f / legs+waist %.1f for %.1f s on release/fault, tracking abort %.2f rad / %.2f s (0 = off), hands %s, waiting for ~/engage",
                                    dry_run_ ? " (DRY RUN: /lowcmd is never published)" : "", max_vel_, arm_damping_kd_, damping_kd_, damping_time_, tracking_limit_, tracking_time_, hands_enabled_ ? "ENABLED" : "disabled");
      if (real_lowcmd_) RCLCPP_INFO(get_logger(), "startup needs %.1f s without any foreign /lowcmd message (after 1 s for discovery)", lowcmd_silence_);
      else if (!arm_sdk_ && !guard_enabled_) RCLCPP_WARN(get_logger(), "single_publisher_guard is OFF: only live foreign /lowcmd traffic is still refused");
      guard_timer_ = create_wall_timer(50ms, [this] { guardTick(); });
    }
  }

  // Called from main for every SIGINT/SIGTERM/SIGHUP. Returns true when the process may exit.
  bool shutdownStep(int signals) {
    if (stopped_) return !stopWindowOpen();   // finish the damping messages, then exit: no return move, nothing else
    if (!managed_ || state_ == ArmState::IDLE || state_ == ArmState::WAIT_STATE) return true;
    if (signals == 1 && !release_requested_) { release_requested_ = true; RCLCPP_WARN(get_logger(), "signal: releasing (send it again to ramp out at once)"); release(); }
    if (signals >= 2 && !quick_requested_) { quick_requested_ = true; rampOutNow(2.0, "second signal"); }
    return false;
  }

  int exitCode() const { return exit_code_; }
  bool tripDone() const { return trip_exit_ && state_ == ArmState::IDLE; }   // guard trip: exit after the damping phase

 private:
  // ---------------------------------------------------------------- setup
  void loadLimits(const std::string &xml) {
    urdf::Model model;
    if (!model.initString(xml)) throw std::runtime_error("cannot parse robot_description");
    for (int i = 0; i < kNumJoints; ++i) {
      auto j = model.getJoint(jointName(i));
      if (!j || !j->limits) throw std::runtime_error("no URDF joint/limits for " + jointName(i));
      lo_[i] = j->limits->lower;
      hi_[i] = j->limits->upper;
      eff_[i] = j->limits->effort;
    }
  }

  void makeController(const std::string &name, int first, int count) {
    auto c = std::make_shared<Controller>();
    c->name = name;
    for (int i = 0; i < count; ++i) c->allowed.insert(first + i);
    c->server = rclcpp_action::create_server<FJT>(
        this, name + "/follow_joint_trajectory",
        [this, c](const rclcpp_action::GoalUUID &, std::shared_ptr<const FJT::Goal> g) { return onGoal(*c, *g); },
        [](std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this, c](std::shared_ptr<GoalHandle> gh) { onAccepted(*c, gh); });
    controllers_.push_back(c);
  }

  void logStartup(const std::string &mode) {
    RCLCPP_INFO(get_logger(), "g1_arm_bridge up: output_mode=%s hand_state_source=%s (wall time)", mode.c_str(), hand_state_source_.c_str());
    RCLCPP_INFO(get_logger(), "body gains (kp/kd): hip %.0f/%.1f, knee %.0f/%.1f, ankle %.0f/%.1f, waist yaw %.0f/%.1f, waist roll/pitch %.0f/%.1f, arms %.0f/%.1f (profile defaults from %s); mode_pr=PR, CRC enabled",
                kp_[0], kd_[0], kp_[3], kd_[3], kp_[4], kd_[4], kp_[12], kd_[12], kp_[13], kd_[13], kp_[15], kd_[15],
                real_lowcmd_ ? "unitree_sdk2 g1_ankle_swing_example" : "unitree_ros2 g1_low_level_example");
    RCLCPP_INFO(get_logger(), "hands: kp %.2f kd %.2f, mode byte = id | (1<<4) enable, no CRC; Dex3 motor map (same for both hands):", hand_kp_, hand_kd_);
    for (const char *side : {"left", "right"})
      for (int k = 0; k < kNumHandMotors; ++k)
        RCLCPP_INFO(get_logger(), "  %-30s -> /dex3/%s/cmd motor_cmd[%d] (mode 0x%02X), state %s motor_state[%d]",
                    handJointName(side, k).c_str(), side, k, dex3Mode(k), hand_state_topic_[side[0] == 'l' ? 0 : 1].c_str(), k);
    RCLCPP_INFO(get_logger(), "gravity compensation: %s (scale %.2f, waist %s, tau clamp +-0.5*URDF effort, legs tau = 0); pinocchio model mass %.2f kg (%s), fixed base at pelvis",
                gravity_comp_ ? "ON" : "OFF", gravity_comp_scale_, gravity_comp_waist_ ? "included" : "excluded", gc_->totalMass(),
                gravity_model_is_robot_ ? "same URDF as MoveIt" : "separate gravity_model_description");
    RCLCPP_INFO(get_logger(), "goal tolerance default %.3f rad, start tolerance %.2f rad", default_goal_tol_, start_tol_);
    if (arm_sdk_)
      RCLCPP_INFO(get_logger(), "arm_sdk: topic %s%s, motors 12-28 kp %.0f kd %.1f, weight in motor_cmd[29].q, max %.2f rad/s (step %.4f rad), hands %s, lowstate timeout %.0f ms, waiting for ~/engage%s",
                  armSdkTopic(), dry_run_ ? " (DRY RUN: /arm_sdk is never published)" : "", kp_[15], kd_[15], max_vel_, max_step_, hands_enabled_ ? "ENABLED" : "disabled", lowstate_timeout_ * 1e3, auto_engage_ ? " (auto_engage on)" : "");
    RCLCPP_INFO(get_logger(), "waiting for the first /lowstate before publishing anything");
  }

  // ---------------------------------------------------------------- inputs
  // Remote key layout: unitree_sdk2 example/g1/low_level/gamepad.hpp l.35-38 (head[2], then the 16-bit button field) and l.14-29 (bit order):
  // byte 2 bit 5 = L2, byte 3 bit 1 = B. An all-zero or interrupted stream never counts.
  void checkRemote(const unitree_hg::msg::LowState &m) {
    const auto &r = m.wireless_remote;
    if (have_state_ && (now() - last_lowstate_).seconds() > lowstate_timeout_) estop_samples_ = 0;   // stale gap: start over
    remote_seen_ = std::any_of(r.begin(), r.end(), [](uint8_t b) { return b != 0; });
    estop_samples_ = (r[2] & 0x20) && (r[3] & 0x02) ? estop_samples_ + 1 : 0;
    if (estop_samples_ >= 2 && !stopped_ && !none_mode_) remoteStop();
  }
  void remoteStop() {
    stopped_ = true;
    stop_time_ = std::chrono::steady_clock::now();
    // arm_sdk on a robot we are not commanding: publish nothing (the onboard controller handles L2+B there)
    stop_publishes_ = !arm_sdk_ || (state_ != ArmState::IDLE && state_ != ArmState::WAIT_STATE);
    abortGoals("remote e-stop (L2+B)");
    weight_ = 0.0;
    setState(ArmState::STOPPED);
    publishStopDamping();
    RCLCPP_FATAL(get_logger(), "REMOTE E-STOP (L2+B): %s. STOPPED is latched: nothing else is published; restart the bridge to continue.",
                 stop_publishes_ && activated_ ? "DAMPING all commanded motors" : "nothing was being commanded");
  }
  void publishStopDamping() {
    if (!stop_publishes_ || !activated_ || guard_tripped_) return;
    BodyCommand cmd;
    cmd.mode_machine = mode_machine_;
    for (int i = 0; i < kNumBody; ++i) {
      cmd.q[i] = q_[i];
      cmd.kd[i] = isBodyArm(i) ? arm_damping_kd_ : damping_kd_;
    }
    if (arm_sdk_) sdk_out_->publish(cmd, 1.0);
    else out_->publish(cmd);
    if (hands_enabled_) {   // the Dex3 motors too: kp 0, tau 0, kd as in normal operation (the hand motors have no separate damping gain)
      for (int side = 0; side < 2; ++side) {
        if (!hand_pub_[side] || !hand_state_seen_[side]) continue;
        const int base = side == 0 ? kLeftHand : kRightHand;
        unitree_hg::msg::HandCmd m;
        m.motor_cmd.resize(kNumHandMotors);
        for (int k = 0; k < kNumHandMotors; ++k) {
          auto &mc = m.motor_cmd[k];
          mc.mode = dex3Mode(k);
          mc.q = static_cast<float>(q_[base + k]);
          mc.dq = 0.0f; mc.tau = 0.0f; mc.kp = 0.0f; mc.kd = static_cast<float>(hand_kd_);
        }
        hand_pub_[side]->publish(m);
      }
    }
  }
  bool stopWindowOpen() const { return std::chrono::duration<double>(std::chrono::steady_clock::now() - stop_time_).count() < damping_time_; }

  void onLowState(const unitree_hg::msg::LowState &m) {
    checkRemote(m);   // before the new stamp: it looks at the gap to the previous sample
    for (int i = 0; i < kNumBody; ++i) {
      q_[i] = m.motor_state[i].q;
      dq_[i] = m.motor_state[i].dq;
      tau_est_[i] = m.motor_state[i].tau_est;
    }
    for (int k = 0; k < 4; ++k) quat_[k] = m.imu_state.quaternion[k];
    mode_machine_ = m.mode_machine;
    last_lowstate_ = now();
    if (!have_state_) {
      have_state_ = true;
      for (int i = 0; i < kNumBody; ++i) hold_q_[i] = q_[i];  // legs + waist hold this
      for (int i = kFirstArmMotor; i < kNumBody; ++i) target_[i] = q_[i];
      last_tick_ = now();
      if (managed_ && !stopped_) state_ = ArmState::IDLE;
      RCLCPP_INFO(get_logger(), "first /lowstate received (mode_machine=%d): legs/waist hold captured, arms hold their current position", mode_machine_);
      sensor_msgs::msg::JointState hq;
      hq.header.stamp = now();
      for (int i = 0; i < kFirstArmMotor; ++i) { hq.name.push_back(jointName(i)); hq.position.push_back(hold_q_[i]); }
      hold_pub_->publish(hq);
      startupGravityCheck();
    }
  }

  void onHandState(int side, const unitree_hg::msg::HandState &m) {
    if (m.motor_state.size() < static_cast<size_t>(kNumHandMotors)) return;
    const int base = side == 0 ? kLeftHand : kRightHand;
    for (int k = 0; k < kNumHandMotors; ++k) {
      q_[base + k] = m.motor_state[k].q;
      dq_[base + k] = m.motor_state[k].dq;
      if (!hand_state_seen_[side]) target_[base + k] = q_[base + k];  // hold wherever the hand is
    }
    hand_state_seen_[side] = true;
  }

  // ---------------------------------------------------------------- action handling
  rclcpp_action::GoalResponse onGoal(Controller &c, const FJT::Goal &g) {
    const auto &jt = g.trajectory;
    if (stopped_) { RCLCPP_ERROR(get_logger(), "%s: goal rejected, STOPPED by the remote e-stop", c.name.c_str()); return rclcpp_action::GoalResponse::REJECT; }
    if (!have_state_ || !activated_ || guard_tripped_) { RCLCPP_ERROR(get_logger(), "%s: goal rejected, no /lowstate yet or publishers not active", c.name.c_str()); return rclcpp_action::GoalResponse::REJECT; }
    if (managed_ && state_ == ArmState::ACTIVE && !heartbeatFresh()) { RCLCPP_ERROR(get_logger(), "%s: goal rejected, operator heartbeat missing", c.name.c_str()); return rclcpp_action::GoalResponse::REJECT; }
    if (managed_ && state_ != ArmState::ACTIVE) { RCLCPP_ERROR(get_logger(), "%s: goal rejected, state %s (call ~/engage first)", c.name.c_str(), stateName(state_)); return rclcpp_action::GoalResponse::REJECT; }
    if (jt.points.empty()) { RCLCPP_ERROR(get_logger(), "%s: goal rejected, empty trajectory", c.name.c_str()); return rclcpp_action::GoalResponse::REJECT; }
    std::vector<int> idx;
    for (const auto &n : jt.joint_names) {
      auto it = name_to_idx_.find(n);
      if (it == name_to_idx_.end() || !c.allowed.count(it->second)) {
        RCLCPP_ERROR(get_logger(), "%s: goal rejected, joint '%s' does not belong to this controller", c.name.c_str(), n.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      idx.push_back(it->second);
    }
    double last_t = -1.0;
    for (const auto &p : jt.points) {
      const double t = rclcpp::Duration(p.time_from_start).seconds();
      if (p.positions.size() != idx.size() || t < last_t) {
        RCLCPP_ERROR(get_logger(), "%s: goal rejected, malformed trajectory (sizes / time order)", c.name.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      last_t = t;
    }
    for (size_t k = 0; k < idx.size(); ++k) {
      const double qs = isHandIdx(idx[k]) ? std::clamp(q_[idx[k]], lo_[idx[k]], hi_[idx[k]]) : q_[idx[k]];   // hands: /joint_states (and so the plan) is clamped to the URDF limits
      const double d = std::fabs(jt.points.front().positions[k] - qs);
      if (d > start_tol_) {
        RCLCPP_ERROR(get_logger(), "%s: goal rejected, first point of '%s' differs from the current state by %.3f rad (> %.2f)",
                     c.name.c_str(), jt.joint_names[k].c_str(), d, start_tol_);
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void onAccepted(Controller &c, std::shared_ptr<GoalHandle> gh) {
    if (managed_ && state_ != ArmState::ACTIVE) {   // released between accept and execute
      auto r = std::make_shared<FJT::Result>(); r->error_code = FJT::Result::INVALID_GOAL; r->error_string = "bridge no longer engaged"; gh->abort(r); return;
    }
    c.traj_t = 0.0;
    ++traj_id_;
    if (c.goal) finish(c, FJT::Result::INVALID_GOAL, "preempted by a new goal", false);
    const auto &g = *gh->get_goal();
    const auto &jt = g.trajectory;
    c.goal_idx.clear();
    for (const auto &n : jt.joint_names) c.goal_idx.push_back(name_to_idx_.at(n));
    c.traj.clear();
    for (const auto &p : jt.points) {
      TrajPoint tp;
      tp.t = rclcpp::Duration(p.time_from_start).seconds();
      tp.q = p.positions;
      tp.v = p.velocities;
      c.traj.add(std::move(tp));
    }
    c.final_q = c.traj.finalPosition();
    for (size_t k = 0; k < c.final_q.size(); ++k) c.final_q[k] = std::clamp(c.final_q[k], lo_[c.goal_idx[k]], hi_[c.goal_idx[k]]);
    c.tol.assign(c.goal_idx.size(), default_goal_tol_);
    c.path_tol.assign(c.goal_idx.size(), 0.0);
    for (const auto &t : g.goal_tolerance)
      for (size_t k = 0; k < jt.joint_names.size(); ++k)
        if (t.name == jt.joint_names[k] && t.position > 0.0) c.tol[k] = t.position;
    for (const auto &t : g.path_tolerance)
      for (size_t k = 0; k < jt.joint_names.size(); ++k)
        if (t.name == jt.joint_names[k] && t.position > 0.0) c.path_tol[k] = t.position;
    const double gtt = rclcpp::Duration(g.goal_time_tolerance).seconds();
    c.goal_time_tol = gtt > 0.0 ? gtt : default_goal_time_tol_;
    c.goal = gh;
    c.start = now();
    c.finishing = false;
    c.max_err = 0.0;
    RCLCPP_INFO(get_logger(), "%s: executing %zu points over %.2f s", c.name.c_str(), jt.points.size(), c.traj.duration());
  }

  void finish(Controller &c, int code, const std::string &msg, bool canceled) {
    auto res = std::make_shared<FJT::Result>();
    res->error_code = code;
    res->error_string = msg;
    if (canceled) c.goal->canceled(res);
    else if (code == FJT::Result::SUCCESSFUL) c.goal->succeed(res);
    else c.goal->abort(res);
    std_msgs::msg::Float64 e; e.data = c.max_err; last_goal_err_pub_->publish(e);
    RCLCPP_INFO(get_logger(), "%s: %s (max tracking error %.4f rad)", c.name.c_str(), msg.c_str(), c.max_err);
    c.goal.reset();
  }

  void updateController(Controller &c, const rclcpp::Time &t_now, double dt) {
    if (!c.goal) return;
    if (c.goal->is_canceling()) {  // hold wherever the targets are now
      for (int i : c.goal_idx) target_dq_[i] = 0.0;
      finish(c, FJT::Result::SUCCESSFUL, "goal canceled", true);
      return;
    }
    double t = (t_now - c.start).seconds();
    // what the velocity cap measures against: the arm's commanded position; a hand joint has no cmd_ entry, its last commanded target (clamped
    // to the URDF limits, like the samples) takes that place
    auto ref = [this](int i) { return isHandIdx(i) ? std::clamp(target_[i], lo_[i], hi_[i]) : cmd_[i]; };
    if (managed_) {   // advance the trajectory clock only as fast as the velocity cap allows: the path is kept, only slowed
      double ds = std::min(dt, control_period_);
      const double step = std::min(max_vel_ * ds, max_step_);
      // shrink ds until this cycle's move fits: proportionally first, then geometrically. Near the end of a path the sample is clamped to the
      // last point, so a few proportional tries can all overshoot and the clock would stop for good.
      constexpr int kTries = 24;
      for (int it = 0; it < kTries; ++it) {
        c.traj.sample(c.traj_t + ds, qs_, dqs_);
        double d = 0.0;
        for (size_t k = 0; k < c.goal_idx.size(); ++k) d = std::max(d, std::fabs(std::clamp(qs_[k], lo_[c.goal_idx[k]], hi_[c.goal_idx[k]]) - ref(c.goal_idx[k])));
        if (d <= step * 1.02) break;   // tolerance: a rounding excess must not freeze the clock (the per-joint limiter below still caps)
        ds = it == kTries - 1 ? 0.0 : (it == 0 ? ds * step / d : 0.7 * ds);   // 0: the command lags by more than a step, let it catch up
      }
      c.traj_t += ds;
      t = c.traj_t;
    }
    c.traj.sample(t, qs_, dqs_);
    bool done_traj = t >= c.traj.duration();
    if (managed_ && done_traj)
      for (size_t k = 0; k < c.goal_idx.size(); ++k) done_traj = done_traj && std::fabs(c.final_q[k] - ref(c.goal_idx[k])) < 1e-3;
    for (size_t k = 0; k < c.goal_idx.size(); ++k) {
      const int i = c.goal_idx[k];
      const double tq = std::clamp(qs_[k], lo_[i], hi_[i]);
      target_[i] = tq;
      target_dq_[i] = done_traj ? 0.0 : dqs_[k];
      const double err = std::fabs(tq - q_[i]);   // hand joints in command_echo mode: q_ == commanded target -> 0
      if (isHandIdx(i) && hand_state_source_ == "command_echo") q_[i] = tq;
      c.max_err = std::max(c.max_err, err);
      if (!done_traj && c.path_tol[k] > 0.0 && err > c.path_tol[k]) {
        for (int j : c.goal_idx) target_dq_[j] = 0.0;
        finish(c, FJT::Result::PATH_TOLERANCE_VIOLATED, "path tolerance violated on " + jointName(i), false);
        return;
      }
    }
    if (!done_traj) return;
    if (!c.finishing) { c.finishing = true; c.finish_start = t_now; }
    bool ok = true;
    for (size_t k = 0; k < c.goal_idx.size(); ++k)   // dry run: the robot does not move, judge the command instead of the measurement
      ok = ok && std::fabs((dry_run_ ? cmd_[c.goal_idx[k]] : q_[c.goal_idx[k]]) - c.final_q[k]) <= c.tol[k];
    if (ok) finish(c, FJT::Result::SUCCESSFUL, "goal succeeded", false);
    else if ((t_now - c.finish_start).seconds() > c.goal_time_tol)
      finish(c, FJT::Result::GOAL_TOLERANCE_VIOLATED, "goal tolerance violated (did not settle in time)", false);
  }

  static bool isHandIdx(int i) { return i >= kNumBody; }

  // ---------------------------------------------------------------- single-publisher guard
  const char *armSdkTopic() const { return dry_run_ ? "/arm_sdk_dryrun" : "/arm_sdk"; }
  const char *lowCmdTopic() const { return dry_run_ && real_lowcmd_ ? "/lowcmd_dryrun" : "/lowcmd"; }

  void activatePublishers() {
    if (arm_sdk_) sdk_out_ = std::make_unique<ArmSdkOutput>(*this, armSdkTopic());
    else if (real_lowcmd_) { auto o = std::make_unique<LowCmdOutput>(*this, lowCmdTopic()); lc_out_ = o.get(); out_ = std::move(o); }
    else out_ = makeOutput(output_mode_, *this);
    if (hands_enabled_) {
      const std::string suffix = dry_run_ ? "_dryrun" : "";
      hand_pub_[0] = create_publisher<unitree_hg::msg::HandCmd>("/dex3/left/cmd" + suffix, 10);
      hand_pub_[1] = create_publisher<unitree_hg::msg::HandCmd>("/dex3/right/cmd" + suffix, 10);
    }
    activated_ = true;
    RCLCPP_INFO(get_logger(), "command publisher on %s created%s", arm_sdk_ ? armSdkTopic() : lowCmdTopic(), hands_enabled_ ? " (+ Dex3 hands)" : " (no Dex3 publishers)");
  }

  // ---------------------------------------------------------------- command-topic watch (message flow)
  template <class Msg>
  void watch(const std::string &topic) {
    rclcpp::SubscriptionOptions opt;
    opt.ignore_local_publications = true;   // own samples never enter the depth-1 queue (and cannot push a foreign one out)
    watch_subs_.push_back(create_subscription<Msg>(
        topic, rclcpp::QoS(1).best_effort(),
        [this, topic](std::shared_ptr<const Msg>, const rclcpp::MessageInfo &info) { onCommandMessage(topic, info.get_rmw_message_info().publisher_gid); }, opt));
  }
  void watchCommandTopics() {
    watch<unitree_hg::msg::LowCmd>(arm_sdk_ ? "/arm_sdk" : "/lowcmd");
    if (arm_sdk_ && hands_enabled_) { watch<unitree_hg::msg::HandCmd>("/dex3/left/cmd"); watch<unitree_hg::msg::HandCmd>("/dex3/right/cmd"); }
  }
  bool ownGid(const rmw_gid_t &gid) {
    auto same = [&gid](const rmw_gid_t &mine) { return std::memcmp(mine.data, gid.data, RMW_GID_STORAGE_SIZE) == 0; };
    if (sdk_out_ && same(sdk_out_->gid())) return true;
    if (lc_out_ && same(lc_out_->gid())) return true;
    for (const auto &h : hand_pub_) if (h && same(h->get_gid())) return true;
    return false;
  }
  void onCommandMessage(const std::string &topic, const rmw_gid_t &gid) {
    if (ownGid(gid)) return;
    last_foreign_ = now();
    ++foreign_msgs_;
    foreign_topic_ = topic;
    if (!activated_) return;   // the startup check reports it
    if (arm_sdk_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "GUARD: foreign command messages on %s", topic.c_str());
      fault("foreign messages on " + topic);
    } else if (real_lowcmd_ && !dry_run_) {
      trip("foreign messages on " + topic);
    }
  }
  // real lowcmd: another command source appeared. Damp (if engaged) and then exit with code 2.
  void trip(const std::string &why) {
    if (trip_exit_) return;
    RCLCPP_FATAL(get_logger(), "GUARD TRIP: %s: damping, then exit", why.c_str());
    trip_exit_ = true;
    exit_code_ = 2;
    rampOutNow(0.0, why);
  }
  bool foreignRecently() { return foreign_msgs_ > 0 && (now() - last_foreign_).seconds() < 1.0; }

  // guarded topics per output mode: lowcmd -> /lowcmd + /dex3/*/cmd; arm_sdk -> /arm_sdk + /dex3/*/cmd (the onboard controller publishes /lowcmd,
  // so it is not checked); none -> nothing (informational listing only)
  std::vector<std::string> guardTopics() const {
    if (none_mode_) return {};
    if (real_lowcmd_ && !hands_enabled_) return {"/lowcmd"};
    return {output_mode_ == "arm_sdk" ? "/arm_sdk" : "/lowcmd", "/dex3/left/cmd", "/dex3/right/cmd"};
  }
  std::string guardTopicsText() const { std::string t; for (const auto &x : guardTopics()) t += (t.empty() ? "" : ", ") + x; return t; }

  // Publishers on the guarded topics that are not ours. rmw_cyclonedds reports endpoint GIDs that differ from rclcpp's publisher GID, so
  // ownership is decided by count: once our publishers exist, exactly one endpoint per topic with our own node name and namespace is
  // ours; everything else (including a second instance of this node, which has the same name) is foreign.
  std::vector<std::string> otherPublishers() {
    std::vector<std::string> others;
    const int own_per_topic = activated_ ? 1 : 0;
    const std::string my_name = get_name(), my_ns = get_namespace();
    for (const auto &topic : guardTopics()) {
      int own_left = own_per_topic;
      for (const auto &info : get_publishers_info_by_topic(topic)) {
        if (own_left > 0 && info.node_name() == my_name && info.node_namespace() == my_ns) { --own_left; continue; }
        others.push_back(std::string(topic) + " <- node '" + info.node_namespace() + (info.node_namespace() == "/" ? "" : "/") + info.node_name() + "' (type " + info.topic_type() + ")");
      }
    }
    return others;
  }

  void guardFatal(const std::vector<std::string> &others, const char *what) {
    RCLCPP_FATAL(get_logger(), "SINGLE-PUBLISHER GUARD: %s. Another publisher is active on the command topics; two command publishers are dangerous. Exiting without publishing.", what);
    for (const auto &o : others) RCLCPP_FATAL(get_logger(), "  other publisher: %s", o.c_str());
    guard_tripped_ = true;   // stops controlTick/handTick immediately
    exit_code_ = 2;
    rclcpp::shutdown();
  }

  void guardTick() {
    if (guard_tripped_) return;
    const auto t_now = now();
    if (none_mode_) {   // information only, once
      if ((t_now - guard_start_).seconds() < guard_startup_wait_) return;
      for (const char *topic : {"/lowcmd", "/arm_sdk", "/dex3/left/cmd", "/dex3/right/cmd"}) {
        const auto infos = get_publishers_info_by_topic(topic);
        std::string names;
        for (const auto &i : infos) names += (names.empty() ? "" : ", ") + i.node_name();
        RCLCPP_INFO(get_logger(), "foreign publishers on %s: %zu%s%s", topic, infos.size(), names.empty() ? "" : "  (nodes: ", names.empty() ? "" : (names + ")").c_str());
      }
      RCLCPP_INFO(get_logger(), "this node itself creates no command publishers (output_mode none)");
      guard_timer_->cancel();
      return;
    }
    if (!activated_) {
      if ((t_now - guard_start_).seconds() < guard_startup_wait_) return;
      if (real_lowcmd_) {
        if (!have_state_ || mode_machine_ == 0) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for /lowstate with a known mode_machine before creating any publisher");
          return;
        }
        if (foreign_msgs_ > 0) {
          if (!dry_run_) { guardFatal({"/lowcmd: " + std::to_string(foreign_msgs_) + " foreign messages received"}, "/lowcmd is not silent (the onboard controller or another source is writing): enter debug mode first"); return; }
          RCLCPP_WARN(get_logger(), "DRY RUN override: starting although /lowcmd carries %lu foreign messages; LIVE mode WOULD REFUSE", foreign_msgs_);
        } else {
          // silence is only meaningful once discovery has had time to match a writer: 1 s + the silent window
          if ((t_now - guard_start_).seconds() < guard_startup_wait_ + lowcmd_silence_) return;
          RCLCPP_INFO(get_logger(), "startup check passed: /lowcmd silent for >= %.1f s (%zu idle publisher endpoint(s)), mode_machine %d", lowcmd_silence_, count_publishers("/lowcmd"), mode_machine_);
        }
        activatePublishers();
        last_guard_check_ = t_now;
        return;
      }
      if (foreign_msgs_ > 0) {   // unconditional, also with single_publisher_guard off
        guardFatal({foreign_topic_ + ": " + std::to_string(foreign_msgs_) + " foreign messages received"}, "live command traffic at startup");
        return;
      }
      if (!arm_sdk_) {
        const auto others = guard_enabled_ ? otherPublishers() : std::vector<std::string>{};
        if (!others.empty()) { guardFatal(others, "other publisher(s) already present at startup"); return; }
        watch_subs_.clear();   // lowcmd: from here on the endpoint count is checked
      }
      activatePublishers();
      last_guard_check_ = t_now;
      return;
    }
    if ((t_now - last_guard_check_).seconds() < guard_period_) return;
    last_guard_check_ = t_now;
    if (arm_sdk_) {   // an idle foreign endpoint is tolerated (the real robot has one); messages are handled in onCommandMessage
      const size_t own = dry_run_ ? 0 : 1, n = count_publishers("/arm_sdk");
      if (n > own) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%zu foreign publisher endpoint(s) on /arm_sdk, silent so far (%lu messages): continuing", n - own, foreign_msgs_);
      return;
    }
    if (real_lowcmd_) return;   // message flow only: a foreign message trips in onCommandMessage
    if (!guard_enabled_) return;
    const auto others = otherPublishers();
    if (!others.empty()) guardFatal(others, "a second publisher appeared while running");
  }

  // ---------------------------------------------------------------- arm_sdk state machine
  void setState(ArmState s) {
    RCLCPP_INFO(get_logger(), "arm_sdk state %s -> %s (weight %.3f)", stateName(state_), stateName(s), weight_);
    state_ = s;
    state_since_ = now();
  }
  void abortGoals(const std::string &why) {
    for (auto &c : controllers_)
      if (c->goal) finish(*c, FJT::Result::INVALID_GOAL, "aborted: " + why, false);
    for (auto &v : target_dq_) v = 0.0;
  }
  double heartbeatAge() const { return heartbeat_seen_ ? std::chrono::duration<double>(std::chrono::steady_clock::now() - last_heartbeat_).count() : -1.0; }
  bool heartbeatFresh() const { return !require_heartbeat_ || (heartbeat_seen_ && heartbeatAge() <= heartbeat_timeout_); }
  // Only joints that were moving go to the measured pose. Everything else keeps its command: re-targeting a still arm (or the legs and waist)
  // to its measured pose, which includes the sag under load, would move it by that sag again.
  void linkLost() {
    RCLCPP_ERROR(get_logger(), "LINK LOST: no operator heartbeat for %.2f s: trajectory aborted, its joints hold the measured pose, goals rejected", heartbeatAge());
    for (int i = kFirstArmMotor; i < kNumBody; ++i) target_[i] = cmd_[i];
    for (const auto &c : controllers_)
      if (c->goal)
        for (int i : c->goal_idx)
          if (isBodyArm(i)) target_[i] = std::clamp(q_[i], lo_[i], hi_[i]);
    abortGoals("operator heartbeat lost");
    setState(ArmState::LINK_LOST);
  }
  bool holding() const { return state_ == ArmState::LINK_LOST || state_ == ArmState::TRACKING_ABORT; }
  // Obstruction / runaway check: an arm joint further than tracking_limit_ from its command for tracking_time_. Not in dry run (nothing follows).
  bool trackingExceeded(double dt, int &joint) {
    joint = -1;
    const bool watch = tracking_limit_ > 0.0 && !dry_run_ && (state_ == ArmState::ACTIVE || state_ == ArmState::RETURNING);
    for (int i = kFirstArmMotor; i < kNumBody; ++i) {
      over_[i] = watch && std::fabs(cmd_[i] - q_[i]) > tracking_limit_ ? over_[i] + dt : 0.0;
      if (over_[i] >= tracking_time_ && joint < 0) joint = i;
    }
    return joint >= 0;
  }
  void trackingAbort(int joint) {
    const double err = cmd_[joint] - q_[joint];
    RCLCPP_ERROR(get_logger(), "TRACKING ABORT: %s is %.3f rad from its command (limit %.2f for %.2f s): trajectory aborted, holding the measured pose, goals rejected. Check the arm, then ~/engage or ~/release",
                 kBodyNames[joint], err, tracking_limit_, tracking_time_);
    for (int i = kFirstArmMotor; i < kNumBody; ++i) target_[i] = cmd_[i];
    for (const auto &c : controllers_)
      if (c->goal)
        for (int i : c->goal_idx)
          if (isBodyArm(i)) target_[i] = std::clamp(q_[i], lo_[i], hi_[i]);
    const int first = joint < kFirstArmMotor + 7 ? kFirstArmMotor : kFirstArmMotor + 7;   // the whole arm of the joint that tripped
    for (int i = first; i < first + 7; ++i) target_[i] = std::clamp(q_[i], lo_[i], hi_[i]);
    abortGoals("tracking error on " + std::string(kBodyNames[joint]));
    setState(ArmState::TRACKING_ABORT);
  }
  bool engage(std::string &msg) {
    const bool resume = holding();
    if (stopped_) msg = "STOPPED by the remote e-stop: restart the bridge";
    else if (!activated_ || (state_ != ArmState::IDLE && !resume)) msg = std::string("not ready: state ") + stateName(state_) + (activated_ ? "" : ", publisher not created yet");
    else if ((now() - last_lowstate_).seconds() > lowstate_timeout_) msg = "/lowstate is stale";
    else if (foreignRecently() && !(real_lowcmd_ && dry_run_)) msg = "foreign command messages on " + foreign_topic_;
    else if (trip_exit_) msg = "guard tripped";
    else if (!heartbeatFresh()) msg = "no operator heartbeat on ~/heartbeat";
    else if (resume) {   // gains are already full and the engage pose is kept for ~/release
      release_requested_ = quick_requested_ = false;
      setState(ArmState::ACTIVE);
      msg = "re-engaged, holding the current command";
      return true;
    }
    else {
      for (int i = firstManaged(); i < kNumBody; ++i) engage_q_[i] = target_[i] = cmd_[i] = std::clamp(q_[i], lo_[i], hi_[i]);
      weight_ = 0.0;
      release_requested_ = quick_requested_ = false;
      last_tick_ = now();
      setState(ArmState::RAMP_IN);
      msg = "ramping in over 3 s";
      return true;
    }
    RCLCPP_WARN(get_logger(), "engage refused: %s", msg.c_str());
    return false;
  }
  int firstManaged() const { return arm_sdk_ ? kFirstArmSdkMotor : 0; }
  void startRampOut(double seconds) {
    if (real_lowcmd_) { weight_ = 0.0; setState(ArmState::DAMPING); return; }
    ramp_rate_ = std::max(weight_, 1e-3) / seconds;
    setState(ArmState::RAMP_OUT);
  }
  void rampOutNow(double seconds, const std::string &why) {
    if (stopped_ || state_ == ArmState::IDLE || state_ == ArmState::WAIT_STATE || state_ == ArmState::ZERO || state_ == ArmState::DAMPING) return;
    abortGoals(why);
    for (int i = firstManaged(); i < kNumBody; ++i) target_[i] = cmd_[i];   // hold
    if (real_lowcmd_) RCLCPP_WARN(get_logger(), "DAMPING now: %s", why.c_str());
    else RCLCPP_WARN(get_logger(), "ramping out in %.1f s, holding the current command: %s", seconds, why.c_str());
    startRampOut(seconds);
  }
  void fault(const std::string &why) {
    if (state_ == ArmState::RAMP_IN || state_ == ArmState::ACTIVE || state_ == ArmState::RETURNING || holding() || (real_lowcmd_ && state_ == ArmState::RAMP_OUT)) rampOutNow(3.0, why);
  }
  void release() {
    if (state_ == ArmState::RAMP_IN) { rampOutNow(2.0, "release during ramp-in"); return; }
    if ((state_ == ArmState::ACTIVE || state_ == ArmState::RETURNING || holding()) && (now() - last_lowstate_).seconds() > lowstate_timeout_) { fault("release with stale /lowstate: no return move"); return; }
    if (state_ != ArmState::ACTIVE && !holding()) return;
    abortGoals("release");
    startReturn();
  }
  // Return in phases (safe_return.hpp): each arm's path is collision-checked first (in a worker thread, so the command stream keeps running;
  // the current command is held meanwhile), and an arm whose path does not pass only rolls its shoulder out, or does not move at all.
  void startReturn() {
    for (int i = firstManaged(); i < kNumBody; ++i) target_[i] = cmd_[i];
    ReturnChecker::Input in;
    in.cmd = cmd_; in.engage = engage_q_; in.kp = kp_; in.q = q_; in.quat = quat_; in.return_roll = return_roll_;
    return_phase_ = 0;
    return_plan_ = std::async(std::launch::async, [this, in] { return return_checker_->plan(in); });
    RCLCPP_WARN(get_logger(), "return: checking the path of both arms");
    setState(ArmState::RETURNING);
  }
  // false while the check runs (and on the tick that sets the first phase's targets)
  bool returnPlanned() {
    if (!return_plan_.valid()) return true;
    if (return_plan_.wait_for(0s) != std::future_status::ready) return false;
    const auto r = return_plan_.get();
    for (int side = 0; side < 2; ++side) {
      const auto &a = r.arm[side];
      return_tier_[side] = a.tier;
      const char *arm = side == 0 ? "left" : "right";
      if (!a.needed) RCLCPP_WARN(get_logger(), "return: %s arm stays (already at the engage pose)", arm);
      else if (a.tier == ReturnTier::FULL) RCLCPP_WARN(get_logger(), "return: %s arm %s (path clearance >= %.1f cm)", arm, tierName(a.tier), a.worst * 100);
      else RCLCPP_ERROR(get_logger(), "return: %s arm %s: %s", arm, tierName(a.tier), a.blocked_by.c_str());
    }
    RCLCPP_WARN(get_logger(), "return: then kp ramps down over %.0f s and the arms sink on the damping kd", kReleaseRampSeconds);
    nextReturnPhase();
    return false;   // this tick's remaining distance was computed before the first phase had its targets
  }
  bool nextReturnPhase() {   // true: another phase was started
    if (return_phase_ >= kReturnPhases) return false;
    for (int side = 0; side < 2; ++side) returnPhaseTarget(return_phase_, side, return_tier_[side], engage_q_, return_roll_, target_);
    if (return_phase_ == 1)   // arm_sdk: waist with the second group
      for (int i = firstManaged(); i < kFirstArmMotor; ++i) target_[i] = engage_q_[i];
    ++return_phase_;
    return true;
  }

  void managedTick() {
    if (!have_state_ || !activated_ || guard_tripped_) return;
    const auto t_now = now();
    const double dt = std::clamp((t_now - last_tick_).seconds(), 0.0, 0.01);
    last_tick_ = t_now;
    if (state_ == ArmState::IDLE) {
      std::string msg;
      if (auto_engage_ && !auto_engaged_ && (now() - guard_start_).seconds() > guard_startup_wait_ + 0.5) auto_engaged_ = engage(msg);
      return;   // nothing is published while released
    }
    if ((t_now - last_lowstate_).seconds() > lowstate_timeout_) fault("/lowstate stale");
    if (int joint; trackingExceeded(dt, joint)) trackingAbort(joint);
    switch (state_) {
      case ArmState::RAMP_IN:
        weight_ = std::min(1.0, weight_ + dt / 3.0);
        if (weight_ >= 1.0) setState(ArmState::ACTIVE);
        break;
      case ArmState::ACTIVE:
        if (!heartbeatFresh()) linkLost();
        else for (auto &c : controllers_) updateController(*c, t_now, dt);
        break;
      case ArmState::LINK_LOST:
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "LINK LOST: holding. %s", heartbeatFresh() ? "Heartbeat is back: call ~/engage to continue, or ~/release"
                              : "No operator heartbeat. Local stop: docker/release_bridge.sh");
        break;
      case ArmState::TRACKING_ABORT:
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "TRACKING ABORT: holding. Check the arm, then ~/engage to continue, or ~/release");
        break;
      case ArmState::RAMP_OUT:
        weight_ = std::max(0.0, weight_ - ramp_rate_ * dt);
        if (weight_ <= 0.0) setState(real_lowcmd_ ? ArmState::DAMPING : ArmState::ZERO);
        break;
      default:
        break;
    }
    // safety layer on the command stream, independent of the planner: velocity cap, max step, URDF limits
    // per joint and per cycle: never more than max_vel_ x the NOMINAL period (a late cycle does not buy a bigger step)
    const double step = std::min(max_vel_ * std::min(dt, control_period_), max_step_);
    double remaining = 0.0;
    for (int i = firstManaged(); i < kNumBody; ++i) {
      const double goal = std::clamp(target_[i], lo_[i], hi_[i]);
      const double d = std::clamp(goal - cmd_[i], -step, step);
      cmd_[i] += d;
      max_cmd_step_ = std::max(max_cmd_step_, std::fabs(d));
      remaining = std::max(remaining, std::fabs(goal - cmd_[i]));
    }
    if (state_ == ArmState::RETURNING && returnPlanned() && remaining < 1e-4 && !nextReturnPhase()) {
      if (real_lowcmd_) { ramp_rate_ = std::max(weight_, 1e-3) / kReleaseRampSeconds; setState(ArmState::RAMP_OUT); }   // planned release only; faults damp at once
      else startRampOut(2.0);
    }
    const double gstep = gravity_ramp_rate_ * dt;
    gravity_comp_scale_ += std::clamp(gravity_scale_target_ - gravity_comp_scale_, -gstep, gstep);
    computeGravityTorque();
    BodyCommand cmd;
    if (arm_sdk_) {
      for (int i = kFirstArmSdkMotor; i < kNumBody; ++i) { cmd.q[i] = cmd_[i]; cmd.kp[i] = kp_[i]; cmd.kd[i] = kd_[i]; cmd.tau[i] = tau_ff_[i]; }
      sdk_out_->publish(cmd, weight_);
    } else {
      cmd.mode_machine = mode_machine_;   // must match /lowstate or the motors ignore the command
      const bool damp = state_ == ArmState::DAMPING;
      for (int i = 0; i < kNumBody; ++i) {
        cmd.q[i] = damp ? q_[i] : cmd_[i];
        cmd.kp[i] = damp ? 0.0 : weight_ * kp_[i];
        const double dk = isBodyArm(i) ? arm_damping_kd_ : damping_kd_;
        cmd.kd[i] = damp ? dk : dk + weight_ * (kd_[i] - dk);
        cmd.tau[i] = damp ? 0.0 : weight_ * tau_ff_[i];
      }
      out_->publish(cmd);
      for (int i = 0; i < kNumBody; ++i) applied_[i] = cmd.tau[i] + cmd.kp[i] * (cmd.q[i] - q_[i]) - cmd.kd[i] * dq_[i];
      // the last message stays in effect on the motors after we stop: it is the damping command
      if (damp && (t_now - state_since_).seconds() >= damping_time_) setState(ArmState::IDLE);
    }
    if (hand_state_source_ == "command_echo")
      for (int i = kNumBody; i < kNumJoints; ++i) q_[i] = target_[i];
    if (state_ == ArmState::ZERO && (t_now - state_since_).seconds() >= 0.5) { weight_ = 0.0; setState(ArmState::IDLE); }
  }

  void diagnosticsTick() {
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "g1_arm_bridge";
    auto kv = [&st](const std::string &k, const std::string &v) { diagnostic_msgs::msg::KeyValue p; p.key = k; p.value = v; st.values.push_back(p); };
    st.message = managed_ ? stateName(state_) : "lowcmd_sim";
    kv("state", st.message);
    kv("weight", std::to_string(weight_));
    kv("dry_run", dry_run_ ? "true" : "false");
    kv("trajectory_id", std::to_string(traj_id_));
    std::string active;
    for (const auto &c : controllers_) if (c->goal) active += (active.empty() ? "" : ",") + c->name;
    kv("active_controllers", active);
    kv("foreign_messages", std::to_string(foreign_msgs_));
    kv("heartbeat_age_s", std::to_string(heartbeatAge()));
    kv("remote_data", remote_seen_ ? "true" : "false");   // false: wireless_remote is all zeros, the e-stop cannot see the remote
    kv("gravity_comp_scale", std::to_string(gravity_comp_ ? gravity_comp_scale_ : 0.0));
    kv("lowstate_age_s", std::to_string(have_state_ ? (now() - last_lowstate_).seconds() : -1.0));
    kv("max_cmd_step_rad", std::to_string(max_cmd_step_));
    double worst = 0.0;
    for (int i = real_lowcmd_ ? 0 : kFirstArmSdkMotor; i < kNumBody; ++i) {
      const double ref = managed_ ? (state_ == ArmState::IDLE || state_ == ArmState::WAIT_STATE ? q_[i] : cmd_[i]) : (isBodyArm(i) ? target_[i] : hold_q_[i]);
      const double e = std::fabs(ref - q_[i]);
      worst = std::max(worst, e);
      kv("err/" + jointName(i), std::to_string(e));
    }
    kv("max_error_rad", std::to_string(worst));
    a.status.push_back(st);
    diag_pub_->publish(a);
  }

  // ---------------------------------------------------------------- gravity compensation
  // Runtime change of default_goal_tolerance (next goal) and gravity_comp_scale (managed modes): ramped over kGravityRampSeconds, refused while a trajectory runs.
  static constexpr double kGravityRampSeconds = 2.0;
  static constexpr double kReleaseRampSeconds = 3.0;   // lowcmd real: kp and tau_ff ramp to 0 after the return (arms sink), then DAMPING
  rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter> &ps) {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    double target = gravity_scale_target_, tolerance = default_goal_tol_, limit = tracking_limit_;
    bool moving = false;
    for (const auto &c : controllers_) moving = moving || c->goal != nullptr;
    for (const auto &p : ps) {
      const std::string &name = p.get_name();
      const bool num = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE;
      const double v = num ? p.as_double() : 0.0;
      auto within = [&](double lo, double hi) { return num && v >= lo && v <= hi; };
      if (name == "gravity_comp_scale") {
        if (!gravity_comp_) res.reason = "gravity_comp is false: restart the bridge with it enabled";
        else if (!within(0.0, 1.0)) res.reason = "gravity_comp_scale must be a double in [0.0, 1.0] (write 1.0, not 1)";
        else target = v;
      } else if (name == "default_goal_tolerance") {
        if (!within(0.03, 0.2)) res.reason = "default_goal_tolerance must be a double in [0.03, 0.2] rad";
        else tolerance = v;
      } else if (name == "tracking_error_limit") {
        if (!within(0.1, 0.3)) res.reason = "tracking_error_limit must be a double in [0.1, 0.3] rad";
        else limit = v;
      } else res.reason = name + " cannot change at runtime (only gravity_comp_scale, default_goal_tolerance, tracking_error_limit)";
      if (res.reason.empty() && moving) res.reason = "a trajectory is running: change " + name + " while holding still";
      if (!res.reason.empty()) {
        RCLCPP_WARN(get_logger(), "parameter change REJECTED: %s = %s: %s", name.c_str(), p.value_to_string().c_str(), res.reason.c_str());
        res.successful = false;
        return res;
      }
    }
    if (limit != tracking_limit_) {
      RCLCPP_WARN(get_logger(), "tracking_error_limit %.3f -> %.3f rad", tracking_limit_, limit);
      tracking_limit_ = limit;
    }
    if (tolerance != default_goal_tol_) {
      RCLCPP_WARN(get_logger(), "default_goal_tolerance %.3f -> %.3f rad", default_goal_tol_, tolerance);
      default_goal_tol_ = tolerance;
    }
    if (target != gravity_scale_target_) {
      gravity_scale_target_ = target;
      gravity_ramp_rate_ = std::fabs(target - gravity_comp_scale_) / kGravityRampSeconds;
      RCLCPP_WARN(get_logger(), "gravity_comp_scale %.2f -> %.2f, ramping over %.0f s", gravity_comp_scale_, target, kGravityRampSeconds);
    }
    return res;
  }

  // tau_g = RNEA(q,0,0) (pelvis-fixed model, gravity from the IMU). Applied as feed-forward tau on waist (12-14) and arms (15-28) only.
  void computeGravityTorque() {
    gc_->compute(q_, quat_, tau_g_);
    for (int i = 0; i < kNumBody; ++i) tau_ff_[i] = 0.0;
    if (!gravity_comp_) return;
    for (int i = 12; i < kNumBody; ++i) {
      if (i < kFirstArmMotor && !gravity_comp_waist_) continue;
      const double lim = 0.5 * eff_[i];
      double t = gravity_comp_scale_ * tau_g_[i];
      if (std::fabs(t) > lim) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "gravity comp: tau on %s clamped from %.2f to +-%.2f Nm (0.5 x URDF effort)", kBodyNames[i], t, lim);
        t = std::clamp(t, -lim, lim);
      }
      tau_ff_[i] = t;
    }
  }

  void startupGravityCheck() {
    computeGravityTorque();
    std::string line;
    char buf[96];
    bool implausible = false;
    for (int i = 12; i < kNumBody; ++i) {
      std::snprintf(buf, sizeof buf, " %s %+.2f", kBodyNames[i], tau_g_[i]);
      line += buf;
      if (i >= kFirstArmMotor && std::fabs(tau_g_[i]) > 10.0) implausible = true;
    }
    RCLCPP_INFO(get_logger(), "startup gravity torque tau_g [Nm] at the current pose:%s", line.c_str());
    if (implausible) RCLCPP_WARN(get_logger(), "an arm joint has |tau_g| > 10 Nm at the current pose: implausible for a hanging arm, check the model / quaternion convention");
    RCLCPP_INFO(get_logger(), "note: the sim keyframe pose rests the hands on the hips, so tau_g can exceed the applied torque at startup; the model-vs-applied sign check runs on ~/gravity_check (see scripts/tools/g1_hold_test.py)");
  }

  // ---------------------------------------------------------------- timers
  void controlTick() {
    if (stopped_) {
      if (stopWindowOpen()) publishStopDamping();
      else RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "STOPPED by the remote e-stop. Restart the bridge to continue.");
      return;
    }
    if (managed_) { managedTick(); return; }
    if (!have_state_) return;  // never publish before the first lowstate
    if (!activated_ || guard_tripped_) return;   // guard not passed yet / tripped: no state machine, no publishing
    const auto t_now = now();
    const double dt = (t_now - last_tick_).seconds();
    last_tick_ = t_now;
    if ((t_now - last_lowstate_).seconds() > lowstate_timeout_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "/lowstate is older than %.0f ms: holding the last command (trajectories paused)", lowstate_timeout_ * 1e3);
      for (auto &c : controllers_) c->start = c->start + rclcpp::Duration::from_seconds(dt);
      return;  // the last command stays valid on the robot side; sim only, real-robot handling is a Phase 5 decision
    }
    for (auto &c : controllers_) updateController(*c, t_now, dt);
    computeGravityTorque();
    BodyCommand cmd;
    cmd.mode_machine = mode_machine_;
    for (int i = 0; i < kNumBody; ++i) {
      const bool arm = isBodyArm(i);
      cmd.q[i] = arm ? target_[i] : hold_q_[i];
      cmd.dq[i] = arm ? target_dq_[i] : 0.0;
      cmd.kp[i] = kp_[i];
      cmd.kd[i] = kd_[i];
      cmd.tau[i] = tau_ff_[i];
    }
    out_->publish(cmd);
    for (int i = 12; i < kNumBody; ++i)   // torque the simulator applies = ctrl = tau + kp (q_cmd - q) + kd (dq_cmd - dq); at rest it balances the load
      applied_[i] = cmd.tau[i] + cmd.kp[i] * (cmd.q[i] - q_[i]) + cmd.kd[i] * (cmd.dq[i] - dq_[i]);
    if (hand_state_source_ == "command_echo")
      for (int i = kNumBody; i < kNumJoints; ++i) q_[i] = target_[i];
  }

  void handTick() {
    if (!have_state_ || !activated_ || guard_tripped_ || stopped_) return;
    for (int side = 0; side < 2; ++side) {
      if (hand_state_source_ == "topic" && !hand_state_seen_[side]) continue;  // do not command a hand whose state is unknown
      const int base = side == 0 ? kLeftHand : kRightHand;
      if (!hand_ramp_started_[side]) { hand_ramp_started_[side] = true; hand_ramp_t0_[side] = std::chrono::steady_clock::now(); }
      const double ramp = hand_ramp_time_ > 0.0 ? std::clamp(std::chrono::duration<double>(std::chrono::steady_clock::now() - hand_ramp_t0_[side]).count() / hand_ramp_time_, 0.0, 1.0) : 1.0;
      unitree_hg::msg::HandCmd m;
      m.motor_cmd.resize(kNumHandMotors);
      for (int k = 0; k < kNumHandMotors; ++k) {
        auto &mc = m.motor_cmd[k];
        mc.mode = dex3Mode(k);
        mc.q = static_cast<float>(target_[base + k]);
        mc.dq = 0.0f;
        mc.tau = 0.0f;
        mc.kp = static_cast<float>(hand_kp_ * ramp);
        mc.kd = static_cast<float>(hand_kd_);
      }
      hand_pub_[side]->publish(m);
    }
  }

  void jointStateTick() {
    if (!have_state_) return;
    if (hand_state_source_ == "topic" && !(hand_state_seen_[0] && hand_state_seen_[1])) {   // do not show open hands for a closed/unknown hand
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for Dex3 state on %s and %s before publishing /joint_states", hand_state_topic_[0].c_str(), hand_state_topic_[1].c_str());
      return;
    }
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    js.name.reserve(kNumJoints); js.position.reserve(kNumJoints); js.velocity.reserve(kNumJoints);
    std::string clamped;
    double worst = 0.0;
    for (int i = 0; i < kNumJoints; ++i) {
      const double over = std::max(lo_[i] - q_[i], q_[i] - hi_[i]);
      if (over > 1e-6) {   // above float32 rounding of a value sitting exactly on the limit
        char buf[160];
        std::snprintf(buf, sizeof buf, " %s raw %.5f, limit %.5f, over %.5f rad;", std::string(jointName(i)).c_str(), q_[i], q_[i] < lo_[i] ? lo_[i] : hi_[i], over);
        clamped += buf;
        worst = std::max(worst, over);
      }
      js.name.push_back(jointName(i));
      js.position.push_back(std::clamp(q_[i], lo_[i], hi_[i]));   // a joint pressed against its stop can read a few microradians beyond it; MoveIt rejects such start states
      js.velocity.push_back(isHandIdx(i) && hand_state_source_ == "command_echo" ? 0.0 : dq_[i]);
    }
    js_pub_->publish(js);
    if (worst >= 0.01)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "/joint_states clamped to the URDF limits, overshoot >= 0.01 rad (calibration or URDF-limit mismatch):%s", clamped.c_str());
    else if (worst > 0.0)
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "/joint_states clamped to the URDF limits (small overshoot):%s", clamped.c_str());
    std_msgs::msg::Float64 tr, dv;
    for (int i = kFirstArmMotor; i < kNumBody; ++i) tr.data = std::max(tr.data, std::fabs(target_[i] - q_[i]));
    for (int i = 0; i < kFirstArmMotor; ++i) dv.data = std::max(dv.data, std::fabs(q_[i] - hold_q_[i]));
    track_pub_->publish(tr);
    dev_pub_->publish(dv);
    if (!none_mode_ && ++js_count_ % 10 == 0) {   // 10 Hz: model gravity torque vs the torque the simulator applies, waist + arms
      if (managed_) gc_->compute(q_, quat_, tau_g_);   // also while released or dry: the model torque at the current pose
      sensor_msgs::msg::JointState gc;
      gc.header.stamp = js.header.stamp;
      for (int i = 12; i < kNumBody; ++i) {
        gc.name.push_back(kBodyNames[i]); gc.position.push_back(tau_g_[i]); gc.velocity.push_back(applied_[i]); gc.effort.push_back(tau_ff_[i]);
      }
      gc_pub_->publish(gc);
    }
  }

  // ---------------------------------------------------------------- data
  bool real_lowcmd_{false}, managed_{false}, trip_exit_{false};
  bool require_heartbeat_{false}, heartbeat_seen_{false};
  double heartbeat_timeout_{1.0};
  std::chrono::steady_clock::time_point last_heartbeat_{};
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_sub_;
  double damping_kd_{1.0}, damping_time_{1.0}, lowcmd_silence_{1.5}, arm_damping_kd_{1.0}, tracking_limit_{0.25}, tracking_time_{0.2};
  std::array<double, kNumBody> over_{};
  double return_roll_{0.85};
  int return_phase_{0};
  ReturnTier return_tier_[2]{ReturnTier::NONE, ReturnTier::NONE};
  std::unique_ptr<ReturnChecker> return_checker_;
  std::future<ReturnChecker::Result> return_plan_;   // declared after the checker: destroyed (and joined) first
  rclcpp::node_interfaces::PreSetParametersCallbackHandle::SharedPtr pre_param_cb_;
  bool stopped_{false}, stop_publishes_{false}, remote_seen_{false};
  int estop_samples_{0};
  std::chrono::steady_clock::time_point stop_time_{};
  LowCmdOutput *lc_out_{nullptr};
  bool arm_sdk_{false}, dry_run_{false}, auto_engage_{false}, auto_engaged_{false}, hands_enabled_{true}, release_requested_{false}, quick_requested_{false};
  ArmState state_{ArmState::WAIT_STATE};
  double weight_{0.0}, ramp_rate_{0.5}, max_vel_{0.5}, max_step_{0.002}, control_period_{0.002}, max_cmd_step_{0.0};
  std::array<double, kNumBody> cmd_{}, engage_q_{};
  uint64_t traj_id_{0};
  unsigned long foreign_msgs_{0};
  std::string foreign_topic_;
  rclcpp::Time state_since_{0, 0, RCL_ROS_TIME}, last_foreign_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<ArmSdkOutput> sdk_out_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> watch_subs_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr engage_srv_, release_srv_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
  std::string hand_state_source_;
  double hand_ramp_time_{2.0};
  std::array<bool, 2> hand_ramp_started_{false, false};
  std::array<std::chrono::steady_clock::time_point, 2> hand_ramp_t0_;
  double hand_kp_{1.5}, hand_kd_{0.1}, lowstate_timeout_{0.1}, start_tol_{0.1}, default_goal_tol_{0.03}, default_goal_time_tol_{1.0};
  std::array<double, kNumBody> kp_{}, kd_{};
  std::array<double, kNumJoints> lo_{}, hi_{}, q_{}, dq_{}, target_{}, target_dq_{};
  std::array<double, kNumBody> hold_q_{};
  std::array<bool, 2> hand_state_seen_{false, false};
  bool gravity_comp_{false}, gravity_comp_waist_{true}, gravity_model_is_robot_{true};
  double gravity_comp_scale_{1.0}, gravity_scale_target_{1.0}, gravity_ramp_rate_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::array<double, kNumJoints> eff_{};
  std::array<double, kNumBody> tau_est_{}, tau_g_{}, tau_ff_{}, applied_{};
  std::array<double, 4> quat_{1.0, 0.0, 0.0, 0.0};
  std::unique_ptr<GravityCompensator> gc_;
  int js_count_{0};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gc_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr hold_pub_;
  std::map<std::string, int> name_to_idx_;
  std::vector<double> qs_, dqs_;
  bool have_state_{false};
  uint8_t mode_machine_{0};
  rclcpp::Time last_lowstate_{0, 0, RCL_ROS_TIME}, last_tick_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<ArmOutput> out_;
  std::string output_mode_;
  bool guard_enabled_{true}, activated_{false}, guard_tripped_{false}, none_mode_{false};
  std::array<std::string, 2> hand_state_topic_;
  double guard_startup_wait_{1.0}, guard_period_{0.1};
  int exit_code_{0};
  rclcpp::Time guard_start_{0, 0, RCL_ROS_TIME}, last_guard_check_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr guard_timer_;
  std::vector<std::shared_ptr<Controller>> controllers_;
  rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr lowstate_sub_;
  std::array<rclcpp::Subscription<unitree_hg::msg::HandState>::SharedPtr, 2> hand_state_sub_;
  std::array<rclcpp::Publisher<unitree_hg::msg::HandCmd>::SharedPtr, 2> hand_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr track_pub_, dev_pub_, last_goal_err_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_, hand_timer_, js_timer_;
};

int main(int argc, char **argv) {
  // own signal handling: the context must stay alive while arm_sdk ramps out
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  for (int sig : {SIGINT, SIGTERM, SIGHUP}) std::signal(sig, [](int) { g_signals = g_signals + 1; });
  std::signal(SIGPIPE, SIG_IGN);
  int code = 0;
  try {
    auto node = std::make_shared<G1ArmBridge>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    while (rclcpp::ok() && !node->tripDone() && !(g_signals > 0 && node->shutdownStep(g_signals))) exec.spin_once(20ms);
    code = node->exitCode();
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("g1_arm_bridge"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return code;
}
