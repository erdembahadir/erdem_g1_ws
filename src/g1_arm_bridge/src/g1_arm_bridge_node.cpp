// g1_arm_bridge: MoveIt (FollowJointTrajectory) -> Unitree G1 29-DoF + Dex3.
//
//  Body : subscribes /lowstate, publishes /lowcmd at 500 Hz for motors 0-28 (29-34 zeroed). Legs + waist hold the position captured from
//         the first lowstate; arms track the active trajectory (cubic Hermite, dq as feed-forward) or hold the last target.
//  Hands: publishes /dex3/{left,right}/cmd (unitree_hg/HandCmd, DDS rt/dex3/*/cmd) at 100 Hz in the real Dex3 format.
//  Also : /joint_states (29 body + 14 hand joints, URDF names) and the four FollowJointTrajectory action servers used by MoveIt.
//
// Simulation only so far: real-robot behaviour (stale state, takeover of the motion service, arm_sdk output) is decided in Phase 5.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "g1_arm_bridge/gravity_comp.hpp"
#include "g1_arm_bridge/joint_map.hpp"
#include "g1_arm_bridge/output.hpp"
#include "g1_arm_bridge/trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "unitree_hg/msg/hand_cmd.hpp"
#include "unitree_hg/msg/hand_state.hpp"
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
};

class G1ArmBridge : public rclcpp::Node {
 public:
  G1ArmBridge() : Node("g1_arm_bridge") {
    const auto output_mode = declare_parameter<std::string>("output_mode", "lowcmd");
    hand_state_source_ = declare_parameter<std::string>("hand_state_source", "command_echo");
    hand_kp_ = declare_parameter<double>("hand_kp", 1.5);
    hand_kd_ = declare_parameter<double>("hand_kd", 0.1);
    const double control_rate = declare_parameter<double>("control_rate", 500.0);
    const double hand_rate = declare_parameter<double>("hand_rate", 100.0);
    const double js_rate = declare_parameter<double>("joint_state_rate", 100.0);
    lowstate_timeout_ = declare_parameter<double>("lowstate_timeout", 0.1);
    start_tol_ = declare_parameter<double>("start_tolerance", 0.1);
    default_goal_tol_ = declare_parameter<double>("default_goal_tolerance", 0.03);
    default_goal_time_tol_ = declare_parameter<double>("default_goal_time_tolerance", 1.0);
    gravity_comp_ = declare_parameter<bool>("gravity_comp", false);
    gravity_comp_scale_ = std::clamp(declare_parameter<double>("gravity_comp_scale", 1.0), 0.0, 1.0);
    gravity_comp_waist_ = declare_parameter<bool>("gravity_comp_waist", true);
    const std::string urdf_xml = declare_parameter<std::string>("robot_description", "");

    // Gains from unitree_ros2 example g1_low_level_example.cpp (stage 1): kp 100 for motors 0-12 (legs + waist yaw), 50 for the rest
    // (waist roll/pitch + arms), kd 1.0 everywhere.
    std::vector<double> kp_def(kNumBody, 50.0), kd_def(kNumBody, 1.0);
    for (int i = 0; i < 13; ++i) kp_def[i] = 100.0;
    auto kp = declare_parameter<std::vector<double>>("body_kp", kp_def);
    auto kd = declare_parameter<std::vector<double>>("body_kd", kd_def);
    if (static_cast<int>(kp.size()) != kNumBody || static_cast<int>(kd.size()) != kNumBody)
      throw std::runtime_error("body_kp / body_kd must have 29 entries");
    for (int i = 0; i < kNumBody; ++i) { kp_[i] = kp[i]; kd_[i] = kd[i]; }

    if (hand_state_source_ != "command_echo" && hand_state_source_ != "topic")
      throw std::runtime_error("hand_state_source must be 'command_echo' or 'topic'");
    if (urdf_xml.empty()) throw std::runtime_error("parameter robot_description (URDF xml) is required for joint limits");
    loadLimits(urdf_xml);
    output_mode_ = output_mode;
    // output_mode: "lowcmd" (rt/lowcmd, implemented), "arm_sdk" (rt/arm_sdk, NOT implemented yet), "none" (observer: /lowstate + Dex3 state ->
    // /joint_states only; NO command publishers and NO action servers, i.e. MoveIt goals cannot be executed against it)
    none_mode_ = output_mode_ == "none";
    if (output_mode_ == "arm_sdk") throw std::runtime_error("output_mode 'arm_sdk' is not implemented in this phase (use 'none' on the real robot)");
    if (output_mode_ != "lowcmd" && !none_mode_) throw std::runtime_error("unknown output_mode '" + output_mode_ + "' (lowcmd | arm_sdk | none)");
    hand_state_topic_[0] = declare_parameter<std::string>("hand_state_topic_left", "/dex3/left/state");
    hand_state_topic_[1] = declare_parameter<std::string>("hand_state_topic_right", "/dex3/right/state");
    // single-publisher guard: /lowcmd and /dex3/*/cmd publishers are created only after the startup check passed (activatePublishers),
    // so a second instance that refuses to start never shows up as a publisher and cannot disturb the running one.
    guard_enabled_ = declare_parameter<bool>("single_publisher_guard", true);
    guard_startup_wait_ = declare_parameter<double>("guard_startup_wait", 1.0);
    guard_period_ = declare_parameter<double>("guard_period", 0.1);
    const std::string gm_xml = declare_parameter<std::string>("gravity_model_description", "");   // empty: use robot_description
    gc_ = std::make_unique<GravityCompensator>(gm_xml.empty() ? urdf_xml : gm_xml);
    gravity_model_is_robot_ = gm_xml.empty();

    for (int i = 0; i < kNumJoints; ++i) name_to_idx_[jointName(i)] = i;
    for (int i = 0; i < kNumJoints; ++i) target_[i] = 0.0;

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
      makeController("left_hand_controller", kLeftHand, kNumHandMotors);
      makeController("right_hand_controller", kRightHand, kNumHandMotors);
      control_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / control_rate), [this] { controlTick(); });
      hand_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hand_rate), [this] { handTick(); });
    }
    js_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / js_rate), [this] { jointStateTick(); });

    logStartup(output_mode);
    guard_start_ = now();
    if (none_mode_) {
      RCLCPP_INFO(get_logger(), "output_mode none: observer only, no command publishers, no action servers; foreign publishers on %s will be listed after %.1f s (information only)", "/lowcmd, /arm_sdk, /dex3/*/cmd", guard_startup_wait_);
      guard_timer_ = create_wall_timer(std::chrono::duration<double>(0.1), [this] { guardTick(); });
    } else if (guard_enabled_) {
      RCLCPP_INFO(get_logger(), "single-publisher guard ON (%s): waiting %.1f s for discovery before creating the command publishers, then checking every %.2f s", guardTopicsText().c_str(), guard_startup_wait_, guard_period_);
      guard_timer_ = create_wall_timer(std::chrono::duration<double>(0.05), [this] { guardTick(); });
    } else {
      RCLCPP_WARN(get_logger(), "single_publisher_guard is OFF: nothing prevents a second /lowcmd publisher");
      activatePublishers();
    }
  }

  int exitCode() const { return exit_code_; }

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
    RCLCPP_INFO(get_logger(), "body gains (kp/kd): motors 0-12 %.0f/%.1f, waist roll/pitch (13-14) %.0f/%.1f, arms (15-28) %.0f/%.1f (defaults from unitree_ros2 g1_low_level_example); mode_pr=PR, CRC enabled",
                kp_[0], kd_[0], kp_[13], kd_[13], kp_[15], kd_[15]);
    RCLCPP_INFO(get_logger(), "hands: kp %.2f kd %.2f, mode byte = id | (1<<4) enable, no CRC; Dex3 motor map (same for both hands):", hand_kp_, hand_kd_);
    for (const char *side : {"left", "right"})
      for (int k = 0; k < kNumHandMotors; ++k)
        RCLCPP_INFO(get_logger(), "  %-30s -> /dex3/%s/cmd motor_cmd[%d] (mode 0x%02X), state %s motor_state[%d]",
                    handJointName(side, k).c_str(), side, k, dex3Mode(k), hand_state_topic_[side[0] == 'l' ? 0 : 1].c_str(), k);
    RCLCPP_INFO(get_logger(), "gravity compensation: %s (scale %.2f, waist %s, tau clamp +-0.5*URDF effort, legs tau = 0); pinocchio model mass %.2f kg (%s), fixed base at pelvis",
                gravity_comp_ ? "ON" : "OFF", gravity_comp_scale_, gravity_comp_waist_ ? "included" : "excluded", gc_->totalMass(),
                gravity_model_is_robot_ ? "same URDF as MoveIt" : "separate gravity_model_description");
    RCLCPP_INFO(get_logger(), "goal tolerance default %.3f rad, start tolerance %.2f rad", default_goal_tol_, start_tol_);
    RCLCPP_INFO(get_logger(), "waiting for the first /lowstate before publishing anything");
  }

  // ---------------------------------------------------------------- inputs
  void onLowState(const unitree_hg::msg::LowState &m) {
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
    if (!have_state_ || !activated_ || guard_tripped_) { RCLCPP_ERROR(get_logger(), "%s: goal rejected, no /lowstate yet or publishers not active", c.name.c_str()); return rclcpp_action::GoalResponse::REJECT; }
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
      const double d = std::fabs(jt.points.front().positions[k] - q_[idx[k]]);
      if (d > start_tol_) {
        RCLCPP_ERROR(get_logger(), "%s: goal rejected, first point of '%s' differs from the current state by %.3f rad (> %.2f)",
                     c.name.c_str(), jt.joint_names[k].c_str(), d, start_tol_);
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void onAccepted(Controller &c, std::shared_ptr<GoalHandle> gh) {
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

  void updateController(Controller &c, const rclcpp::Time &t_now) {
    if (!c.goal) return;
    if (c.goal->is_canceling()) {  // hold wherever the targets are now
      for (int i : c.goal_idx) target_dq_[i] = 0.0;
      finish(c, FJT::Result::SUCCESSFUL, "goal canceled", true);
      return;
    }
    const double t = (t_now - c.start).seconds();
    c.traj.sample(t, qs_, dqs_);
    const bool done_traj = t >= c.traj.duration();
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
    for (size_t k = 0; k < c.goal_idx.size(); ++k) ok = ok && std::fabs(q_[c.goal_idx[k]] - c.final_q[k]) <= c.tol[k];
    if (ok) finish(c, FJT::Result::SUCCESSFUL, "goal succeeded", false);
    else if ((t_now - c.finish_start).seconds() > c.goal_time_tol)
      finish(c, FJT::Result::GOAL_TOLERANCE_VIOLATED, "goal tolerance violated (did not settle in time)", false);
  }

  static bool isHandIdx(int i) { return i >= kNumBody; }

  // ---------------------------------------------------------------- single-publisher guard
  void activatePublishers() {
    out_ = makeOutput(output_mode_, *this);
    hand_pub_[0] = create_publisher<unitree_hg::msg::HandCmd>("/dex3/left/cmd", 10);
    hand_pub_[1] = create_publisher<unitree_hg::msg::HandCmd>("/dex3/right/cmd", 10);
    activated_ = true;
    RCLCPP_INFO(get_logger(), "publishers on /lowcmd and /dex3/{left,right}/cmd created");
  }

  // guarded topics per output mode: lowcmd -> /lowcmd + /dex3/*/cmd; arm_sdk -> /arm_sdk + /dex3/*/cmd (the onboard controller publishes /lowcmd,
  // so it is not checked); none -> nothing (informational listing only)
  std::vector<std::string> guardTopics() const {
    if (none_mode_) return {};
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
      const auto others = otherPublishers();
      if (!others.empty()) { guardFatal(others, "other publisher(s) already present at startup"); return; }
      activatePublishers();
      last_guard_check_ = t_now;
      return;
    }
    if ((t_now - last_guard_check_).seconds() < guard_period_) return;
    last_guard_check_ = t_now;
    const auto others = otherPublishers();
    if (!others.empty()) guardFatal(others, "a second publisher appeared while running");
  }

  // ---------------------------------------------------------------- gravity compensation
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
    for (auto &c : controllers_) updateController(*c, t_now);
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
    if (!have_state_ || !activated_ || guard_tripped_) return;
    for (int side = 0; side < 2; ++side) {
      if (hand_state_source_ == "topic" && !hand_state_seen_[side]) continue;  // do not command a hand whose state is unknown
      const int base = side == 0 ? kLeftHand : kRightHand;
      unitree_hg::msg::HandCmd m;
      m.motor_cmd.resize(kNumHandMotors);
      for (int k = 0; k < kNumHandMotors; ++k) {
        auto &mc = m.motor_cmd[k];
        mc.mode = dex3Mode(k);
        mc.q = static_cast<float>(target_[base + k]);
        mc.dq = 0.0f;
        mc.tau = 0.0f;
        mc.kp = static_cast<float>(hand_kp_);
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
      sensor_msgs::msg::JointState gc;
      gc.header.stamp = js.header.stamp;
      for (int i = 12; i < kNumBody; ++i) {
        gc.name.push_back(kBodyNames[i]); gc.position.push_back(tau_g_[i]); gc.velocity.push_back(applied_[i]); gc.effort.push_back(tau_ff_[i]);
      }
      gc_pub_->publish(gc);
    }
  }

  // ---------------------------------------------------------------- data
  std::string hand_state_source_;
  double hand_kp_{1.5}, hand_kd_{0.1}, lowstate_timeout_{0.1}, start_tol_{0.1}, default_goal_tol_{0.03}, default_goal_time_tol_{1.0};
  std::array<double, kNumBody> kp_{}, kd_{};
  std::array<double, kNumJoints> lo_{}, hi_{}, q_{}, dq_{}, target_{}, target_dq_{};
  std::array<double, kNumBody> hold_q_{};
  std::array<bool, 2> hand_state_seen_{false, false};
  bool gravity_comp_{false}, gravity_comp_waist_{true}, gravity_model_is_robot_{true};
  double gravity_comp_scale_{1.0};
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
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<G1ArmBridge>();
    rclcpp::spin(node);
    code = node->exitCode();
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("g1_arm_bridge"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return code;
}
