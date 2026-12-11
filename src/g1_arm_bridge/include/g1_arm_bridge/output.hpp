// Output backends for the body (arm) commands. Trajectory logic never touches the DDS message layout: it fills a BodyCommand and
// calls ArmOutput::publish(). "lowcmd" is implemented (all 29 body motors through rt/lowcmd); an "arm_sdk" backend
// (rt/arm_sdk, arms only, weight-blended by the robot) can be added as another ArmOutput without changing the trajectory code.
#pragma once
#include <array>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "g1_arm_bridge/joint_map.hpp"
#include "g1_arm_bridge/motor_crc_hg.h"
#include "rclcpp/rclcpp.hpp"
#include "unitree_hg/msg/low_cmd.hpp"

namespace g1_arm_bridge {

struct BodyCommand {
  std::array<double, kNumBody> q{}, dq{}, kp{}, kd{}, tau{};   // tau = feed-forward torque (gravity compensation)
  uint8_t mode_machine{0};
};

class ArmOutput {
 public:
  virtual ~ArmOutput() = default;
  virtual void publish(const BodyCommand &cmd) = 0;
};

class LowCmdOutput : public ArmOutput {
 public:
  explicit LowCmdOutput(rclcpp::Node &node, const std::string &topic = "/lowcmd") : pub_(node.create_publisher<unitree_hg::msg::LowCmd>(topic, 10)) {}
  const rmw_gid_t &gid() const { return pub_->get_gid(); }
  void publish(const BodyCommand &c) override {
    unitree_hg::msg::LowCmd m{};            // value-initialised: motors 29..34 stay all-zero (mode 0, no gains)
    m.mode_pr = 0;                          // PR mode (pitch/roll ankle & waist), as in the unitree_ros2 example
    m.mode_machine = c.mode_machine;
    for (int i = 0; i < kNumBody; ++i) {
      m.motor_cmd[i].mode = 1;              // 1: enable
      m.motor_cmd[i].q = static_cast<float>(c.q[i]);
      m.motor_cmd[i].dq = static_cast<float>(c.dq[i]);
      m.motor_cmd[i].tau = static_cast<float>(c.tau[i]);
      m.motor_cmd[i].kp = static_cast<float>(c.kp[i]);
      m.motor_cmd[i].kd = static_cast<float>(c.kd[i]);
    }
    get_crc(m);
    pub_->publish(m);
  }

 private:
  rclcpp::Publisher<unitree_hg::msg::LowCmd>::SharedPtr pub_;
};

// rt/arm_sdk as in unitree_sdk2 g1_arm7_sdk_dds_example: unitree_hg LowCmd, motors 12-28 (q, dq, kp, kd, tau), blend weight in
// motor_cmd[29].q, everything else zero. CRC as in the Python example (the C++ examples send none).
class ArmSdkOutput {
 public:
  ArmSdkOutput(rclcpp::Node &node, const std::string &topic) : pub_(node.create_publisher<unitree_hg::msg::LowCmd>(topic, 1)) {}
  const rmw_gid_t &gid() const { return pub_->get_gid(); }
  void publish(const BodyCommand &c, double weight) {
    unitree_hg::msg::LowCmd m{};
    for (int i = 12; i < kNumBody; ++i) {
      m.motor_cmd[i].q = static_cast<float>(c.q[i]);
      m.motor_cmd[i].dq = 0.0f;
      m.motor_cmd[i].tau = static_cast<float>(c.tau[i]);
      m.motor_cmd[i].kp = static_cast<float>(c.kp[i]);
      m.motor_cmd[i].kd = static_cast<float>(c.kd[i]);
    }
    m.motor_cmd[29].q = static_cast<float>(weight);
    get_crc(m);
    pub_->publish(m);
  }

 private:
  rclcpp::Publisher<unitree_hg::msg::LowCmd>::SharedPtr pub_;
};

inline std::unique_ptr<ArmOutput> makeOutput(const std::string &mode, rclcpp::Node &node) {
  if (mode == "lowcmd") return std::make_unique<LowCmdOutput>(node);
  throw std::runtime_error("output_mode '" + mode + "' is not implemented (only 'lowcmd')");
}

}  // namespace g1_arm_bridge
