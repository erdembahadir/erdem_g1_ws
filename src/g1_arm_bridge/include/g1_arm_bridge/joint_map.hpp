// Joint naming / index maps for the G1 29-DoF + Dex3 bridge.
// Unified joint index: 0..28 = body motors (DDS motor index == URDF order below), 29..35 = left Dex3, 36..42 = right Dex3.
#pragma once
#include <array>
#include <string>

namespace g1_arm_bridge {

constexpr int kNumBody = 29;
constexpr int kNumHandMotors = 7;
constexpr int kNumJoints = kNumBody + 2 * kNumHandMotors;  // 43
constexpr int kFirstArmMotor = 15;                          // 0-11 legs, 12-14 waist, 15-21 left arm, 22-28 right arm
constexpr int kLeftHand = kNumBody;                         // 29
constexpr int kRightHand = kNumBody + kNumHandMotors;       // 36

// Body motors in unitree_hg (DDS) order == G1JointIndex in unitree_ros2 / unitree_sdk2 == actuator order of scene_29dof.xml
inline const std::array<const char *, kNumBody> kBodyNames = {
    "left_hip_pitch_joint",  "left_hip_roll_joint",   "left_hip_yaw_joint",    "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint",  "right_hip_yaw_joint",   "right_knee_joint",
    "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint",       "waist_roll_joint",      "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint",
    "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint",
    "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"};

// Dex3 motor order 0..6 (same for both hands, explicit: do NOT take it from an MJCF actuator order, where the right hand
// lists index before middle). Matches unitree_ros2 / unitree_sdk2 Dex3 examples and the URDF joint order.
inline const std::array<const char *, kNumHandMotors> kDex3Order = {"thumb_0", "thumb_1", "thumb_2", "middle_0",
                                                                    "middle_1", "index_0", "index_1"};

inline std::string handJointName(const std::string &side, int motor) {
  return side + "_hand_" + kDex3Order[motor] + "_joint";
}

inline std::string jointName(int idx) {
  if (idx < kNumBody) return kBodyNames[idx];
  if (idx < kRightHand) return handJointName("left", idx - kLeftHand);
  return handJointName("right", idx - kRightHand);
}

inline bool isBodyArm(int idx) { return idx >= kFirstArmMotor && idx < kNumBody; }

}  // namespace g1_arm_bridge
