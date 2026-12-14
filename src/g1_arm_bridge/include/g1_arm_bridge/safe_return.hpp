// The bridge's safe return (release, Ctrl-C once, g1_down.sh, release after LINK_LOST / TRACKING_ABORT): the path and its collision check.
//
// Path per arm (order found with scripts/tools/g1_return_geometry.py): shoulder roll out to the park angle | elbow + wrists | shoulder yaw |
// shoulder pitch | a roll that was further out comes in to the park angle. The rolls are never brought back toward the body under power.
//
// Before anything moves, the path of each arm is checked on the URDF collision model: hand and wrist links against torso, head, waist, pelvis
// and legs, once with the arms following the command and once sagging under gravity (q = cmd - tau_g / kp, gravity compensation off; a scale
// in between lies between the two). An arm gets the most complete tier whose path passes:
//   FULL       the whole path
//   SHOULDER   shoulder roll out only, then the kp ramp
//   NONE       no powered motion at all: only the kp ramp (the arm sinks on the damping kd)
// "Passes": the clearance never drops below min(kMargin, the best clearance reached so far along that path). A path that starts in contact
// (hands resting on the hips) may move away from it but not back. Not covered: the other arm, obstacles, and the passive sinking afterwards.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "g1_arm_bridge/joint_map.hpp"

namespace g1_arm_bridge {

enum class ReturnTier { NONE = 0, SHOULDER = 1, FULL = 2 };
inline const char *tierName(ReturnTier t) {
  return t == ReturnTier::FULL ? "shoulder out, then joints back" : (t == ReturnTier::SHOULDER ? "shoulder out ONLY" : "stays (no powered motion)");
}
constexpr int kReturnPhases = 5;
using BodyQ = std::array<double, kNumBody>;

inline int shoulderRollJoint(int side) { return kFirstArmMotor + 7 * side + 1; }
inline double outwardSign(int side) { return side == 0 ? 1.0 : -1.0; }   // sign of shoulder roll away from the body
inline double parkRoll(int side, const BodyQ &engage, double return_roll) { return std::max(return_roll, outwardSign(side) * engage[shoulderRollJoint(side)]); }

// Does this arm have anything to do? (further out than the park roll, or another joint away from the engage pose)
inline bool armNeedsReturn(int side, const BodyQ &cmd, const BodyQ &engage, double return_roll) {
  const int roll = shoulderRollJoint(side), first = roll - 1;
  if (outwardSign(side) * cmd[roll] > parkRoll(side, engage, return_roll) + 0.1) return true;
  for (int i = first; i < first + 7; ++i)
    if (i != roll && std::fabs(cmd[i] - engage[i]) > 0.1) return true;
  return false;
}

// Set this arm's entries of target for one phase (0 .. kReturnPhases - 1). target keeps its other entries.
template <class Arr>
inline void returnPhaseTarget(int phase, int side, ReturnTier tier, const BodyQ &engage, double return_roll, Arr &target) {
  const int roll = shoulderRollJoint(side), first = roll - 1;
  const double s = outwardSign(side), park = parkRoll(side, engage, return_roll);
  if (tier == ReturnTier::NONE) return;
  if (phase == 0) target[roll] = s * std::max(s * target[roll], park);
  if (tier != ReturnTier::FULL) return;
  // joint within the arm: 0 shoulder pitch, 1 roll, 2 yaw, 3 elbow, 4-6 wrist
  static constexpr unsigned kJoints[3] = {0b1111000, 0b0000100, 0b0000001};
  if (phase >= 1 && phase <= 3) {
    for (int j = 0; j < 7; ++j)
      if (kJoints[phase - 1] >> j & 1) target[first + j] = engage[first + j];
  } else if (phase == 4) {
    target[roll] = s * park;
  }
}

class ReturnChecker {
 public:
  static constexpr double kMargin = 0.02;       // m
  static constexpr double kTolerance = 0.003;   // m
  static constexpr double kStep = 0.03;         // rad between checked path samples

  struct Input {
    BodyQ cmd{}, engage{}, kp{};
    std::array<double, kNumJoints> q{};   // measured: legs, waist and fingers are taken from here
    std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};
    double return_roll{0.85};
  };
  struct ArmResult {
    ReturnTier tier{ReturnTier::NONE};
    bool needed{false};
    double start_clearance{kMargin}, worst{kMargin};   // worst clearance on the chosen path (capped at kMargin)
    std::string blocked_by;                            // why a more complete tier was refused
  };
  struct Result { std::array<ArmResult, 2> arm; };

  ReturnChecker(const std::string &urdf_xml, const std::vector<std::string> &package_dirs) {
    pinocchio::urdf::buildModelFromXML(urdf_xml, model_);
    std::istringstream is(urdf_xml);
    pinocchio::urdf::buildGeom(model_, is, pinocchio::COLLISION, geom_, package_dirs);
    for (int i = 0; i < kNumJoints; ++i) {
      const auto id = model_.getJointId(jointName(i));
      idx_q_[i] = id < static_cast<pinocchio::JointIndex>(model_.njoints) ? model_.joints[id].idx_q() : -1;
      idx_v_[i] = idx_q_[i] >= 0 ? model_.joints[id].idx_v() : -1;
      if (i < kNumBody && idx_q_[i] < 0) throw std::runtime_error("safe return: body joint not in the model: " + jointName(i));
    }
    for (auto &g : geom_.geometryObjects) g.geometry->computeLocalAABB();
    auto has = [](const std::string &n, std::initializer_list<const char *> keys) {
      for (const char *k : keys)
        if (n.find(k) != std::string::npos) return true;
      return false;
    };
    std::vector<std::size_t> body, hand[2];
    for (std::size_t i = 0; i < geom_.geometryObjects.size(); ++i) {
      const std::string &n = geom_.geometryObjects[i].name;
      if (has(n, {"pelvis", "waist", "torso", "head", "logo", "hip", "knee", "ankle"})) body.push_back(i);
      for (int side = 0; side < 2; ++side) {
        const std::string s = side == 0 ? "left" : "right";
        if (n.rfind(s + "_hand_", 0) == 0 || n.rfind(s + "_wrist_", 0) == 0 || n.rfind(s + "_rubber_hand", 0) == 0) hand[side].push_back(i);
      }
    }
    if (body.empty() || hand[0].empty() || hand[1].empty()) throw std::runtime_error("safe return: the URDF has no collision geometry for the body or the hands");
    for (int side = 0; side < 2; ++side) {
      for (auto h : hand[side])
        for (auto b : body) geom_.addCollisionPair(pinocchio::CollisionPair(h, b));
      pairs_end_[side] = geom_.collisionPairs.size();
    }
    data_ = pinocchio::Data(model_);
    gdata_ = pinocchio::GeometryData(geom_);
    q_ = Eigen::VectorXd::Zero(model_.nq);
  }

  Result plan(const Input &in) {
    Result r;
    for (int side = 0; side < 2; ++side) {
      ArmResult &a = r.arm[side];
      a.needed = armNeedsReturn(side, in.cmd, in.engage, in.return_roll);
      BodyQ start = sagged(in, in.cmd, 0.0);
      a.start_clearance = clearance(in, start, side);
      if (!a.needed) continue;
      for (ReturnTier tier : {ReturnTier::FULL, ReturnTier::SHOULDER}) {
        double worst = kMargin;
        std::string why;
        if (pathPasses(in, side, tier, worst, why)) { a.tier = tier; a.worst = worst; break; }
        a.blocked_by += std::string(a.blocked_by.empty() ? "" : "; ") + (tier == ReturnTier::FULL ? "full path: " : "shoulder path: ") + why;
      }
      if (a.tier == ReturnTier::NONE) a.worst = a.start_clearance;
    }
    return r;
  }

  // closest hand / wrist to body distance [m] of one side, capped at kMargin (pairs further apart than that are not computed)
  double clearance(const Input &in, const BodyQ &arms, int side, std::string *who = nullptr) {
    for (int i = 0; i < kNumJoints; ++i)
      if (idx_q_[i] >= 0) q_[idx_q_[i]] = i >= kFirstArmMotor && i < kNumBody ? arms[i] : in.q[i];
    pinocchio::updateGeometryPlacements(model_, data_, geom_, gdata_, q_);
    double best = kMargin;
    for (std::size_t k = side == 0 ? 0 : pairs_end_[0]; k < pairs_end_[side]; ++k) {
      const auto &p = geom_.collisionPairs[k];
      const auto &ga = geom_.geometryObjects[p.first].geometry;
      const auto &gb = geom_.geometryObjects[p.second].geometry;
      const double centres = (gdata_.oMg[p.first].act(pinocchio::SE3::Vector3(ga->aabb_center)) - gdata_.oMg[p.second].act(pinocchio::SE3::Vector3(gb->aabb_center))).norm();
      if (centres - ga->aabb_radius - gb->aabb_radius >= best) continue;
      const double d = pinocchio::computeDistance(geom_, gdata_, k).min_distance;
      if (d < best) {
        best = d;
        if (who) *who = geom_.geometryObjects[p.first].name + " - " + geom_.geometryObjects[p.second].name;
      }
    }
    return best;
  }

  // cmd -> where the arm joints settle with fraction `sag` of gravity uncompensated
  BodyQ sagged(const Input &in, const BodyQ &cmd, double sag) {
    BodyQ q = cmd;
    if (sag <= 0.0) return q;
    Eigen::Vector3d g(0.0, 0.0, -9.81);
    const double n = std::sqrt(in.quat[0] * in.quat[0] + in.quat[1] * in.quat[1] + in.quat[2] * in.quat[2] + in.quat[3] * in.quat[3]);
    if (n > 0.5) g = Eigen::Quaterniond(in.quat[0] / n, in.quat[1] / n, in.quat[2] / n, in.quat[3] / n).toRotationMatrix().transpose() * g;
    model_.gravity.linear(g);
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(model_.nv);
    for (int it = 0; it < 3; ++it) {
      for (int i = 0; i < kNumJoints; ++i)
        if (idx_q_[i] >= 0) q_[idx_q_[i]] = i >= kFirstArmMotor && i < kNumBody ? q[i] : in.q[i];
      const Eigen::VectorXd &t = pinocchio::rnea(model_, data_, q_, zero, zero);
      for (int i = kFirstArmMotor; i < kNumBody; ++i) q[i] = cmd[i] - sag * t[idx_v_[i]] / std::max(in.kp[i], 1.0);
    }
    return q;
  }

 private:
  bool pathPasses(const Input &in, int side, ReturnTier tier, double &worst, std::string &why) {
    const int first = shoulderRollJoint(side) - 1;
    for (double sag : {0.0, 1.0}) {
      BodyQ cmd = in.cmd;
      double reached = -1e9;
      std::string who;
      auto look = [&](const BodyQ &c) {
        const double d = clearance(in, sagged(in, c, sag), side, &who);
        const double allowed = std::min(kMargin, reached) - kTolerance;
        reached = std::max(reached, d);
        worst = std::min(worst, d);
        if (d >= allowed || reached <= -1e8) return true;
        char buf[200];
        std::snprintf(buf, sizeof buf, "%.1f cm (%s)%s", d * 100, who.c_str(), sag > 0.0 ? " sagging" : "");
        why = buf;
        return false;
      };
      if (!look(cmd)) return false;
      for (int phase = 0; phase < kReturnPhases; ++phase) {
        BodyQ target = cmd;
        returnPhaseTarget(phase, side, tier, in.engage, in.return_roll, target);
        double far = 0.0;
        for (int i = first; i < first + 7; ++i) far = std::max(far, std::fabs(target[i] - cmd[i]));
        if (far < 1e-6) continue;
        const int n = static_cast<int>(far / kStep) + 1;
        const BodyQ from = cmd;
        for (int k = 1; k <= n; ++k) {
          const double d = far * k / n;   // every joint moves at the same speed, as the bridge's per-joint rate limit does
          for (int i = first; i < first + 7; ++i) cmd[i] = from[i] + std::clamp(target[i] - from[i], -d, d);
          if (!look(cmd)) return false;
        }
      }
    }
    return true;
  }

  pinocchio::Model model_;
  pinocchio::Data data_;
  pinocchio::GeometryModel geom_;
  pinocchio::GeometryData gdata_;
  std::array<std::size_t, 2> pairs_end_{};
  std::array<int, kNumJoints> idx_q_{}, idx_v_{};
  Eigen::VectorXd q_;
};

}  // namespace g1_arm_bridge
