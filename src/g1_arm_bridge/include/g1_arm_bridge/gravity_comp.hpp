// Model-based gravity compensation: tau_g = RNEA(q, 0, 0) on the G1 URDF with a fixed base at the pelvis (no free-flyer).
// Gravity is expressed in the pelvis frame from the IMU quaternion (the URDF root is the pelvis, whose IMU unitree_hg reports).
// Hand joints are part of the model (finger masses as in the URDF) and use their given q; only the body joints' torques are returned.
#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "g1_arm_bridge/joint_map.hpp"

namespace g1_arm_bridge {

class GravityCompensator {
 public:
  // Hand joints are optional (model without hands); all 29 body joints are required.
  explicit GravityCompensator(const std::string &urdf_xml) {
    pinocchio::urdf::buildModelFromXML(urdf_xml, model_);   // no root joint argument -> fixed base (pelvis)
    data_ = pinocchio::Data(model_);
    for (int i = 0; i < kNumJoints; ++i) {
      const auto id = model_.getJointId(jointName(i));
      if (id >= static_cast<pinocchio::JointIndex>(model_.njoints)) {
        if (i < kNumBody) throw std::runtime_error("pinocchio: body joint not found: " + jointName(i));
        idx_q_[i] = idx_v_[i] = -1;   // a model without hands (e.g. the simulator's G1): hand joints simply do not exist
        continue;
      }
      idx_q_[i] = model_.joints[id].idx_q();
      idx_v_[i] = model_.joints[id].idx_v();
    }
    q_ = Eigen::VectorXd::Zero(model_.nq);
    zero_ = Eigen::VectorXd::Zero(model_.nv);
    total_mass_ = 0.0;
    for (std::size_t k = 1; k < model_.inertias.size(); ++k) total_mass_ += model_.inertias[k].mass();
  }

  double totalMass() const { return total_mass_; }

  // q: 43 joint positions in unified order; quat: IMU (w, x, y, z), body -> world. tau: 29 body-joint torques that hold the pose.
  void compute(const std::array<double, kNumJoints> &q, const std::array<double, 4> &quat, std::array<double, kNumBody> &tau) {
    for (int i = 0; i < kNumJoints; ++i) if (idx_q_[i] >= 0) q_[idx_q_[i]] = q[i];
    Eigen::Vector3d g(0.0, 0.0, -9.81);
    const double n = std::sqrt(quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3]);
    if (n > 0.5) {  // valid quaternion: g_pelvis = R^T * g_world
      const Eigen::Quaterniond qn(quat[0] / n, quat[1] / n, quat[2] / n, quat[3] / n);
      g = qn.toRotationMatrix().transpose() * g;
    }
    model_.gravity.linear(g);
    const Eigen::VectorXd &t = pinocchio::rnea(model_, data_, q_, zero_, zero_);
    for (int i = 0; i < kNumBody; ++i) tau[i] = t[idx_v_[i]];
  }

 private:
  pinocchio::Model model_;
  pinocchio::Data data_;
  std::array<int, kNumJoints> idx_q_{}, idx_v_{};
  Eigen::VectorXd q_, zero_;
  double total_mass_{0.0};
};

}  // namespace g1_arm_bridge
