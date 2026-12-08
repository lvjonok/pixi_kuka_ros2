#include "pixi_kuka_ros2/joint_follower.hpp"

namespace pixi_kuka_ros2 {
namespace {

JointVector clamp(const JointVector &value, const JointVector &limit) {
  return value.cwiseMax(-limit).cwiseMin(limit);
}

}  // namespace

void JointFollower::activate(const JointVector &q) {
  aligned_ = false;
  q_ref_ = q;
  tau_.setZero();
}

void JointFollower::update(const JointFollowerParams &params, const JointVector &q,
                           const JointVector &dq, double dt, const JointSource *source) {
  JointVector v_ref = JointVector::Zero();
  if (source == nullptr) {
    aligned_ = false;
  } else {
    JointVector speed = params.max_speed;
    if (!aligned_) {
      speed = speed.cwiseMin(params.align_speed);
    }
    const JointVector step = clamp(source->q - q_ref_, speed * dt);
    q_ref_ += step;
    if (aligned_) {
      v_ref = clamp(source->dq, params.max_speed);
    } else {
      v_ref = step / dt;
      aligned_ = (source->q - q_ref_).cwiseAbs().maxCoeff() < params.aligned_rad;
    }
  }
  const JointVector tau = clamp(
      params.stiffness.cwiseProduct(q_ref_ - q) + params.damping.cwiseProduct(v_ref - dq),
      params.max_torque);
  tau_ += clamp(tau - tau_, JointVector::Constant(params.max_delta_tau));
}

}  // namespace pixi_kuka_ros2
