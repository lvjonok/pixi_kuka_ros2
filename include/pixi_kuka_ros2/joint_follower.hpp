#pragma once

#include <Eigen/Core>

namespace pixi_kuka_ros2 {

using JointVector = Eigen::Matrix<double, 7, 1>;

struct JointFollowerParams {
  JointVector stiffness{600.0, 600.0, 400.0, 400.0, 150.0, 100.0, 60.0};
  JointVector damping{60.0, 60.0, 40.0, 40.0, 15.0, 10.0, 6.0};
  JointVector max_torque{40.0, 40.0, 40.0, 40.0, 15.0, 10.0, 8.0};
  JointVector max_speed{1.2, 1.2, 1.4, 1.0, 1.8, 1.9, 1.9};
  double align_speed = 0.17;
  double aligned_rad = 0.02;
  double max_delta_tau = 2.0;
};

struct JointSource {
  JointVector q = JointVector::Zero();
  JointVector dq = JointVector::Zero();
};

// Joint impedance to a reference that goes to the source at align_speed and then tracks it.
class JointFollower {
 public:
  void activate(const JointVector &q);

  // Realtime. source is nullptr while there is no fresh one: the reference then holds.
  void update(const JointFollowerParams &params, const JointVector &q, const JointVector &dq,
              double dt, const JointSource *source);

  bool aligned() const { return aligned_; }
  const JointVector &q_ref() const { return q_ref_; }
  const JointVector &tau() const { return tau_; }

 private:
  bool aligned_ = false;
  JointVector q_ref_ = JointVector::Zero();
  JointVector tau_ = JointVector::Zero();
};

}  // namespace pixi_kuka_ros2
