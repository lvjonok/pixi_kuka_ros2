#include "pixi_kuka_ros2/joint_follower.hpp"

#include <gtest/gtest.h>

namespace pixi_kuka_ros2 {
namespace {

constexpr double kDt = 0.002;
const JointVector kZero = JointVector::Zero();

class JointFollowerTest : public ::testing::Test {
 protected:
  void SetUp() override { follower.activate(kZero); }

  // One update of an arm that is where the reference is.
  void track(const JointSource *source) {
    follower.update(params, follower.q_ref(), kZero, kDt, source);
  }

  void align(const JointSource &source) {
    for (int cycle = 0; cycle < 5000 && !follower.aligned(); ++cycle) {
      track(&source);
    }
    ASSERT_TRUE(follower.aligned());
  }

  JointFollowerParams params;
  JointFollower follower;
};

TEST_F(JointFollowerTest, AlignsSlowlyThenTracksAtMaxSpeed) {
  JointSource source;
  source.q.setConstant(0.5);
  track(&source);
  EXPECT_TRUE(follower.q_ref().isApproxToConstant(params.align_speed * kDt));
  EXPECT_FALSE(follower.aligned());
  align(source);
  EXPECT_LT((source.q - follower.q_ref()).maxCoeff(), params.aligned_rad);

  source.q.setConstant(1.5);
  const JointVector before = follower.q_ref();
  track(&source);
  EXPECT_TRUE((follower.q_ref() - before).isApprox(params.max_speed * kDt));
}

TEST_F(JointFollowerTest, HoldsWithoutSourceAndAlignsAgain) {
  JointSource source;
  source.q.setConstant(0.5);
  track(nullptr);
  EXPECT_EQ(follower.q_ref(), kZero);
  align(source);

  const JointVector held = follower.q_ref();
  track(nullptr);
  EXPECT_EQ(follower.q_ref(), held);
  EXPECT_FALSE(follower.aligned());

  source.q.setConstant(1.0);
  track(&source);
  EXPECT_TRUE((follower.q_ref() - held).isApproxToConstant(params.align_speed * kDt));
}

TEST_F(JointFollowerTest, DampsAgainstTheSourcesVelocityOnceAligned) {
  params.max_delta_tau = 1e6;
  JointSource source;
  align(source);
  source.dq << 0.1, -0.1, 0.1, -0.1, 0.1, -0.1, 0.1;
  track(&source);
  EXPECT_TRUE(follower.tau().isApprox(params.damping.cwiseProduct(source.dq)));
}

TEST_F(JointFollowerTest, TorqueRisesAtItsRateToItsLimit) {
  const JointVector q = JointVector::Constant(-1.0);
  for (int cycle = 1; cycle <= 30; ++cycle) {
    follower.update(params, q, kZero, kDt, nullptr);
    EXPECT_TRUE(follower.tau().isApprox(
        params.max_torque.cwiseMin(cycle * params.max_delta_tau)));
  }
}

}  // namespace
}  // namespace pixi_kuka_ros2
