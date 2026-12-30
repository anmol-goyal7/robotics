#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Dense>

#include "se3.hpp"
#include "so3.hpp"

namespace {

constexpr double kTol = 1e-9;

} // namespace

// Worked example: V = (w, v) = (0, 0, 2, 1, 0, 0)
TEST(SE3, VecTose3MatchesWorkedExample) {
  rigid::Vec6 V;
  V << 0, 0, 2, 1, 0, 0;
  Eigen::Matrix4d expected;
  // clang-format off
  expected << 0, -2, 0, 1,
              2,  0, 0, 0,
              0,  0, 0, 0,
              0,  0, 0, 0;
  // clang-format on
  EXPECT_TRUE(rigid::VecTose3(V).isApprox(expected, kTol));
}

TEST(SE3, VecTose3BottomRowIsZero) {
  rigid::Vec6 V;
  V << 1, 2, 3, 4, 5, 6;
  EXPECT_TRUE(rigid::VecTose3(V).row(3).isZero(kTol));
}

TEST(SE3, VecTose3TopLeftIsSkewSymmetric) {
  rigid::Vec6 V;
  V << 1, 2, 3, 4, 5, 6;
  const Eigen::Matrix3d S = rigid::VecTose3(V).block<3, 3>(0, 0);
  EXPECT_TRUE((S + S.transpose()).isZero(kTol));
}

TEST(SE3, se3ToVecMatchesWorkedExample) {
  Eigen::Matrix4d M;
  // clang-format off
  M << 0, -2, 0, 1,
       2,  0, 0, 0,
       0,  0, 0, 0,
       0,  0, 0, 0;
  // clang-format on
  rigid::Vec6 expected;
  expected << 0, 0, 2, 1, 0, 0;
  EXPECT_TRUE(rigid::se3ToVec(M).isApprox(expected, kTol));
}

TEST(SE3, RoundTripVecToMatToVec) {
  rigid::Vec6 V;
  V << 0.3, -1.2, 0.7, 4.0, -5.5, 2.25;
  EXPECT_TRUE((rigid::se3ToVec(rigid::VecTose3(V)) - V).isZero(kTol));
}

// ---- RpToTrans (MR 3.3.1) ----

// Expected values from the Modern Robotics library docstring for RpToTrans.
TEST(RpToTrans, MatchesModernRoboticsExample) {
  Eigen::Matrix3d R;
  // clang-format off
  R << 1, 0,  0,
       0, 0, -1,
       0, 1,  0;
  // clang-format on
  Eigen::Matrix4d expected;
  // clang-format off
  expected << 1, 0,  0, 1,
              0, 0, -1, 2,
              0, 1,  0, 5,
              0, 0,  0, 1;
  // clang-format on
  EXPECT_TRUE(
      (rigid::RpToTrans(R, Eigen::Vector3d(1, 2, 5)) - expected).norm() < kTol);
}

TEST(RpToTrans, BottomRowIs0001) {
  Eigen::Matrix4d T =
      rigid::RpToTrans(rigid::RotZ(0.8), Eigen::Vector3d(-3, 4, 7));
  EXPECT_TRUE((T.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() < kTol);
}

TEST(RpToTrans, BlocksHoldRandP) {
  Eigen::Matrix3d R = rigid::RotY(-0.4) * rigid::RotX(1.3);
  Eigen::Vector3d p(0.5, -2, 9);
  Eigen::Matrix4d T = rigid::RpToTrans(R, p);
  EXPECT_TRUE((T.block<3, 3>(0, 0) - R).norm() < kTol);
  EXPECT_TRUE((T.block<3, 1>(0, 3) - p).norm() < kTol);
}

TEST(RpToTrans, MovesPointByRotateThenShift) {
  // RotX(90deg), p = (0,0,1): point (0,1,0) -> (0,0,2)
  Eigen::Matrix4d T =
      rigid::RpToTrans(rigid::RotX(M_PI / 2), Eigen::Vector3d(0, 0, 1));
  Eigen::Vector4d x(0, 1, 0, 1);
  EXPECT_TRUE((T * x - Eigen::Vector4d(0, 0, 2, 1)).norm() < kTol);
}

// ---- TransToRp (MR 3.3.1) ----  returns {R, p}

// Expected values from the Modern Robotics library docstring for TransToRp.
TEST(TransToRp, MatchesModernRoboticsExample) {
  Eigen::Matrix4d T;
  // clang-format off
  T << 1, 0,  0, 0,
       0, 0, -1, 0,
       0, 1,  0, 3,
       0, 0,  0, 1;
  // clang-format on
  auto [R, p] = rigid::TransToRp(T);
  EXPECT_TRUE((R - rigid::RotX(M_PI / 2)).norm() < kTol);
  EXPECT_TRUE((p - Eigen::Vector3d(0, 0, 3)).norm() < kTol);
}

TEST(TransToRp, UndoesRpToTrans) {
  Eigen::Matrix3d R0 = rigid::RotZ(1.1) * rigid::RotY(-0.6);
  Eigen::Vector3d p0(4, -1, 2.5);
  auto [R, p] = rigid::TransToRp(rigid::RpToTrans(R0, p0));
  EXPECT_TRUE((R - R0).norm() < kTol);
  EXPECT_TRUE((p - p0).norm() < kTol);
}

TEST(TransToRp, RpToTransRebuildsT) {
  Eigen::Matrix4d T =
      rigid::RpToTrans(rigid::RotX(0.3), Eigen::Vector3d(7, 8, 9));
  auto [R, p] = rigid::TransToRp(T);
  EXPECT_TRUE((rigid::RpToTrans(R, p) - T).norm() < kTol);
}

// ---- TransInv (MR 3.3.1) ----

// Expected values from the Modern Robotics library docstring for TransInv.
TEST(TransInv, MatchesModernRoboticsExample) {
  Eigen::Matrix4d T, expected;
  // clang-format off
  T        << 1, 0,  0, 0,
              0, 0, -1, 0,
              0, 1,  0, 3,
              0, 0,  0, 1;
  expected << 1,  0, 0,  0,
              0,  0, 1, -3,
              0, -1, 0,  0,
              0,  0, 0,  1;
  // clang-format on
  EXPECT_TRUE((rigid::TransInv(T) - expected).norm() < kTol);
}

TEST(TransInv, TimesOriginalIsIdentity) {
  Eigen::Matrix4d T = rigid::RpToTrans(rigid::RotZ(0.9) * rigid::RotX(-0.4),
                                       Eigen::Vector3d(2, -5, 1.5));
  EXPECT_TRUE((rigid::TransInv(T) * T - Eigen::Matrix4d::Identity()).norm() <
              kTol);
  EXPECT_TRUE((T * rigid::TransInv(T) - Eigen::Matrix4d::Identity()).norm() <
              kTol);
}

TEST(TransInv, PositionIsNotJustMinusP) {
  // rotation is not identity, so -p alone would be wrong
  Eigen::Vector3d p(1, 2, 3);
  Eigen::Matrix4d T = rigid::RpToTrans(rigid::RotZ(M_PI / 2), p);
  auto [Rinv, pinv] = rigid::TransToRp(rigid::TransInv(T));
  EXPECT_FALSE((pinv + p).norm() < kTol);
}

TEST(TransInv, InverseOfInverseIsOriginal) {
  Eigen::Matrix4d T =
      rigid::RpToTrans(rigid::RotY(1.7), Eigen::Vector3d(-0.3, 0.8, 6));
  EXPECT_TRUE((rigid::TransInv(rigid::TransInv(T)) - T).norm() < kTol);
}

TEST(isSE3, AcceptsValidTransformWithNonzeroP) {
  Eigen::Matrix4d T = rigid::RpToTrans(rigid::RotZ(0.7) * rigid::RotX(1.2),
                                       Eigen::Vector3d(3, -2, 5));
  EXPECT_TRUE(rigid::isSE3(T));
}

TEST(isSE3, AcceptsIdentity) {
  EXPECT_TRUE(rigid::isSE3(Eigen::Matrix4d::Identity()));
}

TEST(isSE3, RejectsBadBottomRow) {
  Eigen::Matrix4d T =
      rigid::RpToTrans(rigid::RotY(0.4), Eigen::Vector3d(1, 2, 3));
  T(3, 0) = 0.5;
  EXPECT_FALSE(rigid::isSE3(T));
}

TEST(isSE3, RejectsBottomRightNotOne) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T(3, 3) = 2;
  EXPECT_FALSE(rigid::isSE3(T));
}

TEST(isSE3, RejectsScaledRotation) {
  Eigen::Matrix4d T = rigid::RpToTrans(2.0 * Eigen::Matrix3d::Identity(),
                                       Eigen::Vector3d(0, 0, 1));
  EXPECT_FALSE(rigid::isSE3(T));
}

TEST(isSE3, RejectsReflection) {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  R(2, 2) = -1; // orthogonal but det = -1
  Eigen::Matrix4d T = rigid::RpToTrans(R, Eigen::Vector3d::Zero());
  EXPECT_FALSE(rigid::isSE3(T));
}

// ---- Adjoint (MR 3.3.2) ----

// Turntable centred at (2, 0, 0), spinning at 1 rad/s about z.
TEST(Adjoint, TurntableExample) {
  Eigen::Matrix4d T =
      rigid::RpToTrans(Eigen::Matrix3d::Identity(), Eigen::Vector3d(2, 0, 0));
  rigid::Vec6 Vb, expected;
  Vb << 0, 0, 1, 0, 0, 0;
  expected << 0, 0, 1, 0, -2, 0;
  EXPECT_TRUE((rigid::Adjoint(T) * Vb - expected).norm() < kTol);
}

// Expected values from the Modern Robotics library docstring for Adjoint.
TEST(Adjoint, MatchesModernRoboticsExample) {
  Eigen::Matrix4d T;
  rigid::Mat6 expected;
  // clang-format off
  T << 1, 0,  0, 0,
       0, 0, -1, 0,
       0, 1,  0, 3,
       0, 0,  0, 1;
  expected << 1, 0,  0, 0, 0,  0,
              0, 0, -1, 0, 0,  0,
              0, 1,  0, 0, 0,  0,
              0, 0,  3, 1, 0,  0,
              3, 0,  0, 0, 0, -1,
              0, 0,  0, 0, 1,  0;
  // clang-format on
  EXPECT_TRUE((rigid::Adjoint(T) - expected).norm() < kTol);
}

TEST(Adjoint, IdentityTransformChangesNothing) {
  EXPECT_TRUE((rigid::Adjoint(Eigen::Matrix4d::Identity()) -
               rigid::Mat6::Identity())
                  .norm() < kTol);
}

// Changing frames twice is the same as changing once with the product.
TEST(Adjoint, ProductOfTransforms) {
  Eigen::Matrix4d T1 = rigid::RpToTrans(rigid::RotZ(0.9) * rigid::RotX(-0.4),
                                        Eigen::Vector3d(2, -5, 1.5));
  Eigen::Matrix4d T2 =
      rigid::RpToTrans(rigid::RotY(1.7), Eigen::Vector3d(-0.3, 0.8, 6));
  EXPECT_TRUE((rigid::Adjoint(T1) * rigid::Adjoint(T2) -
               rigid::Adjoint(T1 * T2))
                  .norm() < kTol);
}

// Going to the other frame and back gives the same twist.
TEST(Adjoint, InverseUndoesIt) {
  Eigen::Matrix4d T = rigid::RpToTrans(rigid::RotZ(0.9) * rigid::RotX(-0.4),
                                       Eigen::Vector3d(2, -5, 1.5));
  EXPECT_TRUE((rigid::Adjoint(rigid::TransInv(T)) * rigid::Adjoint(T) -
               rigid::Mat6::Identity())
                  .norm() < kTol);
}

// ---- ForceToWrench (MR 3.4) ----

// Pushing a door 2 m from its hinge, which is at the origin.
TEST(ForceToWrench, DoorExample) {
  rigid::Vec6 expected;
  expected << 0, 0, 6, 0, 3, 0;
  EXPECT_TRUE((rigid::ForceToWrench(Eigen::Vector3d(2, 0, 0),
                                    Eigen::Vector3d(0, 3, 0)) -
               expected)
                  .norm() < kTol);
}

// Pushing straight at the hinge does not turn the door.
TEST(ForceToWrench, ForceThroughOriginHasNoMoment) {
  rigid::Vec6 expected;
  expected << 0, 0, 0, -4, 0, 0;
  EXPECT_TRUE((rigid::ForceToWrench(Eigen::Vector3d(2, 0, 0),
                                    Eigen::Vector3d(-4, 0, 0)) -
               expected)
                  .norm() < kTol);
}

// Sliding the contact point along the force's own line changes nothing.
TEST(ForceToWrench, AnyPointOnTheLineOfForceGivesTheSameWrench) {
  Eigen::Vector3d r(1, -2, 0.5), f(3, 1, -2);
  rigid::Vec6 F = rigid::ForceToWrench(r, f);
  EXPECT_GT(F.head<3>().norm(), kTol);
  EXPECT_TRUE((F - rigid::ForceToWrench(r + 1.7 * f, f)).norm() < kTol);
}

// ---- Power (MR 3.4) ----

// The 3 N door push, with the door swinging at 2 rad/s: 3 N * 4 m/s = 12 W.
TEST(Power, DoorExample) {
  rigid::Vec6 V;
  V << 0, 0, 2, 0, 0, 0;
  rigid::Vec6 F = rigid::ForceToWrench(Eigen::Vector3d(2, 0, 0),
                                       Eigen::Vector3d(0, 3, 0));
  EXPECT_NEAR(rigid::Power(V, F), 12, kTol);
}

// A force at right angles to the motion adds no energy.
TEST(Power, SidewaysForceGivesZero) {
  rigid::Vec6 V, F;
  V << 0, 0, 0, 2, 0, 0;
  F << 0, 0, 0, 0, 5, 0;
  EXPECT_NEAR(rigid::Power(V, F), 0, kTol);
}

// Same answer as force dot velocity at the point where the force acts.
TEST(Power, MatchesForceTimesVelocityOfThePoint) {
  Eigen::Vector3d r(1, -2, 0.5), f(3, 1, -2);
  Eigen::Vector3d w(0.4, -1.1, 0.9), v(-2, 0.3, 1.5);
  rigid::Vec6 V;
  V << w, v;
  Eigen::Vector3d pointVelocity = v + w.cross(r);
  EXPECT_NEAR(rigid::Power(V, rigid::ForceToWrench(r, f)),
              f.dot(pointVelocity), kTol);
}

// ---- ChangeWrenchFrame (MR 3.4) ----

// The door push seen from the handle: the force acts at the origin, no moment.
TEST(ChangeWrenchFrame, DoorHingeToHandle) {
  Eigen::Matrix4d Tab =
      rigid::RpToTrans(Eigen::Matrix3d::Identity(), Eigen::Vector3d(2, 0, 0));
  rigid::Vec6 Fa, expected;
  Fa << 0, 0, 6, 0, 3, 0;
  expected << 0, 0, 0, 0, 3, 0;
  EXPECT_TRUE((rigid::ChangeWrenchFrame(Tab, Fa) - expected).norm() < kTol);
}

// The same push on the same motion gives the same power in every frame.
TEST(ChangeWrenchFrame, PowerIsTheSameInBothFrames) {
  Eigen::Matrix4d Tab = rigid::RpToTrans(rigid::RotZ(0.9) * rigid::RotX(-0.4),
                                         Eigen::Vector3d(2, -5, 1.5));
  rigid::Vec6 Vb, Fa;
  Vb << 0.4, -1.1, 0.9, -2, 0.3, 1.5;
  Fa << 1, 4, -2, 3, 1, -6;
  rigid::Vec6 Va = rigid::Adjoint(Tab) * Vb;
  rigid::Vec6 Fb = rigid::ChangeWrenchFrame(Tab, Fa);
  EXPECT_NEAR(rigid::Power(Va, Fa), rigid::Power(Vb, Fb), kTol);
}

// Rebuilding the wrench from r and f written in {b} gives the same answer.
TEST(ChangeWrenchFrame, MatchesForceToWrenchInTheNewFrame) {
  Eigen::Matrix3d R = rigid::RotY(1.7) * rigid::RotZ(-0.6);
  Eigen::Vector3d p(-0.3, 0.8, 6), ra(1, -2, 0.5), fa(3, 1, -2);
  Eigen::Vector3d rb = R.transpose() * (ra - p), fb = R.transpose() * fa;
  EXPECT_TRUE((rigid::ChangeWrenchFrame(rigid::RpToTrans(R, p),
                                        rigid::ForceToWrench(ra, fa)) -
               rigid::ForceToWrench(rb, fb))
                  .norm() < kTol);
}

// Going to the other frame and back gives the same wrench.
TEST(ChangeWrenchFrame, InverseUndoesIt) {
  Eigen::Matrix4d Tab = rigid::RpToTrans(rigid::RotZ(0.9) * rigid::RotX(-0.4),
                                         Eigen::Vector3d(2, -5, 1.5));
  rigid::Vec6 Fa;
  Fa << 1, 4, -2, 3, 1, -6;
  rigid::Vec6 Fb = rigid::ChangeWrenchFrame(Tab, Fa);
  EXPECT_TRUE((rigid::ChangeWrenchFrame(rigid::TransInv(Tab), Fb) - Fa).norm() <
              kTol);
}
