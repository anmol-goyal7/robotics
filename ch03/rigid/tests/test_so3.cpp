#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Dense>

#include "skew.hpp"
#include "so3.hpp"

namespace {

constexpr double kTol = 1e-9;

bool near(const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
  return (a - b).norm() < kTol;
}

const double kAngles[] = {0.0, M_PI / 6, M_PI / 2, -M_PI / 4};

} // namespace

TEST(SO3, RotXIsValidRotation) {
  for (double t : kAngles)
    EXPECT_TRUE(rigid::isSO3(rigid::RotX(t))) << "theta=" << t;
}

TEST(SO3, RotYIsValidRotation) {
  for (double t : kAngles)
    EXPECT_TRUE(rigid::isSO3(rigid::RotY(t))) << "theta=" << t;
}

TEST(SO3, RotZIsValidRotation) {
  for (double t : kAngles)
    EXPECT_TRUE(rigid::isSO3(rigid::RotZ(t))) << "theta=" << t;
}

TEST(SO3, ReflectionIsRejected) {
  const Eigen::Matrix3d mirror = Eigen::Vector3d(1.0, 1.0, -1.0).asDiagonal();
  EXPECT_FALSE(rigid::isSO3(mirror));
}

TEST(SO3, NonOrthogonalIsRejected) {
  const Eigen::Matrix3d scaled = 2.0 * Eigen::Matrix3d::Identity();
  EXPECT_FALSE(rigid::isSO3(scaled));
}

// Right-hand rule, cyclic order x -> y -> z -> x.
TEST(SO3, RotZCyclicXtoY) {
  EXPECT_TRUE(near(rigid::RotZ(M_PI / 2) * Eigen::Vector3d::UnitX(),
                   Eigen::Vector3d::UnitY()));
}

TEST(SO3, RotXCyclicYtoZ) {
  EXPECT_TRUE(near(rigid::RotX(M_PI / 2) * Eigen::Vector3d::UnitY(),
                   Eigen::Vector3d::UnitZ()));
}

TEST(SO3, RotYCyclicZtoX) {
  EXPECT_TRUE(near(rigid::RotY(M_PI / 2) * Eigen::Vector3d::UnitZ(),
                   Eigen::Vector3d::UnitX()));
}

// 3D rotations about different axes do not commute.
TEST(SO3, RotationsDoNotCommute) {
  const Eigen::Matrix3d xy = rigid::RotX(M_PI / 2) * rigid::RotY(M_PI / 2);
  const Eigen::Matrix3d yx = rigid::RotY(M_PI / 2) * rigid::RotX(M_PI / 2);
  EXPECT_GT((xy - yx).norm(), 1e-6);
}

// Product of rotations stays in SO(3) (closure).
TEST(SO3, ProductIsValidRotation) {
  EXPECT_TRUE(
      rigid::isSO3(rigid::RotX(0.3) * rigid::RotY(-1.1) * rigid::RotZ(2.0)));
}

namespace {
bool nearM(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b,
           double tol = kTol) {
  return (a - b).norm() < tol;
}
} // namespace

TEST(MatrixExp3, ZeroGivesIdentity) {
  EXPECT_TRUE(nearM(rigid::MatrixExp3(Eigen::Matrix3d::Zero()),
                    Eigen::Matrix3d::Identity()));
}

TEST(MatrixExp3, ZAxisQuarterTurnMatchesRotZ) {
  const Eigen::Matrix3d so3 =
      rigid::skew(Eigen::Vector3d(0, 0, 1)) * (M_PI / 2);
  EXPECT_TRUE(nearM(rigid::MatrixExp3(so3), rigid::RotZ(M_PI / 2)));
}

TEST(MatrixExp3, XAxisMatchesRotX) {
  const Eigen::Matrix3d so3 = rigid::skew(Eigen::Vector3d(1, 0, 0)) * 0.7;
  EXPECT_TRUE(nearM(rigid::MatrixExp3(so3), rigid::RotX(0.7)));
}

TEST(MatrixExp3, ResultIsValidRotation) {
  const Eigen::Matrix3d so3 =
      rigid::skew(Eigen::Vector3d(1, 2, 3).normalized()) * 1.1;
  EXPECT_TRUE(rigid::isSO3(rigid::MatrixExp3(so3)));
}

// Expected values from the Modern Robotics library docstring for MatrixExp3.
TEST(MatrixExp3, MatchesModernRoboticsExample) {
  Eigen::Matrix3d so3, expected;
  // clang-format off
  so3 <<  0, -3,  2,
          3,  0, -1,
         -2,  1,  0;
  expected << -0.69492056,  0.71352099,  0.08929286,
              -0.19200697, -0.30378504,  0.93319235,
               0.69297817,  0.63134970,  0.34810748;
  // clang-format on
  EXPECT_TRUE(nearM(rigid::MatrixExp3(so3), expected, 1e-6));
}

TEST(MatrixLog3, IdentityGivesZero) {
  EXPECT_TRUE(nearM(rigid::MatrixLog3(Eigen::Matrix3d::Identity()),
                    Eigen::Matrix3d::Zero()));
}

TEST(MatrixLog3, InvertsMatrixExp3GeneralCase) {
  const double thetas[] = {0.3, 1.0, 2.0, 3.0};
  for (double th : thetas) {
    const Eigen::Matrix3d so3 =
        rigid::skew(Eigen::Vector3d(1, -2, 0.5).normalized()) * th;
    EXPECT_TRUE(nearM(rigid::MatrixLog3(rigid::MatrixExp3(so3)), so3, 1e-7))
        << "theta=" << th;
  }
}

// theta = pi: the axis sign is ambiguous, so check the round trip R -> log ->
// exp -> R.
TEST(MatrixLog3, HalfTurnRoundTrips) {
  const Eigen::Matrix3d Rs[] = {rigid::RotX(M_PI), rigid::RotY(M_PI),
                                rigid::RotZ(M_PI)};
  for (const auto &R : Rs) {
    EXPECT_TRUE(nearM(rigid::MatrixExp3(rigid::MatrixLog3(R)), R, 1e-7));
  }
}

// Expected values from the Modern Robotics library docstring for MatrixLog3.
TEST(MatrixLog3, MatchesModernRoboticsExample) {
  Eigen::Matrix3d R, expected;
  // clang-format off
  R << 0, 0, 1,
       1, 0, 0,
       0, 1, 0;
  expected <<           0, -1.20919958,  1.20919958,
               1.20919958,           0, -1.20919958,
              -1.20919958,  1.20919958,           0;
  // clang-format on
  EXPECT_TRUE(nearM(rigid::MatrixLog3(R), expected, 1e-6));
}

// ---- RotInv (MR 3.2.1) ----

TEST(RotInv, TimesOriginalIsIdentity) {
  Eigen::Matrix3d R = rigid::RotZ(M_PI / 3) * rigid::RotX(-M_PI / 5);
  EXPECT_TRUE(nearM(rigid::RotInv(R) * R, Eigen::Matrix3d::Identity(), kTol));
  EXPECT_TRUE(nearM(R * rigid::RotInv(R), Eigen::Matrix3d::Identity(), kTol));
}

TEST(RotInv, UndoesRotZ) {
  for (double t : kAngles) {
    EXPECT_TRUE(nearM(rigid::RotInv(rigid::RotZ(t)), rigid::RotZ(-t), kTol));
  }
}

TEST(RotInv, ResultIsValidRotation) {
  Eigen::Matrix3d R = rigid::RotY(0.7) * rigid::RotZ(1.1);
  EXPECT_TRUE(rigid::isSO3(rigid::RotInv(R)));
}

// Expected values from the Modern Robotics library docstring for RotInv.
TEST(RotInv, MatchesModernRoboticsExample) {
  Eigen::Matrix3d R, expected;
  // clang-format off
  R        << 0, 0, 1,
              1, 0, 0,
              0, 1, 0;
  expected << 0, 1, 0,
              0, 0, 1,
              1, 0, 0;
  // clang-format on
  EXPECT_TRUE(nearM(rigid::RotInv(R), expected, kTol));
}

// ---- AxisAng3 (MR 3.2.3) ----  returns {theta, axis}

// Expected values from the Modern Robotics library docstring for AxisAng3.
TEST(AxisAng3, MatchesModernRoboticsExample) {
  auto [theta, axis] = rigid::AxisAng3(Eigen::Vector3d(1, 2, 3));
  EXPECT_NEAR(theta, 3.7416573867739413, 1e-9);
  EXPECT_TRUE((axis - Eigen::Vector3d(0.26726124, 0.53452248, 0.80178373))
                  .norm() < 1e-6);
}

TEST(AxisAng3, AxisIsUnitLength) {
  auto [theta, axis] = rigid::AxisAng3(Eigen::Vector3d(2, -1, 2));
  EXPECT_NEAR(theta, 3.0, kTol);
  EXPECT_NEAR(axis.norm(), 1.0, kTol);
}

TEST(AxisAng3, AxisTimesThetaRebuildsInput) {
  Eigen::Vector3d expc3(-0.4, 1.3, 0.25);
  auto [theta, axis] = rigid::AxisAng3(expc3);
  EXPECT_TRUE(near(axis * theta, expc3));
}

TEST(AxisAng3, ZeroInputGivesZeroAngleAndNoNaN) {
  auto [theta, axis] = rigid::AxisAng3(Eigen::Vector3d::Zero());
  EXPECT_EQ(theta, 0.0);
  EXPECT_TRUE(axis.allFinite());
}

TEST(AxisAng3, AgreesWithMatrixLog3) {
  // rotate 1.2 rad about the unit axis (0, 0.6, 0.8)
  Eigen::Vector3d w(0, 0.6, 0.8);
  Eigen::Matrix3d R = rigid::MatrixExp3(rigid::skew(w * 1.2));
  auto [theta, axis] =
      rigid::AxisAng3(rigid::unskew(rigid::MatrixLog3(R)));
  EXPECT_NEAR(theta, 1.2, 1e-9);
  EXPECT_TRUE((axis - w).norm() < 1e-9);
}
