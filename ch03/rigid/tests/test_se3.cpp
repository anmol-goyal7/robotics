#include <gtest/gtest.h>

#include <Eigen/Dense>

#include "se3.hpp"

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
