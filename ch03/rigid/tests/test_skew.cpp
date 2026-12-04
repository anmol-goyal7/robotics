#include <gtest/gtest.h>

#include <Eigen/Dense>

#include "skew.hpp"

namespace {

constexpr double kTol = 1e-12;

const Eigen::Vector3d kVecs[] = {
    Eigen::Vector3d(1.0, 2.0, 3.0),
    Eigen::Vector3d(-0.5, 0.0, 4.2),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(-3.1, -1.7, 0.9),
};

} // namespace

// [w]p must equal w x p for every w, p.
TEST(Skew, MatchesCrossProduct) {
  for (const auto &w : kVecs)
    for (const auto &p : kVecs)
      EXPECT_LT((rigid::skew(w) * p - w.cross(p)).norm(), kTol);
}

TEST(Skew, IsSkewSymmetric) {
  for (const auto &w : kVecs) {
    const Eigen::Matrix3d S = rigid::skew(w);
    EXPECT_LT((S + S.transpose()).norm(), kTol);
  }
}

TEST(Skew, DiagonalIsZero) {
  for (const auto &w : kVecs)
    EXPECT_EQ(rigid::skew(w).diagonal(), Eigen::Vector3d::Zero());
}

// w x w = 0: a vector does not move when spun about itself.
TEST(Skew, AxisIsInNullSpace) {
  for (const auto &w : kVecs)
    EXPECT_LT((rigid::skew(w) * w).norm(), kTol);
}

// z-spin moves a point on x toward +y.
TEST(Skew, UnitZSpinsXTowardY) {
  EXPECT_LT((rigid::skew(Eigen::Vector3d::UnitZ()) * Eigen::Vector3d::UnitX() -
             Eigen::Vector3d::UnitY())
                .norm(),
            kTol);
}

TEST(Unskew, InvertsSkew) {
  for (const auto &w : kVecs)
    EXPECT_LT((rigid::unskew(rigid::skew(w)) - w).norm(), kTol);
}

TEST(Unskew, ReadsPositiveEntries) {
  Eigen::Matrix3d S;
  // clang-format off
  S <<  0.0, -3.0,  2.0,
        3.0,  0.0, -1.0,
       -2.0,  1.0,  0.0;
  // clang-format on
  EXPECT_EQ(rigid::unskew(S), Eigen::Vector3d(1.0, 2.0, 3.0));
}
