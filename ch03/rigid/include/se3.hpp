#pragma once

#include <Eigen/Dense>
#include <utility>

namespace rigid {
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;
bool isSE3(const Eigen::Matrix4d &T, double tol = 1e-9);
Eigen::Matrix4d VecTose3(const Vec6 &se3);
Vec6 se3ToVec(const Eigen::Matrix4d &se3mat);

Eigen::Matrix4d RpToTrans(const Eigen::Matrix3d &R, const Eigen::Vector3d &p);
std::pair<Eigen::Matrix3d, Eigen::Vector3d> TransToRp(const Eigen::Matrix4d &T);
Eigen::Matrix4d TransInv(const Eigen::Matrix4d &T);

Mat6 Adjoint(const Eigen::Matrix4d &T);

Vec6 ForceToWrench(const Eigen::Vector3d &r, const Eigen::Vector3d &f);
double Power(const Vec6 &V, const Vec6 &F);
Vec6 ChangeWrenchFrame(const Eigen::Matrix4d &Tab, const Vec6 &Fa);
} // namespace rigid
