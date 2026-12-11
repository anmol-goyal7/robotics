#pragma once

#include <Eigen/Dense>
#include <utility>

namespace rigid {
Eigen::Matrix3d RotX(double theta);
Eigen::Matrix3d RotY(double theta);
Eigen::Matrix3d RotZ(double theta);
Eigen::Matrix3d RotInv(const Eigen::Matrix3d &R);
std::pair<double, Eigen::Vector3d> AxisAng3(const Eigen::Vector3d &expc3);
bool isSO3(const Eigen::Matrix3d &R, double tol = 1e-9);
Eigen::Matrix3d MatrixExp3(const Eigen::Matrix3d &so3mat);
Eigen::Matrix3d MatrixLog3(const Eigen::Matrix3d &R);
} // namespace rigid
