#pragma once

#include <Eigen/Dense>

namespace rigid {
Eigen::Matrix3d RotX(double theta);
Eigen::Matrix3d RotY(double theta);
Eigen::Matrix3d RotZ(double theta);
Eigen::Matrix3d RotInv(const Eigen::Matrix3d &R);
bool isSO3(const Eigen::Matrix3d &R, double tol = 1e-9);
// Rodrigues: so3mat = [w]*theta -> R = e^([w]theta)
Eigen::Matrix3d MatrixExp3(const Eigen::Matrix3d &so3mat);
// Matrix log: R -> so3mat = [w]*theta, theta in [0, pi]
Eigen::Matrix3d MatrixLog3(const Eigen::Matrix3d &R);
} // namespace rigid
