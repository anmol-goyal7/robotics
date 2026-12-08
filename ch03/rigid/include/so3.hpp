#pragma once

#include <Eigen/Dense>

namespace rigid {
Eigen::Matrix3d RotX(double theta);
Eigen::Matrix3d RotY(double theta);
Eigen::Matrix3d RotZ(double theta);
bool isSO3(const Eigen::Matrix3d &R, double tol = 1e-9);
// Rodrigues: so3mat = [w]*theta -> R = e^([w]theta)
Eigen::Matrix3d MatrixExp3(const Eigen::Matrix3d &so3mat);
} // namespace rigid
