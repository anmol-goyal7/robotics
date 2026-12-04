#pragma once

#include <Eigen/Dense>

namespace rigid {
Eigen::Matrix3d RotX(double theta);
Eigen::Matrix3d RotY(double theta);
Eigen::Matrix3d RotZ(double theta);
bool isSO3(const Eigen::Matrix3d &R, double tol = 1e-9);
} // namespace rigid
