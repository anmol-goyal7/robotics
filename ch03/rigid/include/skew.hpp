#pragma once

#include <Eigen/Dense>

namespace rigid {
Eigen::Matrix3d skew(const Eigen::Vector3d &w);
Eigen::Vector3d unskew(const Eigen::Matrix3d &S);
} // namespace rigid
