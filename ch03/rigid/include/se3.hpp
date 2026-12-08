#pragma once

#include <Eigen/Dense>

// se(3) / twists - MR 3.3.2
//
// TODO (you write these, declarations included):
//   1. VecTose3: 6-vector V = (w, v) -> 4x4 [V]
//        top-left 3x3 = [w] (use skew), top-right 3x1 = v, bottom row = 0 0 0 0
//   2. se3ToVec: 4x4 [V] -> 6-vector (w, v)   (inverse of VecTose3; use unskew)
//
// Worked example: V = (0,0,2, 1,0,0)
//   [V] = | 0 -2  0  1 |
//         | 2  0  0  0 |
//         | 0  0  0  0 |
//         | 0  0  0  0 |
//
// Before coding: why is the bottom row of [V] all zeros when T's is (0 0 0 1)?

namespace rigid {
using Vec6 = Eigen::Matrix<double, 6, 1>;

Eigen::Matrix4d VecTose3(const Vec6 &se3);
Vec6 se3ToVec(const Eigen::Matrix4d &se3mat);

} // namespace rigid
