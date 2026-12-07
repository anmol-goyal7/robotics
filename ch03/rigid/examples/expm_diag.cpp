#include <Eigen/Dense>
#include <cmath>
#include <iostream>

Eigen::Matrix2d Mt(const Eigen::Matrix2d &A, double t) {
  Eigen::Matrix2d M;
  M << 0, 0, 0, 0;

  M(0, 0) = std::exp(A(0, 0) * t);
  M(1, 1) = std::exp(A(1, 1) * t);
  return M;
}

int main() {
  Eigen::Matrix2d A;
  A << 2.0, 0.0,
       0.0, -3.0;

  Eigen::Vector2d x0;
  x0 << 1.0, 1.0;

  std::cout << A << "\n" << x0;

  std::cout << Mt(A, 0.5);
  return 0;
}
