#include "se3.hpp"

#include "skew.hpp"
#include "so3.hpp"

namespace rigid {

bool isSE3(const Eigen::Matrix4d &T, double tol) {
	Eigen::Matrix3d R = T.block<3, 3>(0, 0);
	Eigen::RowVector4d bottom(0, 0, 0, 1);
	return isSO3(R, tol) && (T.row(3) - bottom).norm() < tol;
}

Eigen::Matrix4d VecTose3(const Vec6 &se3) {
	Eigen::Matrix4d se3mat = Eigen::Matrix4d::Zero();
	Eigen::Vector3d w = se3.head<3>();
	Eigen::Vector3d v = se3.tail<3>();
	se3mat.block<3, 3>(0, 0) = skew(w);
	se3mat.block<3, 1>(0, 3) = v;
	return se3mat;
}

Vec6 se3ToVec(const Eigen::Matrix4d &se3mat) {
	Eigen::Vector3d w = unskew(se3mat.block<3, 3>(0, 0));
	Eigen::Vector3d v = se3mat.block<3, 1>(0, 3);
	Vec6 V;
	V << w, v;
	return V;
}

Eigen::Matrix4d RpToTrans(const Eigen::Matrix3d &R, const Eigen::Vector3d &p) {
	Eigen::Matrix4d T = Eigen::Matrix4d::Zero();
	T(3, 3) = 1;

	T.block<3, 3>(0, 0) = R;
	T.block<3, 1>(0, 3) = p;

	return T;
}

std::pair<Eigen::Matrix3d, Eigen::Vector3d> TransToRp(const Eigen::Matrix4d &T) {
	Eigen::Matrix3d R = T.block<3, 3>(0, 0);
	Eigen::Vector3d p = T.block<3, 1>(0, 3);

	return {R, p};
}

Eigen::Matrix4d TransInv(const Eigen::Matrix4d &T) {
	Eigen::Matrix3d R = T.block<3, 3>(0, 0);
	Eigen::Vector3d p = T.block<3, 1>(0, 3);
	Eigen::Matrix3d Rt = RotInv(R);

	return RpToTrans(Rt, -Rt * p);
}

Mat6 Adjoint(const Eigen::Matrix4d &T) {
	Mat6 AdT = Mat6::Zero();
	auto [R, p] = TransToRp(T);

	AdT.block<3, 3>(0, 0) = R;
	AdT.block<3, 3>(3, 0) = skew(p) * R;
	AdT.block<3, 3>(3, 3) = R;

	return AdT;
}

Vec6 ForceToWrench(const Eigen::Vector3d &r, const Eigen::Vector3d &f) {
	Vec6 F = Vec6::Zero();
	Eigen::Vector3d m;
	m = r.cross(f);
	F << m, f;

	return F;
}

double Power(const Vec6 &V, const Vec6 &F) {
	return V.dot(F);
}

Vec6 ChangeWrenchFrame(const Eigen::Matrix4d &Tab, const Vec6 &Fa) {
	return Adjoint(Tab).transpose() * Fa;
}
} // namespace rigid
