// Same motion, two frames: V_s = Adjoint(T_sb) * V_b
//
// A disc {b} spins while drifting past a fixed frame {s}. The cyan arrow is the
// linear part of the body twist, the orange arrow the linear part of the
// spatial twist: the velocity of the point of the (extended) disc currently at
// the {s} origin.
#include "se3.hpp"
#include "so3.hpp"
#include "viewer.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

using Eigen::Matrix3d;
using Eigen::Matrix4d;
using Eigen::Vector3d;

constexpr double kMove = 10.0;  // moving part of the cycle [s]
constexpr double kCycle = 12.0; // then frozen until here
constexpr double kU = 0.8;      // drift along x_s [m/s]
constexpr double kW = 1.5;      // spin about z [rad/s]
constexpr double kArrow = 0.45; // arrow metres per m/s, same for both arrows
constexpr double kOrbitDeg = 12.0;

const Vector3d kMarker{0.62, 0, 0.07}; // orange box in {b}, see adjoint.xml

Matrix4d pose(double t) {
  return rigid::RpToTrans(rigid::RotZ(kW * t),
                          Vector3d(-4.0 + kU * t, 1.5, 0.06));
}

rigid::Vec6 bodyTwist(const Matrix4d &T) {
  auto [R, p] = rigid::TransToRp(T);
  rigid::Vec6 V;
  V << Vector3d(0, 0, kW), R.transpose() * Vector3d(kU, 0, 0);
  return V;
}

// [V_s] = Tdot * T^-1, with Tdot from central differences.
rigid::Vec6 spatialTwistNumeric(double t) {
  constexpr double h = 1e-5;
  Matrix4d Tdot = (pose(t + h) - pose(t - h)) / (2 * h);
  return rigid::se3ToVec(Tdot * rigid::TransInv(pose(t)));
}

void sphere(mjvScene *scn, const Vector3d &p, double r, const float rgba[4],
            const char *label = nullptr) {
  mjvGeom *g = viewer::addGeom(scn);
  if (!g)
    return;
  double size[3] = {r, 0, 0};
  mjv_initGeom(g, mjGEOM_SPHERE, size, p.data(), nullptr, rgba);
  if (label)
    std::strncpy(g->label, label, sizeof(g->label) - 1);
}

void connector(mjvScene *scn, int type, double width, const Vector3d &from,
               const Vector3d &to, const float rgba[4]) {
  mjvGeom *g = viewer::addGeom(scn);
  if (!g)
    return;
  mjv_initGeom(g, type, nullptr, nullptr, nullptr, rgba);
  mjv_connector(g, type, width, from.data(), to.data());
  // MuJoCo 4.0.1 draws arrows at half of size[2]; without this the head stops
  // midway between from and to.
  if (type == mjGEOM_ARROW)
    g->size[2] *= 2;
}

void pushIfMoved(std::vector<Vector3d> &trail, const Vector3d &p) {
  if (trail.empty() || (trail.back() - p).norm() > 1e-3)
    trail.push_back(p);
}

} // namespace

int main(int argc, char **argv) {
  viewer::Options opts;
  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    if (arg == "--record" && i + 1 < argc) {
      opts.autoRecordPath = argv[++i];
    } else if (arg == "--seconds" && i + 1 < argc) {
      opts.durationSec = std::atof(argv[++i]);
    } else {
      std::fprintf(stderr, "usage: %s [--record <path>] [--seconds <n>]\n",
                   argv[0]);
      return 2;
    }
  }
  opts.camera = true;
  opts.lookat[0] = 0.0;
  opts.lookat[1] = 0.3;
  opts.lookat[2] = 0.0;
  opts.distance = 22.7;
  opts.azimuth = 90.0;
  opts.elevation = -45.0;
  // Three quarters of a sine over the motion: the sweep is momentarily at rest
  // exactly when the picture freezes.
  opts.orbitAmplitudeDeg = kOrbitDeg;
  opts.orbitPeriodSec = kMove * 4.0 / 3.0;

  char err[1000];
  mjModel *m = mj_loadXML(ADJOINT_XML_PATH, nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "load error: %s\n", err);
    return 1;
  }
  mjData *d = mj_makeData(m);
  const int disc = mj_name2id(m, mjOBJ_BODY, "disc");
  if (disc < 0) {
    std::fprintf(stderr, "body disc not found\n");
    return 1;
  }

  int cycle = -1;
  long checked = 0;
  double maxErr = 0.0, maxPoseErr = 0.0;
  Matrix4d T = pose(0);
  rigid::Vec6 Vb = bodyTwist(T), Vs = rigid::Adjoint(T) * Vb;
  std::vector<Vector3d> trail;

  viewer::run(
      m, d,
      [&](double t, bool) {
        int c = static_cast<int>(t / kCycle);
        if (c != cycle) {
          cycle = c;
          trail.clear();
        }
        double tc = std::fmod(t, kCycle);
        bool moving = tc < kMove;
        double tm = std::min(tc, kMove);

        // The viewer reads opts every frame; zero amplitude leaves the camera
        // where it is.
        opts.orbitAmplitudeDeg = moving ? kOrbitDeg : 0.0;

        T = pose(tm);
        Vb = bodyTwist(T);
        Vs = rigid::Adjoint(T) * Vb;
        if (moving) {
          maxErr = std::max(
              maxErr, (Vs - spatialTwistNumeric(tm)).cwiseAbs().maxCoeff());
          ++checked;
        }

        double half = 0.5 * kW * tm;
        const double q[7] = {T(0, 3),        T(1, 3), T(2, 3),
                             std::cos(half), 0,       0,
                             std::sin(half)};
        std::copy(q, q + 7, d->qpos);
      },
      [&](mjvScene *scn) {
        const float cyan[4] = {.1f, .9f, 1.f, 1.f};
        const float orange[4] = {1.f, .55f, .1f, 1.f};
        const float faintOrange[4] = {1.f, .7f, .35f, .08f};
        const float faintLine[4] = {.8f, .8f, .8f, .3f};
        const float clear[4] = {1.f, 1.f, 1.f, 0.f}; // label anchors

        auto [R, p] = rigid::TransToRp(T);

        // The drawn disc must be at the pose the twists were computed from.
        Eigen::Map<const Vector3d> xpos(d->xpos + 3 * disc);
        Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> xmat(
            d->xmat + 9 * disc);
        maxPoseErr = std::max({maxPoseErr, (xpos - p).cwiseAbs().maxCoeff(),
                               (xmat - R).cwiseAbs().maxCoeff()});

        pushIfMoved(trail, p + R * kMarker);
        for (const Vector3d &v : trail)
          sphere(scn, v, 0.03, faintOrange);

        const Vector3d s0(0, 0, 0.1);
        const Vector3d b0 = p + Vector3d(0, 0, 0.16);
        connector(scn, mjGEOM_CAPSULE, 0.012, s0, p, faintLine);

        const Vector3d vb = R * Vb.tail<3>();
        const Vector3d vs = Vs.tail<3>();
        const Vector3d bTip = b0 + kArrow * vb;
        const Vector3d sTip = s0 + kArrow * vs;
        connector(scn, mjGEOM_ARROW, 0.06, b0, bTip, cyan);
        connector(scn, mjGEOM_ARROW, 0.06, s0, sTip, orange);

        sphere(scn, p + Vector3d(0.85, 0, 0.1), 0.01, clear, "v_b");
        sphere(scn, sTip + 0.25 * vs.normalized(), 0.01, clear, "v_s");
        sphere(scn, {-0.35, -0.35, 0.05}, 0.01, clear, "{s}");
        sphere(scn, p + Vector3d(0, 1.0, 0), 0.01, clear, "{b}");
        sphere(scn, {-0.75, 3.5, 0}, 0.01, clear, "same motion, two frames");
      },
      opts, "same motion, two frames");

  std::printf("max |Ad(T) V_b - Tdot T^-1| = %.3g (%ld frames)\n", maxErr,
              checked);
  std::printf("max |T - MuJoCo| = %.3g\n", maxPoseErr);
  mj_deleteData(d);
  mj_deleteModel(m);
  return maxErr < 1e-5 ? 0 : 1;
}
