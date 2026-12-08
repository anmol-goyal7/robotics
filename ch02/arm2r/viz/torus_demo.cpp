#include "arm2r.hpp"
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

constexpr double kL1 = 2.0, kL2 = 1.0;
constexpr double kMove = 4.0;
constexpr double kCycle = 6.0;
constexpr double kDeg = arm2r::kPi / 180.0;

const arm2r::Config2R kQa{170 * kDeg, 160 * kDeg};
const arm2r::Config2R kQb{-170 * kDeg, -150 * kDeg};

struct Vec3 {
  double x, y, z;
};

double dist(const Vec3 &a, const Vec3 &b) {
  return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) +
                   (a.z - b.z) * (a.z - b.z));
}

constexpr Vec3 kTorusC{0, -7, 2};
constexpr double kBigR = 2.0, kSmallR = 0.7;

Vec3 torusPoint(double th1, double th2) {
  double ring = kBigR + kSmallR * std::cos(th2);
  return {kTorusC.x + ring * std::cos(th1), kTorusC.y + ring * std::sin(th1),
          kTorusC.z + kSmallR * std::sin(th2)};
}

arm2r::Config2R lerpNaive(double s) {
  return {kQa.th1 + s * (kQb.th1 - kQa.th1), kQa.th2 + s * (kQb.th2 - kQa.th2)};
}

arm2r::Config2R lerpWrapped(double s) {
  return {kQa.th1 + s * arm2r::wrapToPi(kQb.th1 - kQa.th1),
          kQa.th2 + s * arm2r::wrapToPi(kQb.th2 - kQa.th2)};
}

void sphere(mjvScene *scn, const Vec3 &p, double r, const float rgba[4],
            const char *label = nullptr) {
  mjvGeom *g = viewer::addGeom(scn);
  if (!g)
    return;
  double size[3] = {r, 0, 0};
  double pos[3] = {p.x, p.y, p.z};
  mjv_initGeom(g, mjGEOM_SPHERE, size, pos, nullptr, rgba);
  if (label)
    std::strncpy(g->label, label, sizeof(g->label) - 1);
}

struct Arm {
  const char *site;
  const char *label;
  Vec3 base;
  int qpos0;
  float rgba[4];
  int siteId = -1;
  arm2r::Config2R q{};
  std::vector<Vec3> tipTrail{}, torusTrail{};
};

void pushIfMoved(std::vector<Vec3> &trail, const Vec3 &p) {
  if (trail.empty() || dist(trail.back(), p) > 1e-3)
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
  opts.lookat[1] = -2.0;
  opts.lookat[2] = 1.3;
  opts.distance = 37.5;
  opts.azimuth = -90.0;
  opts.elevation = -30.0;
  opts.orbitAmplitudeDeg = 15.0;
  opts.orbitPeriodSec = 12.0;

  char err[1000];
  mjModel *m = mj_loadXML(TORUS_XML_PATH, nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "load error: %s\n", err);
    return 1;
  }
  mjData *d = mj_makeData(m);

  Arm arms[2] = {
      {"a_tip", "naive", {-4, 0, 0.1}, 0, {1.f, .2f, .2f, 1.f}},
      {"b_tip", "wrapToPi", {4, 0, 0.1}, 2, {.2f, 1.f, .2f, 1.f}},
  };
  for (Arm &a : arms) {
    a.siteId = mj_name2id(m, mjOBJ_SITE, a.site);
    if (a.siteId < 0) {
      std::fprintf(stderr, "site %s not found\n", a.site);
      return 1;
    }
  }

  std::printf("cspaceDist(qa, qb) = %.4f rad\n", arm2r::cspaceDist(kQa, kQb));
  std::printf("naive turns:   j1 %.0f deg, j2 %.0f deg\n",
              (kQb.th1 - kQa.th1) / kDeg, (kQb.th2 - kQa.th2) / kDeg);
  std::printf("wrapped turns: j1 %.0f deg, j2 %.0f deg\n",
              arm2r::wrapToPi(kQb.th1 - kQa.th1) / kDeg,
              arm2r::wrapToPi(kQb.th2 - kQa.th2) / kDeg);

  int cycle = -1;
  double maxErr = 0.0;
  const float grid[4] = {.8f, .8f, .8f, .5f};

  viewer::run(
      m, d,
      [&](double t, bool) {
        int c = static_cast<int>(t / kCycle);
        if (c != cycle) {
          cycle = c;
          for (Arm &a : arms) {
            a.tipTrail.clear();
            a.torusTrail.clear();
          }
        }
        double s = std::min(std::fmod(t, kCycle) / kMove, 1.0);
        arms[0].q = lerpNaive(s);
        arms[1].q = lerpWrapped(s);
        for (const Arm &a : arms) {
          d->qpos[a.qpos0] = a.q.th1;
          d->qpos[a.qpos0 + 1] = a.q.th2;
        }
      },
      [&](mjvScene *scn) {
        for (int i = 0; i < 36; i++)
          for (int j = 0; j < 18; j++)
            sphere(scn,
                   torusPoint(i * 2 * arm2r::kPi / 36, j * 2 * arm2r::kPi / 18),
                   0.035, grid);
        const float white[4] = {1.f, 1.f, 1.f, 1.f};
        sphere(scn, {kTorusC.x, kTorusC.y, kTorusC.z + kSmallR + 0.6}, 0.01,
               white, "C-space: torus");

        for (Arm &a : arms) {
          arm2r::Vec2 fk = arm2r::fk2R(a.q, kL1, kL2);
          Vec3 tip{a.base.x + fk.x, a.base.y + fk.y, a.base.z};
          const double *p = d->site_xpos + 3 * a.siteId;
          maxErr = std::max(maxErr, dist(tip, {p[0], p[1], p[2]}));

          Vec3 onTorus = torusPoint(a.q.th1, a.q.th2);
          pushIfMoved(a.tipTrail, tip);
          pushIfMoved(a.torusTrail, onTorus);

          float faint[4] = {a.rgba[0], a.rgba[1], a.rgba[2], 0.6f};
          for (const Vec3 &v : a.tipTrail)
            sphere(scn, v, 0.04, faint);
          for (const Vec3 &v : a.torusTrail)
            sphere(scn, v, 0.07, faint);
          sphere(scn, onTorus, 0.16, a.rgba);
          sphere(scn, {a.base.x, a.base.y, a.base.z + 1.0}, 0.01, a.rgba,
                 a.label);
        }
      },
      opts, "2R C-space is a torus");

  std::printf("max |fk2R - MuJoCo| = %.3g m\n", maxErr);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
