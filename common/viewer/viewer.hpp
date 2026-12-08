// viewer.hpp — minimal header-only MuJoCo + GLFW viewer.
//
// Usage:
//   viewer::run(m, d,
//       [&](double t, bool paused) { /* write d->qpos etc. */ },
//       [&](mjvScene* scn) { if (mjvGeom* g = viewer::addGeom(scn)) { ... } });
//
// Each frame: onFrame(t, paused) -> mj_kinematics -> mjv_updateScene ->
// addGeoms(scn) -> mjr_render -> (optional) record -> swap.
// No mj_step is ever called: the caller owns the state, the viewer only draws
// it.
//
// Controls (as in MuJoCo's sample/basic.cc):
//   left drag   orbit          (shift: horizontal orbit)
//   right drag  pan            (shift: horizontal pan)
//   middle drag / scroll  zoom
//   Space       toggle pause (t freezes while paused; flag passed to onFrame)
//   R           toggle recording to ./out.mp4 via ffmpeg
//   Backspace   reset camera
//   Esc         quit
//
// Optional: pass a viewer::Options to run() for an initial camera, and/or for
// unattended offscreen rendering straight to a video file:
//   viewer::Options o;
//   o.camera = true; o.lookat[0] = 0; ... o.distance = 20; o.elevation = -30;
//   o.autoRecordPath = "out.mp4"; o.durationSec = 12;
//   viewer::run(m, d, onFrame, addGeoms, o);
// With autoRecordPath set, frames are rendered into MuJoCo's offscreen buffer
// at exactly o.width x o.height (independent of window size / HiDPI / tiling),
// the window stays hidden, and recording starts at t = 0.
// Options::orbitAmplitudeDeg adds a slow sinusoidal azimuth sweep while
// recording. While recording (auto or 'R'), t advances by exactly 1/60 s per
// frame rather than wall time, so the video plays back smoothly at 60 fps.
#pragma once

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace viewer {

// Reserve the next free geom in scn, zero-initialised; nullptr when the scene
// is full (scn->maxgeom reached). Use this inside addGeoms.
inline mjvGeom *addGeom(mjvScene *scn) {
  if (scn->ngeom >= scn->maxgeom)
    return nullptr;
  mjvGeom *g = &scn->geoms[scn->ngeom++];
  std::memset(g, 0, sizeof(mjvGeom));
  return g;
}

struct Options {
  // Initial free camera (also restored by Backspace). Used only if camera =
  // true.
  bool camera = false;
  double lookat[3] = {0, 0, 0};
  double distance = 10.0;
  double azimuth = 90.0;    // degrees
  double elevation = -45.0; // degrees
  // If non-empty: render offscreen at width x height and record to this path.
  std::string autoRecordPath;
  // If > 0: quit once t (seconds of sim time) reaches this.
  double durationSec = 0.0;
  // Fixed render / recording size for autoRecordPath.
  int width = 1920, height = 1080;
  // While recording: sweep the camera azimuth sinusoidally,
  //   azimuth(t) = azimuth + orbitAmplitudeDeg * sin(2 pi t / period),
  // with period = orbitPeriodSec, or durationSec if that is 0. Off when 0.
  // Needs camera = true (the sweep is around the configured azimuth).
  double orbitAmplitudeDeg = 0.0;
  double orbitPeriodSec = 0.0;
};

namespace detail {

constexpr double kRecordFps = 60.0;

struct State {
  const mjModel *m = nullptr;
  mjvCamera cam;
  const Options *opts = nullptr;
  bool paused = false;
  bool toggleRecord = false;
  bool btnLeft = false, btnMiddle = false, btnRight = false;
  double lastx = 0, lasty = 0;
};

// Pipes raw RGB frames into ffmpeg.
class Recorder {
public:
  ~Recorder() { stop(); }
  bool active() const { return pipe_ != nullptr; }

  bool start(int w, int h, const std::string &path = "out.mp4") {
    w_ = w & ~1; // even dimensions keep encoders happy
    h_ = h & ~1;
    if (w_ <= 0 || h_ <= 0)
      return false;
    // Single-quote the path for the shell ('\'' closes, escapes, reopens).
    std::string quoted = "'";
    for (char c : path)
      quoted += (c == '\'') ? std::string("'\\''") : std::string(1, c);
    quoted += "'";
    std::string cmd =
        "ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s " +
        std::to_string(w_) + "x" + std::to_string(h_) +
        " -r 60 -i - -vf vflip -c:v libx264 -preset veryfast -crf 18"
        " -pix_fmt yuv420p -r 60 " +
        quoted;
    pipe_ = popen(cmd.c_str(), "w");
    if (!pipe_) {
      std::perror("viewer: popen(ffmpeg)");
      return false;
    }
    buf_.resize(static_cast<size_t>(3) * w_ * h_);
    frames_ = 0;
    std::printf("viewer: recording %dx%d -> %s\n", w_, h_, path.c_str());
    return true;
  }

  void stop() {
    if (!pipe_)
      return;
    pclose(pipe_);
    pipe_ = nullptr;
    std::printf("viewer: recording stopped (%ld frames)\n", frames_);
  }

  // Read the current framebuffer (lower-left w_ x h_ region) and send it.
  // Stops recording if the window shrank below the recording size.
  void capture(int fbw, int fbh, const mjrContext *con) {
    if (!pipe_)
      return;
    if (fbw < w_ || fbh < h_) {
      std::printf("viewer: window shrank during recording\n");
      stop();
      return;
    }
    mjr_readPixels(buf_.data(), nullptr, mjrRect{0, 0, w_, h_}, con);
    if (std::fwrite(buf_.data(), 1, buf_.size(), pipe_) != buf_.size()) {
      std::printf("viewer: ffmpeg pipe closed\n");
      stop();
      return;
    }
    ++frames_;
  }

private:
  FILE *pipe_ = nullptr;
  int w_ = 0, h_ = 0;
  long frames_ = 0;
  std::vector<unsigned char> buf_;
};

inline State &state(GLFWwindow *w) {
  return *static_cast<State *>(glfwGetWindowUserPointer(w));
}

inline void resetCamera(State &s) {
  mjv_defaultFreeCamera(s.m, &s.cam);
  if (s.opts && s.opts->camera) {
    for (int i = 0; i < 3; i++)
      s.cam.lookat[i] = s.opts->lookat[i];
    s.cam.distance = s.opts->distance;
    s.cam.azimuth = s.opts->azimuth;
    s.cam.elevation = s.opts->elevation;
  }
}

inline void onKey(GLFWwindow *w, int key, int, int act, int) {
  if (act != GLFW_PRESS)
    return;
  State &s = state(w);
  switch (key) {
  case GLFW_KEY_SPACE:
    s.paused = !s.paused;
    break;
  case GLFW_KEY_R:
    s.toggleRecord = true;
    break;
  case GLFW_KEY_BACKSPACE:
    resetCamera(s);
    break;
  case GLFW_KEY_ESCAPE:
    glfwSetWindowShouldClose(w, GLFW_TRUE);
    break;
  default:
    break;
  }
}

inline void onButton(GLFWwindow *w, int, int, int) {
  State &s = state(w);
  s.btnLeft = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  s.btnMiddle = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
  s.btnRight = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
  glfwGetCursorPos(w, &s.lastx, &s.lasty);
}

inline void onMove(GLFWwindow *w, double x, double y) {
  State &s = state(w);
  if (!s.btnLeft && !s.btnMiddle && !s.btnRight)
    return;
  double dx = x - s.lastx, dy = y - s.lasty;
  s.lastx = x;
  s.lasty = y;

  int width, height;
  glfwGetWindowSize(w, &width, &height);
  if (height <= 0)
    return;

  bool shift = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
               glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
  mjtMouse action;
  if (s.btnRight)
    action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  else if (s.btnLeft)
    action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  else
    action = mjMOUSE_ZOOM;
  mjv_moveCamera(s.m, action, dx / height, dy / height, &s.cam);
}

inline void onScroll(GLFWwindow *w, double, double yoff) {
  State &s = state(w);
  mjv_moveCamera(s.m, mjMOUSE_ZOOM, 0, -0.05 * yoff, &s.cam);
}

} // namespace detail

// Open a window and draw (m, d) until it is closed (or opts.durationSec
// elapses).
//   onFrame(t, paused): called first each frame; t is seconds of un-paused time
//                       (wall time, or exactly 1/60 s per frame while
//                       recording).
//   addGeoms(scn):      called after mjv_updateScene; append decor geoms with
//   addGeom().
inline void run(const mjModel *m, mjData *d,
                std::function<void(double t, bool paused)> onFrame,
                std::function<void(mjvScene *)> addGeoms, const Options &opts,
                const char *title = "viewer", int width = 1200,
                int height = 900) {
  const bool offscreen = !opts.autoRecordPath.empty();
  if (!glfwInit())
    throw std::runtime_error("viewer: glfwInit failed");

  if (offscreen)
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  GLFWwindow *win = glfwCreateWindow(width, height, title, nullptr, nullptr);
  if (!win) {
    glfwTerminate();
    throw std::runtime_error("viewer: glfwCreateWindow failed");
  }
  glfwMakeContextCurrent(win);
  glfwSwapInterval(offscreen ? 0 : 1);

  detail::State s;
  s.m = m;
  s.opts = &opts;
  detail::resetCamera(s);

  mjvOption opt;
  mjvScene scn;
  mjrContext con;
  mjv_defaultOption(&opt);
  mjv_defaultScene(&scn);
  mjr_defaultContext(&con);
  mjv_makeScene(m, &scn, 6000);
  mjr_makeContext(m, &con, mjFONTSCALE_150);
  if (offscreen) {
    mjr_resizeOffscreen(opts.width, opts.height, &con);
    mjr_setBuffer(mjFB_OFFSCREEN, &con);
    if (con.offWidth != opts.width || con.offHeight != opts.height)
      std::fprintf(stderr, "viewer: offscreen buffer is %dx%d, wanted %dx%d\n",
                   con.offWidth, con.offHeight, opts.width, opts.height);
  }

  glfwSetWindowUserPointer(win, &s);
  glfwSetKeyCallback(win, detail::onKey);
  glfwSetMouseButtonCallback(win, detail::onButton);
  glfwSetCursorPosCallback(win, detail::onMove);
  glfwSetScrollCallback(win, detail::onScroll);

  detail::Recorder rec;
  if (offscreen && !rec.start(opts.width, opts.height, opts.autoRecordPath)) {
    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    glfwDestroyWindow(win);
    glfwTerminate();
    throw std::runtime_error("viewer: could not start recording");
  }
  double t = 0.0;
  double last = glfwGetTime();

  while (!glfwWindowShouldClose(win)) {
    if (opts.durationSec > 0 && t >= opts.durationSec - 1e-9)
      break;

    if (onFrame)
      onFrame(t, s.paused);
    mj_kinematics(m, d);

    if (rec.active() && opts.camera && opts.orbitAmplitudeDeg != 0.0) {
      double period =
          opts.orbitPeriodSec > 0 ? opts.orbitPeriodSec : opts.durationSec;
      if (period > 0)
        s.cam.azimuth = opts.azimuth + opts.orbitAmplitudeDeg *
                                           std::sin(2.0 * mjPI * t / period);
    }

    mjv_updateScene(m, d, &opt, nullptr, &s.cam, mjCAT_ALL, &scn);
    if (addGeoms) {
      addGeoms(&scn);
      if (scn.ngeom > scn.maxgeom)
        scn.ngeom = scn.maxgeom; // defensive clamp
    }

    int fbw, fbh;
    if (offscreen) {
      fbw = con.offWidth;
      fbh = con.offHeight;
    } else {
      glfwGetFramebufferSize(win, &fbw, &fbh);
    }
    mjrRect viewport{0, 0, fbw, fbh};
    mjr_render(viewport, &scn, &con);

    if (s.toggleRecord) {
      s.toggleRecord = false;
      if (offscreen) {
        // auto-recording runs for the whole session; ignore 'R'
      } else if (rec.active()) {
        rec.stop();
      } else {
        rec.start(fbw, fbh);
      }
    }
    rec.capture(fbw, fbh, &con);

    if (!offscreen)
      glfwSwapBuffers(win);
    glfwPollEvents();

    // Advance time for the next frame: fixed step while recording, else wall
    // time.
    double now = glfwGetTime();
    if (!s.paused)
      t += rec.active() ? 1.0 / detail::kRecordFps : now - last;
    last = now;
  }

  rec.stop();
  mjv_freeScene(&scn);
  mjr_freeContext(&con);
  glfwDestroyWindow(win);
  glfwTerminate();
}

// Original interactive entry point (no Options).
inline void run(const mjModel *m, mjData *d,
                std::function<void(double t, bool paused)> onFrame,
                std::function<void(mjvScene *)> addGeoms = {},
                const char *title = "viewer", int width = 1200,
                int height = 900) {
  run(m, d, std::move(onFrame), std::move(addGeoms), Options{}, title, width,
      height);
}

} // namespace viewer
