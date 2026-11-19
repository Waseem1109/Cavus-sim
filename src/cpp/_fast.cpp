// C++ extension `cavus_sim._fast` (pybind11): the parts of the Python nodes that cost CPU time.
//   PipeEKF          localization filter (same API as cavus_sim.loc_core.PipeEKF)
//   build_lut/remap  6 cube faces -> equirectangular 360 image (Insta360 stitcher), OpenMP
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "ekf_core.hpp"

namespace py = pybind11;
using cavus_loc::PipeEKF;

// ------------------------------------------------------------------ equirect stitching
namespace {
struct Mat3 { double m[3][3]; };
Mat3 rot(double pitch, double yaw) {                       // Rz(yaw) @ Ry(pitch), same as insta360_stitcher.rot
  const double cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch);
  const double Rz[3][3] = {{cy, -sy, 0}, {sy, cy, 0}, {0, 0, 1}}, Ry[3][3] = {{cp, 0, sp}, {0, 1, 0}, {-sp, 0, cp}};
  Mat3 r{};
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { double s = 0; for (int k = 0; k < 3; k++) s += Rz[i][k] * Ry[k][j]; r.m[i][j] = s; }
  return r;
}
const double FACE_PITCH_YAW[6][2] = {{0, 0}, {0, M_PI}, {0, M_PI / 2}, {0, -M_PI / 2}, {-M_PI / 2, 0}, {M_PI / 2, 0}};   // front back left right up down
}  // namespace

// lut[pixel] = face*fh*fw + py*fw + px   (or -1: no face).  Later faces win ties, like the numpy version.
py::array_t<int32_t> build_lut(int W, int fw, int fh) {
  const int H = W / 2;
  py::array_t<int32_t> lut({H, W});
  int32_t *out = lut.mutable_data();
  std::vector<Mat3> R;
  for (auto &f : FACE_PITCH_YAW) R.push_back(rot(f[0], f[1]));
#pragma omp parallel for schedule(static)
  for (int j = 0; j < H; j++) {
    const double lat = M_PI / 2 - M_PI * (j + 0.5) / H;
    for (int i = 0; i < W; i++) {
      const double lon = M_PI * (1.0 - 2.0 * (i + 0.5) / W);
      const double d[3] = {std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
      int32_t res = -1;
      for (int f = 0; f < 6; f++) {
        double dc[3];
        for (int c = 0; c < 3; c++) dc[c] = d[0] * R[f].m[0][c] + d[1] * R[f].m[1][c] + d[2] * R[f].m[2][c];
        const double x = dc[0], y = dc[1], z = dc[2];
        if (x > 1e-6 && x >= std::fabs(y) && x >= std::fabs(z)) {
          const double u = -y / x, v = -z / x;
          const int px = std::max(0, std::min(fw - 1, static_cast<int>((u + 1) * 0.5 * fw)));
          const int py = std::max(0, std::min(fh - 1, static_cast<int>((v + 1) * 0.5 * fh)));
          res = f * fh * fw + py * fw + px;
        }
      }
      out[static_cast<size_t>(j) * W + i] = res;
    }
  }
  return lut;
}

// faces: list of 6 uint8 arrays (fh, fw, 3) in the order front back left right up down;  out: (H, W, 3)
py::array_t<uint8_t> remap(const py::array_t<int32_t> &lut, const std::vector<py::array_t<uint8_t, py::array::c_style>> &faces) {
  if (faces.size() != 6) throw std::runtime_error("need 6 faces");
  const size_t N = static_cast<size_t>(lut.shape(0)) * lut.shape(1), fsz = static_cast<size_t>(faces[0].shape(0)) * faces[0].shape(1);
  py::array_t<uint8_t> out({static_cast<int>(lut.shape(0)), static_cast<int>(lut.shape(1)), 3});
  std::array<const uint8_t *, 6> fp;
  for (int f = 0; f < 6; f++) {
    if (faces[f].ndim() != 3 || faces[f].shape(2) != 3 || static_cast<size_t>(faces[f].shape(0)) * faces[f].shape(1) != fsz) throw std::runtime_error("faces must be (h, w, 3) and equal size");
    fp[f] = faces[f].data();
  }
  const int32_t *l = lut.data();
  uint8_t *o = out.mutable_data();
  {
    py::gil_scoped_release nogil;
#pragma omp parallel for schedule(static)
    for (long i = 0; i < static_cast<long>(N); i++) {
      const int32_t e = l[i];
      if (e < 0) { o[3 * i] = o[3 * i + 1] = o[3 * i + 2] = 0; continue; }
      const int f = static_cast<int>(e / fsz);
      const uint8_t *s = fp[f] + 3 * (static_cast<size_t>(e) - f * fsz);
      o[3 * i] = s[0]; o[3 * i + 1] = s[1]; o[3 * i + 2] = s[2];
    }
  }
  return out;
}

// ------------------------------------------------------------------ module
PYBIND11_MODULE(_fast, m) {
  m.doc() = "C++ accelerated parts of cavus_sim";
  py::class_<PipeEKF>(m, "PipeEKF")
      .def(py::init([](std::array<double, 4> p) { return PipeEKF(p[0], p[1], p[2], p[3]); }), py::arg("pose0") = std::array<double, 4>{0, 0, 0, 0})
      .def("predict", [](PipeEKF &e, std::array<double, 3> g, std::array<double, 3> a, double dt) { e.predict(g.data(), a.data(), dt); })
      .def("update_speed", &PipeEKF::update_speed, py::arg("v_meas"), py::arg("sigma") = 0.03)
      .def("update_still", &PipeEKF::update_still, py::arg("gz_meas"), py::arg("sigma") = 0.003)
      .def("update_z", &PipeEKF::update_z, py::arg("z_meas"), py::arg("sigma") = 0.01)
      .def_property_readonly("x", [](const PipeEKF &e) { return py::array_t<double>(6, e.x.data()); })
      .def_property_readonly("P", [](const PipeEKF &e) {
        py::array_t<double> a({6, 6});
        for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) a.mutable_at(i, j) = e.P[i][j];
        return a;
      })
      .def_property_readonly("roll", [](const PipeEKF &e) { return e.ahrs.roll; })
      .def_property_readonly("pitch", [](const PipeEKF &e) { return e.ahrs.pitch; })
      .def_property_readonly("pose", [](const PipeEKF &e) { return std::make_tuple(e.x[0], e.x[1], e.x[2], e.x[3], e.ahrs.pitch, e.ahrs.roll); });
  m.def("build_lut", &build_lut, py::arg("width"), py::arg("face_w"), py::arg("face_h"));
  m.def("remap", &remap, py::arg("lut"), py::arg("faces"));
}
