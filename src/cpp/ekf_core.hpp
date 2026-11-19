// Dead-reckoning localization core for the sewer robots (header only, no ROS, no Eigen) - C++ port of cavus_sim/loc_core.py.
// State [x y z yaw v b_gz]; yaw from the gyro, speed from wheel/drum odometry, z from the depth sensor, roll/pitch from gyro + accelerometer.
// Frames: x forward, y left, z up (ZYX Euler, positive pitch = nose down).
#pragma once
// (also used by the python extension cavus_sim._fast)
#include <algorithm>
#include <array>
#include <cmath>

namespace cavus_loc {

constexpr double G = 9.80665;
constexpr double PI = 3.14159265358979323846;

inline double wrap(double a) {
  a = std::fmod(a + PI, 2 * PI);
  if (a < 0) a += 2 * PI;
  return a - PI;
}

// ---- sensor models / conversions
inline void skid_odometry(double wl, double wr, double radius, double sep, double &v, double &w) {
  v = radius * 0.5 * (wl + wr);
  w = radius * (wr - wl) / sep;
}
inline void screw_odometry(double wl, double wr, double pitch, double half_track, double &v, double &w) {
  const double k = 2 * PI / pitch, vl = wl / k, vr = -wr / k;
  v = 0.5 * (vl + vr);
  w = (vr - vl) / (2 * half_track);
}
inline double hydrostatic_pressure(double z_sensor, double surface_z, double rho = 1100.0, double p_atm = 101325.0) {
  return p_atm + rho * G * std::max(0.0, surface_z - z_sensor);
}
inline double depth_from_pressure(double p, double p_ref, double rho = 1100.0) { return (p - p_ref) / (rho * G); }

// ---- roll / pitch complementary filter
struct Ahrs {
  double roll = 0, pitch = 0, k = 0.5;
  bool ready = false;
  void update(const double gyro[3], const double acc[3], double dt) {
    const double ra = std::atan2(acc[1], acc[2]), pa = std::atan2(-acc[0], std::hypot(acc[1], acc[2]));
    if (!ready) { roll = ra; pitch = pa; ready = true; return; }
    const double p = gyro[0], q = gyro[1], r = gyro[2];
    const double sr = std::sin(roll), cr = std::cos(roll), tp = std::tan(pitch);
    roll += (p + sr * tp * q + cr * tp * r) * dt;
    pitch += (cr * q - sr * r) * dt;
    const double an = std::sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    const double w = k * std::max(0.0, 1.0 - std::fabs(an - G) / 1.0);
    roll += w * dt * wrap(ra - roll);
    pitch += w * dt * (pa - pitch);
    pitch = std::max(-1.2, std::min(1.2, pitch));
  }
};

// ---- EKF
class PipeEKF {
 public:
  using Vec = std::array<double, 6>;
  using Mat = std::array<std::array<double, 6>, 6>;
  Vec x{};
  Mat P{};
  Ahrs ahrs;

  explicit PipeEKF(double x0 = 0, double y0 = 0, double z0 = 0, double yaw0 = 0) {
    x = {x0, y0, z0, yaw0, 0.0, 0.0};
    const double p0[6] = {0.01, 0.01, 0.01, 0.0025, 0.01, 0.002};
    for (auto &r : P) r.fill(0.0);
    for (int i = 0; i < 6; i++) P[i][i] = p0[i];
  }

  void predict(const double gyro[3], const double acc[3], double dt) {
    if (dt <= 0 || dt > 0.5) return;
    ahrs.update(gyro, acc, dt);
    const double ph = ahrs.roll, th = ahrs.pitch;
    const double sph = std::sin(ph), cph = std::cos(ph), sth = std::sin(th);
    const double cth = std::max(std::cos(th), 0.2);
    const double psi = x[3], v = x[4], b = x[5];
    const double psid = (gyro[1] * sph + (gyro[2] - b) * cph) / cth;
    const double sp = std::sin(psi), cp = std::cos(psi);
    x[0] += v * cp * cth * dt;
    x[1] += v * sp * cth * dt;
    x[2] -= v * sth * dt;
    x[3] = wrap(psi + psid * dt);
    Mat F{};
    for (int i = 0; i < 6; i++) F[i][i] = 1.0;
    F[0][3] = -v * sp * cth * dt; F[0][4] = cp * cth * dt;
    F[1][3] = v * cp * cth * dt;  F[1][4] = sp * cth * dt;
    F[2][4] = -sth * dt;
    F[3][5] = -cph / cth * dt;
    Mat FP{}, N{};
    for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) { double s = 0; for (int k = 0; k < 6; k++) s += F[i][k] * P[k][j]; FP[i][j] = s; }
    for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) { double s = 0; for (int k = 0; k < 6; k++) s += FP[i][k] * F[j][k]; N[i][j] = s; }
    for (int i = 0; i < 6; i++) N[i][i] += q_[i] * q_[i] * dt;
    P = N;
  }

  void update_speed(double v_meas, double sigma = 0.03) { update(4, v_meas, sigma * sigma); }
  // robot standing still: gyro z reading = gyro bias (not used while driving: wheel yaw rate is wrong by ~1 mrad/s)
  void update_still(double gz_meas, double sigma = 0.003) { update(5, gz_meas, sigma * sigma); }
  void update_z(double z_meas, double sigma = 0.01) { update(2, z_meas, sigma * sigma); }

 private:
  double q_[6] = {0.002, 0.002, 0.002, 0.002, 0.05, 1e-4};
  // scalar measurement of state component `idx` (H = unit row), Joseph form
  void update(int idx, double z, double r) {
    const double y = z - x[idx];
    const double S = P[idx][idx] + r;
    double K[6];
    for (int i = 0; i < 6; i++) K[i] = P[i][idx] / S;
    for (int i = 0; i < 6; i++) x[i] += K[i] * y;
    x[3] = wrap(x[3]);
    Mat A{}, AP{}, N{};                                   // A = I - K H
    for (int i = 0; i < 6; i++) { for (int j = 0; j < 6; j++) A[i][j] = (i == j) ? 1.0 : 0.0; A[i][idx] -= K[i]; }
    for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) { double s = 0; for (int k = 0; k < 6; k++) s += A[i][k] * P[k][j]; AP[i][j] = s; }
    for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) { double s = 0; for (int k = 0; k < 6; k++) s += AP[i][k] * A[j][k]; N[i][j] = s + K[i] * K[j] * r; }
    P = N;
  }
};

}  // namespace cavus_loc
