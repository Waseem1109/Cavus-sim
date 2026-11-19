"""Dead-reckoning localization core for the sewer robots (numpy only, no ROS, so it can be replayed offline).

Sensors: 6-axis IMU (gyro + accelerometer), wheel / drum odometry (speed, yaw rate), pressure sensor (hydrostatic depth).
No GPS, no magnetometer.

  Ahrs     roll / pitch from gyro + accelerometer (complementary filter)
  PipeEKF  state [x y z yaw v b_gz]:  yaw from the gyro (bias estimated while driving straight / standing still),
           v from the wheel odometry, z from the depth sensor, x y by dead reckoning along the heading.
Frames: x forward, y left, z up (ZYX Euler: yaw, pitch, roll; positive pitch = nose down).
"""
import math

import numpy as np

G = 9.80665


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ------------------------------------------------------------------ sensor models / conversions
def skid_odometry(w_left, w_right, radius, sep):
    """4-wheel skid steer: wheel angular velocities [rad/s] -> (v [m/s], yaw rate [rad/s]); radius/sep are the calibration values."""
    return radius * 0.5 * (w_left + w_right), radius * (w_right - w_left) / sep


def screw_odometry(w_left, w_right, pitch, half_track):
    """two helical drums (opposite handed): drum rates [rad/s] -> (v, yaw rate). pitch = lead per revolution [m]."""
    k = 2 * math.pi / pitch
    vl, vr = w_left / k, -w_right / k
    return 0.5 * (vl + vr), (vr - vl) / (2 * half_track)


def hydrostatic_pressure(z_sensor, surface_z, rho=1100.0, p_atm=101325.0):
    """absolute pressure [Pa] at world height z_sensor, water surface at surface_z"""
    return p_atm + rho * G * max(0.0, surface_z - z_sensor)


def depth_from_pressure(p, p_ref, rho=1100.0):
    """depth below the water surface [m] from absolute pressure and the atmospheric reference"""
    return (p - p_ref) / (rho * G)


# ------------------------------------------------------------------ attitude
class Ahrs:
    """roll/pitch complementary filter: integrates the gyro, pulled to the accelerometer's gravity direction (gain k [1/s],
    switched off when |a| is far from g, e.g. during bumps)."""

    def __init__(self, k=0.5):
        self.roll = 0.0
        self.pitch = 0.0
        self.k = k
        self.ready = False

    def update(self, gyro, acc, dt):
        ra = math.atan2(acc[1], acc[2])
        pa = math.atan2(-acc[0], math.hypot(acc[1], acc[2]))
        if not self.ready:
            self.roll, self.pitch, self.ready = ra, pa, True
            return
        p, q, r = gyro
        sr, cr, tp = math.sin(self.roll), math.cos(self.roll), math.tan(self.pitch)
        self.roll += (p + sr * tp * q + cr * tp * r) * dt
        self.pitch += (cr * q - sr * r) * dt
        w = self.k * max(0.0, 1.0 - abs(math.sqrt(sum(a * a for a in acc)) - G) / 1.0)
        self.roll += w * dt * wrap(ra - self.roll)
        self.pitch += w * dt * (pa - self.pitch)
        self.pitch = max(-1.2, min(1.2, self.pitch))


# ------------------------------------------------------------------ EKF
class PipeEKF:
    def __init__(self, pose0=(0.0, 0.0, 0.0, 0.0), q_pos=0.002, q_yaw=0.002, q_v=0.05, q_b=1e-4):
        self.x = np.array([pose0[0], pose0[1], pose0[2], pose0[3], 0.0, 0.0])
        self.P = np.diag([0.01, 0.01, 0.01, 0.0025, 0.01, 0.002]) ** 1
        self.q = np.array([q_pos, q_pos, q_pos, q_yaw, q_v, q_b])
        self.ahrs = Ahrs()

    def predict(self, gyro, acc, dt):
        """one IMU sample: gyro [rad/s] and accelerometer [m/s^2] in the body frame"""
        if dt <= 0 or dt > 0.5:
            return
        self.ahrs.update(gyro, acc, dt)
        ph, th = self.ahrs.roll, self.ahrs.pitch
        x, y, z, psi, v, b = self.x
        sph, cph, cth, sth = math.sin(ph), math.cos(ph), math.cos(th), math.sin(th)
        cth = max(cth, 0.2)
        psid = (gyro[1] * sph + (gyro[2] - b) * cph) / cth
        sp, cp = math.sin(psi), math.cos(psi)
        self.x = np.array([x + v * cp * cth * dt, y + v * sp * cth * dt, z - v * sth * dt, wrap(psi + psid * dt), v, b])
        F = np.eye(6)
        F[0, 3], F[0, 4] = -v * sp * cth * dt, cp * cth * dt
        F[1, 3], F[1, 4] = v * cp * cth * dt, sp * cth * dt
        F[2, 4] = -sth * dt
        F[3, 5] = -cph / cth * dt
        self.P = F @ self.P @ F.T + np.diag(self.q ** 2 * dt)

    def _update(self, H, z, r, angle_idx=None):
        H = np.asarray(H, float).reshape(1, -1)
        y = z - float(H.ravel() @ self.x)
        S = float((H @ self.P @ H.T).item()) + r
        K = (self.P @ H.T / S).ravel()
        self.x = self.x + K * y
        self.x[3] = wrap(self.x[3])
        I_KH = np.eye(6) - np.outer(K, H.ravel())
        self.P = I_KH @ self.P @ I_KH.T + np.outer(K, K) * r

    def update_speed(self, v_meas, sigma=0.03):
        self._update([0, 0, 0, 0, 1, 0], v_meas, sigma ** 2)

    def update_still(self, gz_meas, sigma=0.003):
        """robot standing still (wheel/drum speed 0): the gyro z reading is the gyro bias (earth rate is below MEMS resolution).
        Do this for ~10 s after lowering the robot into the sewer.  Not done while driving: the wheel yaw rate is wrong by ~1 mrad/s
        (slip), which is as large as the bias itself."""
        self._update([0, 0, 0, 0, 0, 1], gz_meas, sigma ** 2)

    def update_z(self, z_meas, sigma=0.01):
        self._update([0, 0, 1, 0, 0, 0], z_meas, sigma ** 2)

    @property
    def roll(self):
        return self.ahrs.roll

    @property
    def pitch(self):
        return self.ahrs.pitch

    @property
    def pose(self):
        return self.x[0], self.x[1], self.x[2], self.x[3], self.ahrs.pitch, self.ahrs.roll
