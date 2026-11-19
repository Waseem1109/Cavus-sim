// Replays an event file written by cavus_sim/tools/export_replay_csv.py through the C++ EKF and prints the final state
// (compare with the Python replay).  Build without ROS:  g++ -O2 -std=c++17 -Isrc/cpp src/cpp/replay_test.cpp -o replay_test
//   lines: I,t,gx,gy,gz,ax,ay,az | S,t,v,w,gz (speed update, scale already applied) | Z,t,z (depth z of the base) | P,x,y,z,yaw (initial pose) | T,t,gx,gy,gz (truth row)
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "ekf_core.hpp"
using namespace cavus_loc;
int main(int argc, char **argv) {
  if (argc < 2) { std::cerr << "usage: replay_test events.csv\n"; return 1; }
  std::ifstream f(argv[1]);
  std::string line;
  PipeEKF ekf;
  double prev = -1, maxh = 0, lastz = 0, lasth = 0, lastyaw = 0;
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string tag, tok;
    std::vector<double> v;
    std::getline(ss, tag, ',');
    while (std::getline(ss, tok, ',')) v.push_back(std::stod(tok));
    if (tag == "P") ekf = PipeEKF(v[0], v[1], v[2], v[3]);
    else if (tag == "I") {
      const double g[3] = {v[1], v[2], v[3]}, a[3] = {v[4], v[5], v[6]};
      if (prev >= 0) ekf.predict(g, a, v[0] - prev);
      prev = v[0];
    } else if (tag == "S") {
      ekf.update_speed(v[1]);
      if (std::fabs(v[1]) < 0.003 && std::fabs(v[2]) < 0.01) ekf.update_still(v[3]);
    } else if (tag == "Z") ekf.update_z(v[1], 0.015);
    else if (tag == "T") {
      lasth = std::hypot(ekf.x[0] - v[1], ekf.x[1] - v[2]);
      lastz = ekf.x[2] - v[3];
      lastyaw = wrap(ekf.x[3] - v[4]) * 180 / PI;
      maxh = std::max(maxh, lasth);
    }
  }
  std::printf("C++ replay: horizontal error end %.2f m max %.2f m, z error end %.1f cm, yaw error end %.1f deg, bias %.2f mrad/s\n",
              lasth, maxh, lastz * 100, lastyaw, ekf.x[5] * 1000);
  std::printf("final state x %.4f y %.4f z %.4f yaw %.4f v %.4f b %.6f\n", ekf.x[0], ekf.x[1], ekf.x[2], ekf.x[3], ekf.x[4], ekf.x[5]);
  return 0;
}
