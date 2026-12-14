// Offline front end of the bridge's safe-return check (safe_return.hpp), used by scripts/tools/g1_return_check_test.py. No ROS node.
//   g1_return_check <urdf> <package dir>      stdin, one case per line: 14 commanded arm joints, 14 engage-pose arm joints, 14 finger joints.
//   stdout per case: <tier left> <tier right> <start clearance left> <right> [m] <plan time [ms]>     (tier 0 none, 1 shoulder only, 2 full)
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>

#include "g1_arm_bridge/safe_return.hpp"

using namespace g1_arm_bridge;

int main(int argc, char **argv) {
  if (argc != 3) { std::cerr << "usage: g1_return_check <urdf> <package dir>\n"; return 2; }
  std::ifstream f(argv[1]);
  std::stringstream xml;
  xml << f.rdbuf();
  ReturnChecker checker(xml.str(), {argv[2]});
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream is(line);
    ReturnChecker::Input in;
    for (int i = kFirstArmMotor; i < kNumBody; ++i) is >> in.cmd[i];
    for (int i = kFirstArmMotor; i < kNumBody; ++i) is >> in.engage[i];
    for (int i = kNumBody; i < kNumJoints; ++i) is >> in.q[i];
    if (!is) { std::cerr << "bad line\n"; return 1; }
    in.kp.fill(40.0);
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = checker.plan(in);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << static_cast<int>(r.arm[0].tier) << ' ' << static_cast<int>(r.arm[1].tier) << ' ' << r.arm[0].start_clearance << ' ' << r.arm[1].start_clearance << ' ' << ms << std::endl;
  }
  return 0;
}
