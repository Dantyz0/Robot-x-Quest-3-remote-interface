#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "ur_cartesian_control/ik_solver.hpp"

namespace
{
std::string runXacro(const std::string & ur_type)
{
  const std::string command =
    "xacro \"$(ros2 pkg prefix ur_description)/share/ur_description/urdf/ur.urdf.xacro\" "
    "ur_type:=" + ur_type + " name:=ur";
  FILE * pipe = popen(command.c_str(), "r");
  if (pipe == nullptr) {
    return "";
  }
  std::string output;
  char buffer[4096];
  while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
    output += buffer;
  }
  const int status = pclose(pipe);
  if (status != 0) {
    return "";
  }
  return output;
}

void expectRoundTrip(const std::string & ur_type, const std::vector<double> & joints)
{
  const auto urdf = runXacro(ur_type);
  ASSERT_FALSE(urdf.empty()) << "xacro failed for " << ur_type;

  ur_cartesian_control::IkSolver solver;
  std::string error;
  ASSERT_TRUE(solver.load(urdf, "base_link", "tool0", error)) << error;
  ASSERT_EQ(solver.jointNames().size(), 6u);

  KDL::Frame pose;
  ASSERT_TRUE(solver.forward(joints, pose, error)) << error;

  std::vector<double> solution;
  ASSERT_TRUE(solver.solve(joints, pose, solution, error)) << error;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    EXPECT_NEAR(solution[i], joints[i], 1e-3) << ur_type << " joint " << i;
  }

  auto nudged = joints;
  nudged[0] += 0.05;
  nudged[2] -= 0.08;
  ASSERT_TRUE(solver.forward(nudged, pose, error)) << error;
  ASSERT_TRUE(solver.solve(joints, pose, solution, error)) << error;
  KDL::Frame reached;
  ASSERT_TRUE(solver.forward(solution, reached, error)) << error;
  EXPECT_NEAR(reached.p.x(), pose.p.x(), 1e-3);
  EXPECT_NEAR(reached.p.y(), pose.p.y(), 1e-3);
  EXPECT_NEAR(reached.p.z(), pose.p.z(), 1e-3);
  KDL::Vector axis;
  const double angle = std::abs((reached.M.Inverse() * pose.M).GetRotAngle(axis));
  EXPECT_LT(angle, 1e-2);
}
}  // namespace

TEST(UrCartesianIk, Ur3eReachesToolPose)
{
  expectRoundTrip("ur3e", {0.0, -1.57, 1.2, -1.2, -1.57, 0.4});
}

TEST(UrCartesianIk, Ur7eReachesToolPose)
{
  expectRoundTrip("ur7e", {0.2, -1.2, 1.4, -1.6, -1.4, 0.3});
}

TEST(UrCartesianIk, Ur3eHomePoseStepsAlongX)
{
  const std::vector<double> home{0.0, -1.57, 0.0, -1.57, 0.0, 0.0};
  const auto urdf = runXacro("ur3e");
  ASSERT_FALSE(urdf.empty());
  ur_cartesian_control::IkSolver solver;
  std::string error;
  ASSERT_TRUE(solver.load(urdf, "base_link", "tool0", error)) << error;
  KDL::Frame home_pose;
  ASSERT_TRUE(solver.forward(home, home_pose, error)) << error;

  auto expectOffset = [&](const char * name, double dx) {
    KDL::Frame pose = home_pose;
    pose.p.x(pose.p.x() + dx);
    std::vector<double> solution;
    ASSERT_TRUE(solver.solve(home, pose, solution, error)) << name << ": " << error;
    KDL::Frame reached;
    ASSERT_TRUE(solver.forward(solution, reached, error)) << error;
    EXPECT_NEAR(reached.p.x(), pose.p.x(), 2e-3) << name;
    EXPECT_NEAR(reached.p.y(), pose.p.y(), 2e-3) << name;
    EXPECT_NEAR(reached.p.z(), pose.p.z(), 2e-3) << name;
  };
  expectOffset("x+", 0.004);
  expectOffset("x-", -0.004);

  auto folded = home;
  folded[2] -= 0.08;
  KDL::Frame folded_pose;
  ASSERT_TRUE(solver.forward(folded, folded_pose, error)) << error;
  std::vector<double> solution;
  EXPECT_TRUE(solver.solve(home, folded_pose, solution, error)) << error;
}
