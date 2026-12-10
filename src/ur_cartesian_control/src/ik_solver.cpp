#include "ur_cartesian_control/ik_solver.hpp"

#include <cmath>
#include <string>

#include "kdl/chainjnttojacsolver.hpp"
#include "kdl_parser/kdl_parser.hpp"
#include "urdf/model.hpp"

#include "Eigen/Dense"

namespace ur_cartesian_control
{
namespace
{
constexpr double kPositionTolerance = 1e-3;
constexpr double kAngleTolerance = 1e-2;

KDL::JntArray toJnt(const std::vector<double> & values)
{
  KDL::JntArray q(values.size());
  for (std::size_t i = 0; i < values.size(); ++i) {
    q(i) = values[i];
  }
  return q;
}

std::vector<double> fromJnt(const KDL::JntArray & q)
{
  std::vector<double> values(q.rows());
  for (unsigned int i = 0; i < q.rows(); ++i) {
    values[i] = q(i);
  }
  return values;
}
}  // namespace

bool IkSolver::load(
  const std::string & urdf_xml, const std::string & base_link, const std::string & tool_frame,
  std::string & error)
{
  ready_ = false;
  fk_.reset();
  ik_vel_.reset();
  ik_nr_.reset();
  ik_lma_.reset();
  joint_names_.clear();

  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    error = "Could not parse the robot description";
    return false;
  }

  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    error = "Could not build a kinematic tree from the robot description";
    return false;
  }
  if (!tree.getChain(base_link, tool_frame, chain_)) {
    error = "No kinematic chain from '" + base_link + "' to '" + tool_frame + "'";
    return false;
  }

  for (const auto & segment : chain_.segments) {
    const auto & joint = segment.getJoint();
    if (joint.getType() == KDL::Joint::None) {
      continue;
    }
    joint_names_.push_back(joint.getName());
  }
  if (joint_names_.size() != chain_.getNrOfJoints()) {
    error = "Joint count does not match the kinematic chain";
    return false;
  }

  q_min_.resize(joint_names_.size());
  q_max_.resize(joint_names_.size());
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    const auto joint = model.getJoint(joint_names_[i]);
    const bool unlimited = !joint || joint->type == urdf::Joint::CONTINUOUS || !joint->limits ||
      std::abs(joint->limits->upper - joint->limits->lower) < 1e-6;
    if (unlimited) {
      q_min_(i) = -2.0 * M_PI;
      q_max_(i) = 2.0 * M_PI;
      continue;
    }
    q_min_(i) = joint->limits->lower;
    q_max_(i) = joint->limits->upper;
  }

  fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  ik_vel_ = std::make_unique<KDL::ChainIkSolverVel_pinv>(chain_);
  ik_nr_ = std::make_unique<KDL::ChainIkSolverPos_NR_JL>(
    chain_, q_min_, q_max_, *fk_, *ik_vel_, 200, 1e-5);
  Eigen::Matrix<double, 6, 1> task_weights;
  task_weights << 1.0, 1.0, 1.0, 0.3, 0.3, 0.3;
  ik_lma_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_, task_weights, 1e-8, 500, 1e-15);
  ready_ = true;
  return true;
}

bool IkSolver::forward(
  const std::vector<double> & joints, KDL::Frame & tool_in_base_link, std::string & error) const
{
  if (!ready_) {
    error = "Inverse kinematics is not loaded";
    return false;
  }
  if (joints.size() != joint_names_.size()) {
    error = "Joint state size does not match the arm";
    return false;
  }
  const auto q = toJnt(joints);
  if (fk_->JntToCart(q, tool_in_base_link) < 0) {
    error = "Forward kinematics failed";
    return false;
  }
  return true;
}

bool IkSolver::withinLimits(const KDL::JntArray & q) const
{
  for (unsigned int i = 0; i < q.rows(); ++i) {
    if (q(i) < q_min_(i) - 1e-4 || q(i) > q_max_(i) + 1e-4) {
      return false;
    }
  }
  return true;
}

void IkSolver::unwrapNearSeed(const KDL::JntArray & seed, KDL::JntArray & q) const
{
  for (unsigned int i = 0; i < q.rows(); ++i) {
    const double span = q_max_(i) - q_min_(i);
    if (span < 1.9 * M_PI) {
      continue;
    }
    while (q(i) - seed(i) > M_PI && q(i) - 2.0 * M_PI >= q_min_(i)) {
      q(i) -= 2.0 * M_PI;
    }
    while (seed(i) - q(i) > M_PI && q(i) + 2.0 * M_PI <= q_max_(i)) {
      q(i) += 2.0 * M_PI;
    }
  }
}

bool IkSolver::poseMatches(const KDL::JntArray & q, const KDL::Frame & target, std::string & error) const
{
  KDL::Frame reached;
  if (fk_->JntToCart(q, reached) < 0) {
    error = "Forward kinematics failed while checking the inverse kinematics solution";
    return false;
  }
  const double position_error = (reached.p - target.p).Norm();
  KDL::Vector axis;
  const double angle_error = std::abs((reached.M.Inverse() * target.M).GetRotAngle(axis));
  if (position_error > kPositionTolerance || angle_error > kAngleTolerance) {
    error = "Inverse kinematics solution does not reach the target pose (position error " +
      std::to_string(position_error) + " m, angle error " + std::to_string(angle_error) + " rad)";
    return false;
  }
  return true;
}

int IkSolver::jointIndex(const std::string & name_part) const
{
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (joint_names_[i].find(name_part) != std::string::npos) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool IkSolver::integrateDamped(
  const KDL::JntArray & seed, const KDL::Frame & target, KDL::JntArray & q_out, std::string & error) const
{
  KDL::ChainJntToJacSolver jac_solver(chain_);
  q_out = seed;
  double best_cost = 1e9;
  KDL::JntArray best = seed;
  for (int step = 0; step < 60; ++step) {
    const double lambda = 0.1 * std::pow(0.02 / 0.1, static_cast<double>(step) / 59.0);
    KDL::Frame current;
    if (fk_->JntToCart(q_out, current) < 0) {
      error = "Forward kinematics failed during damped inverse kinematics";
      return false;
    }
    if (poseMatches(q_out, target, error)) {
      return true;
    }
    const double position_error = (current.p - target.p).Norm();
    KDL::Vector axis;
    const double angle_error = std::abs((current.M.Inverse() * target.M).GetRotAngle(axis));
    const double cost = position_error + 0.05 * angle_error;
    if (cost < best_cost) {
      best_cost = cost;
      best = q_out;
    }

    const KDL::Twist err = KDL::diff(current, target);
    KDL::Jacobian jac(chain_.getNrOfJoints());
    if (jac_solver.JntToJac(q_out, jac) < 0) {
      error = "Jacobian failed during damped inverse kinematics";
      return false;
    }
    Eigen::Matrix<double, 6, 1> twist;
    twist << err.vel.x(), err.vel.y(), err.vel.z(), err.rot.x(), err.rot.y(), err.rot.z();
    const Eigen::MatrixXd joint_jac = jac.data;
    Eigen::Matrix<double, 6, 6> normal = joint_jac * joint_jac.transpose();
    normal.diagonal().array() += lambda * lambda;
    const Eigen::VectorXd dq = joint_jac.transpose() * normal.ldlt().solve(twist);
    const double max_abs = dq.cwiseAbs().maxCoeff();
    if (max_abs < 1e-5) {
      break;
    }
    const double scale = max_abs > 0.1 ? 0.1 / max_abs : 1.0;
    for (unsigned int i = 0; i < q_out.rows(); ++i) {
      q_out(i) = std::min(q_max_(i), std::max(q_min_(i), q_out(i) + scale * dq(i)));
    }
  }

  q_out = best;
  KDL::Frame reached;
  if (fk_->JntToCart(q_out, reached) < 0) {
    error = "Forward kinematics failed during damped inverse kinematics";
    return false;
  }
  const double position_error = (reached.p - target.p).Norm();
  KDL::Vector axis;
  const double angle_error = std::abs((reached.M.Inverse() * target.M).GetRotAngle(axis));
  if (position_error < 5e-3 && angle_error < 0.05) {
    return true;
  }
  error = "Damped inverse kinematics did not reach the target (position error " +
    std::to_string(position_error) + " m, angle error " + std::to_string(angle_error) + " rad)";
  return false;
}

bool IkSolver::solveFromSeed(
  const KDL::JntArray & seed, const KDL::Frame & target, std::vector<double> & solution,
  std::string & error, int & nr_code, int & lma_code) const
{
  KDL::JntArray q_out(seed.rows());
  nr_code = ik_nr_->CartToJnt(seed, target, q_out);
  if (nr_code >= 0) {
    unwrapNearSeed(seed, q_out);
    if (withinLimits(q_out) && poseMatches(q_out, target, error)) {
      solution = fromJnt(q_out);
      return true;
    }
  }

  lma_code = ik_lma_->CartToJnt(seed, target, q_out);
  if (lma_code >= 0) {
    unwrapNearSeed(seed, q_out);
    for (unsigned int i = 0; i < q_out.rows(); ++i) {
      q_out(i) = std::min(q_max_(i), std::max(q_min_(i), q_out(i)));
    }
    if (withinLimits(q_out) && poseMatches(q_out, target, error)) {
      solution = fromJnt(q_out);
      return true;
    }
  }
  return false;
}

bool IkSolver::solve(
  const std::vector<double> & seed, const KDL::Frame & tool_in_base_link, std::vector<double> & solution,
  std::string & error) const
{
  if (!ready_) {
    error = "Inverse kinematics is not loaded";
    return false;
  }
  if (seed.size() != joint_names_.size()) {
    error = "Seed joint state size does not match the arm";
    return false;
  }

  const auto q_seed = toJnt(seed);
  KDL::Frame seed_pose;
  if (fk_->JntToCart(q_seed, seed_pose) >= 0 && poseMatches(q_seed, tool_in_base_link, error)) {
    solution = seed;
    return true;
  }
  error.clear();

  // wrist_2 near zero, or a straight elbow, makes this pose singular. A damped
  // Jacobian step still produces a nearby solution; Newton-Raphson does not.
  const int wrist_2 = jointIndex("wrist_2");
  const int elbow = jointIndex("elbow");
  const bool singular =
    (wrist_2 >= 0 && std::abs(q_seed(wrist_2)) < 0.12) ||
    (elbow >= 0 && std::abs(q_seed(elbow)) < 0.08);

  std::vector<KDL::JntArray> seeds;
  seeds.push_back(q_seed);
  if (wrist_2 >= 0 && std::abs(q_seed(wrist_2)) < 0.25) {
    for (const double nudge : {0.4, -0.4}) {
      auto q = q_seed;
      q(wrist_2) = std::min(q_max_(wrist_2), std::max(q_min_(wrist_2), q(wrist_2) + nudge));
      seeds.push_back(q);
    }
  }

  auto tryDamped = [&](std::string & damped_error) {
    for (const auto & candidate : seeds) {
      KDL::JntArray q_out(seed.size());
      if (integrateDamped(candidate, tool_in_base_link, q_out, damped_error)) {
        unwrapNearSeed(q_seed, q_out);
        solution = fromJnt(q_out);
        return true;
      }
    }
    return false;
  };

  if (singular) {
    std::string damped_error;
    if (tryDamped(damped_error)) {
      return true;
    }
    error = damped_error.empty() ? "Inverse kinematics failed near a singularity" : damped_error;
    return false;
  }

  int nr_code = -1;
  int lma_code = -1;
  for (const auto & candidate : seeds) {
    if (solveFromSeed(candidate, tool_in_base_link, solution, error, nr_code, lma_code)) {
      return true;
    }
  }

  if (!singular) {
    std::string damped_error;
    if (tryDamped(damped_error)) {
      return true;
    }
    if (error.empty()) {
      error = damped_error;
    }
  }

  if (error.empty()) {
    error = "Inverse kinematics failed (NR " + std::to_string(nr_code) + ", LMA " +
      std::to_string(lma_code) + ")";
  }
  return false;
}

}  // namespace ur_cartesian_control
