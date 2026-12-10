#ifndef UR_CARTESIAN_CONTROL__IK_SOLVER_HPP_
#define UR_CARTESIAN_CONTROL__IK_SOLVER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "kdl/chain.hpp"
#include "kdl/chainfksolverpos_recursive.hpp"
#include "kdl/chainiksolverpos_lma.hpp"
#include "kdl/chainiksolverpos_nr_jl.hpp"
#include "kdl/chainiksolvervel_pinv.hpp"
#include "kdl/frames.hpp"
#include "kdl/jntarray.hpp"

namespace ur_cartesian_control
{

class IkSolver
{
public:
  bool load(
    const std::string & urdf_xml, const std::string & base_link, const std::string & tool_frame,
    std::string & error);

  bool forward(const std::vector<double> & joints, KDL::Frame & tool_in_base_link, std::string & error)
  const;

  bool solve(
    const std::vector<double> & seed, const KDL::Frame & tool_in_base_link, std::vector<double> & solution,
    std::string & error) const;

  const std::vector<std::string> & jointNames() const {return joint_names_;}
  bool ready() const {return ready_;}

private:
  bool withinLimits(const KDL::JntArray & q) const;
  void unwrapNearSeed(const KDL::JntArray & seed, KDL::JntArray & q) const;
  bool poseMatches(const KDL::JntArray & q, const KDL::Frame & target, std::string & error) const;
  bool integrateDamped(
    const KDL::JntArray & seed, const KDL::Frame & target, KDL::JntArray & q_out, std::string & error) const;
  bool solveFromSeed(
    const KDL::JntArray & seed, const KDL::Frame & target, std::vector<double> & solution,
    std::string & error, int & nr_code, int & lma_code) const;
  int jointIndex(const std::string & name_part) const;

  bool ready_{false};
  std::vector<std::string> joint_names_;
  KDL::Chain chain_;
  KDL::JntArray q_min_;
  KDL::JntArray q_max_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainIkSolverVel_pinv> ik_vel_;
  std::unique_ptr<KDL::ChainIkSolverPos_NR_JL> ik_nr_;
  std::unique_ptr<KDL::ChainIkSolverPos_LMA> ik_lma_;
};

}  // namespace ur_cartesian_control

#endif  // UR_CARTESIAN_CONTROL__IK_SOLVER_HPP_
