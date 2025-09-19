#ifndef MPC_CONTROLLER_KINEMATIC_CONTROLLER_TRACKING_MPC_KINEMATIC_NONCONVEX_CONFIG_H
#define MPC_CONTROLLER_KINEMATIC_CONTROLLER_TRACKING_MPC_KINEMATIC_NONCONVEX_CONFIG_H

#include <mpc_solvers/kinematic_nonconvex_mpc_solver.h>
#include <string>

namespace crs_controls
{
struct tracking_mpc_kinematic_nonconvex_config
{
  double Q1;  ///< cost in x direction
  double Q2;  ///< cost in y direction
  double R1;  ///< dtorque cost
  double R2;  ///< dsteer cost

  /**
   * @brief State will be propagated by this amount before calculating control input
   *
   */
  double lag_compensation_time;

  /**
   * @brief Type of solver that should be used. e.g. ACADOS
   *
   */
  std::string solver_type;

  mpc_solvers::kinematic_solvers::mpc_nonconvex_solver_config solver_config;
};
}  // namespace crs_controls

#endif  // MPC_CONTROLLER_KINEMATIC_CONTROLLER_MPCC_KINEMATIC_NONCONVEX_CONFIG_H
