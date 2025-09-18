#pragma once

#include "mpc_solvers/kinematic_nonconvex_mpc_solver.h"
#include <kinematic_model/kinematic_params.h>

#include <memory>

namespace mpc_solvers
{
namespace kinematic_solvers
{
class AcadosNonconvexSolver : public NonconvexSolver
{
public:
  AcadosNonconvexSolver(const mpc_nonconvex_solver_config& config);
  ~AcadosNonconvexSolver();

  void setParams(const kbm_params& kbm_params, const seg_params& seg_params) override;

  void updateTarget(double x, double y) override;

  void setInitialState(const kbm_state& state) override;

  void setGuesses(const solver_solution& guess) override;

  /**
   * @brief Solves the optimization problems and stores the solution in x and u.
   *
   * @param x State array or point with size N*StateDimenstion
   * @param u Input array or point with size N*Inputdimension
   * @return int, return code. If no error occurred, return code is zero
   * @return double, the cost
   */
  int solve(const kbm_state& kbm_state) override;

  double computeCost(void) override;

  /**
   * @brief Get the Last Solution and stores it in x and u
   *
   * @param x states, size state dimension x horizon length
   * @param u input, size state dimension x horizon length
   */
  void getSolution(solver_solution& solution) const override;

  void printDebugInfo() const override;

private:
  struct Private;
  std::unique_ptr<Private> impl_;
};

}  // namespace kinematic_solvers
}  // namespace mpc_solvers
