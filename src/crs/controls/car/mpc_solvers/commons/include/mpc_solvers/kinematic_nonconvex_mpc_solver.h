#pragma once
#include <memory>

#include <Eigen/Core>
#include <kinematic_model/kinematic_params.h>
#include <commons/obstacle.h>

namespace mpc_solvers
{
namespace kinematic_solvers
{
struct mpc_nonconvex_solver_config
{
  double xmin;
  double xmax;
  double ymin;
  double ymax;
  int horizon_length;
  int num_obstacles;
  int num_segments;
  bool euclidean_offset_cost;
};

class NonconvexSolver
{
public:
  struct tracking_costs
  {
    double Q1;
    double Q2;
    double R1;
    double R2;
  };

  struct obstacle_plane
  {
    double xi[2];
    double mu;
  };

  struct kbm_state
  {
    double x;
    double y;
    double yaw;
    double velocity;
    double torque;
    double steer;
  };

  struct kbm_input
  {
    double dTorque;
    double dSteer;
    std::vector<obstacle_plane> planes;
  };

  struct kbm_params
  {
    tracking_costs costs;
    std::shared_ptr<const crs_models::kinematic_model::kinematic_params> car_params;
    std::shared_ptr<const crs_controls::ObstacleVector> obstacles;
  };

  struct seg_state
  {
    double x;
    double y;
  };

  struct seg_input
  {
    double dx;
    double dy;
    std::vector<obstacle_plane> planes;
  };

  struct seg_params
  {
    double x_target;
    double y_target;
    std::shared_ptr<const crs_models::kinematic_model::kinematic_params> car_params;
    std::shared_ptr<const crs_controls::ObstacleVector> obstacles;
  };

  struct solver_solution
  {
    std::vector<kbm_state> kbm_states;
    std::vector<kbm_input> kbm_inputs;
    kbm_state ref;

    std::vector<seg_state> seg_states;
    std::vector<seg_input> seg_inputs;

    solver_solution(const mpc_nonconvex_solver_config& solver_config)
    {
      // Initialize the last solution
      kbm_states = std::vector<kbm_state>(solver_config.horizon_length + 1);
      kbm_inputs = std::vector<kbm_input>(solver_config.horizon_length);
      seg_states = std::vector<seg_state>(solver_config.num_segments + 1);
      seg_inputs = std::vector<seg_input>(solver_config.num_segments);
      for (auto& input : kbm_inputs)
      {
        input.planes = std::vector<obstacle_plane>(solver_config.num_obstacles);
      }
      for (auto& input : seg_inputs)
      {
        input.planes = std::vector<obstacle_plane>(solver_config.num_obstacles);
      }
    }
  };

  virtual void setParams(const kbm_params& kbm_params, const seg_params& seg_params) = 0;

  virtual void updateTarget(double x, double y) = 0;

  virtual void setInitialState(const kbm_state& state) = 0;

  virtual void setGuesses(const solver_solution& guess) = 0;

  virtual int solve(const kbm_state& state) = 0;

  virtual double computeCost(void) = 0;

  virtual void getSolution(solver_solution& solution) const = 0;

  virtual void printDebugInfo() const = 0;
};

}  // namespace kinematic_solvers
}  // namespace mpc_solvers
