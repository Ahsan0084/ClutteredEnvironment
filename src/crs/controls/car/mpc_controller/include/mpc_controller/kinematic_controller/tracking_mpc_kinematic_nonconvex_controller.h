#pragma once

#include <cmath>
#include <memory>
#include <thread>

#include "commons/filter.h"
#include "commons/trajectory.h"
#include "commons/obstacle.h"
#include <commons/dynamic_point_trajectory.h>
#include "kinematic_model/kinematic_discrete.h"
#include "controls/mpc_controller.h"
#include "mpc_solvers/kinematic_nonconvex_mpc_solver.h"
#include "tracking_mpc_kinematic_nonconvex_config.h"

namespace crs_controls
{
namespace kinematic_controllers
{
class NonconvexController : public MpcController<crs_models::kinematic_model::DiscreteKinematicModel,
                                                 crs_models::kinematic_model::kinematic_car_state,
                                                 crs_models::kinematic_model::kinematic_car_input>
{
public:
  // Constructor, Creates a MPC controller based on the config and a track description (requires changing of pointer to
  // dynamic track)
  NonconvexController(tracking_mpc_kinematic_nonconvex_config config,
                      std::shared_ptr<crs_models::kinematic_model::DiscreteKinematicModel> model,
                      std::shared_ptr<DynamicPointTrajectory> trajectory);
  /**
   * @brief Get the Planned Trajectory.
   * Returns a vector with 4 entries for each step of the horizon
   *
   * @return std::vector<Eigen::VectorXd> vector containing
   * [planned_x, planned_y, planned_velocity, planned_yaw]
   */
  std::optional<std::vector<std::vector<double>>> getPlannedTrajectory() const override;

  /**
   * @brief Executes the MPC controller, returning a new input to apply
   *
   * @param state current measured state of the system
   * @param timestamp current timestamp, will be ignored
   * @return crs_models::kinematic_model::kinematic_car_input
   */
  crs_models::kinematic_model::kinematic_car_input
  getControlInput(crs_models::kinematic_model::kinematic_car_state state, double timestamp = 0) override;

  /// Set the obstacles
  void setObstacles(std::shared_ptr<const ObstacleVector> obstacles);

  /**
   * @brief Returns wether the controller is initialized
   *
   * @return true if controller is already initialized
   * @return false if controller is not initialized
   */
  bool isInitializing() override;

private:
  struct Private;
  Private* impl_;
};

}  // namespace kinematic_controllers

}  // namespace crs_controls
