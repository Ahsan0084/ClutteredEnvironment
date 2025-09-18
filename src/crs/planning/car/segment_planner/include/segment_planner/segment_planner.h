#pragma once

#include <planning/base_planner.h>
#include <planning/cartesian_reference_point.h>
#include <memory>
#include <vector>
#include <boost/function.hpp>
#include <segment_planner/roadmap.h>
#include <kinematic_model/kinematic_car_state.h>
#include "kinematic_model/kinematic_discrete.h"
#include <commons/obstacle.h>

namespace crs_planning
{
class SegmentPlanner : public BasePlanner<cartesian_reference_point, crs_models::kinematic_model::kinematic_car_state>
{
public:
  struct Config
  {
    // The number of offset cost segments between the reference and the intermediate target
    int num_segments = 3;

    // If we are within this distance of the goal, we send the goal_reached flag
    double goal_reached_buffer = .02;

    // The offset cost segments do not need to avoid the obstacles. Only works for convex
    // steady output spaces. If this flag is set, most of this planner is unneeded.
    bool euclidean_offset_cost = false;

    // The bounds of the environment. Obstacles are allowed to be outside fo these bounds, but the
    // planner should not direct the vehicle outside of these bounds.
    struct bounds
    {
      double x_min = 0;
      double x_max = 0;
      double y_min = 0;
      double y_max = 0;
    };
    bounds bounds;
  };

  // Initialization functions
  SegmentPlanner(std::unique_ptr<crs_models::kinematic_model::DiscreteKinematicModel> model,
                 std::unique_ptr<Config> config);
  ~SegmentPlanner();
  void setObstacles(std::shared_ptr<const crs_controls::ObstacleVector> obstacles) override;
  void setInitialState(const crs_models::kinematic_model::kinematic_car_state& state) override;
  void setTarget(const geometry::Vertex& target) override;
  bool setupComplete();

  void controllerTrajectoryCallback(const std::vector<std::vector<double>>& controller_trajectory) override;

  /// Visualization functions
  void getRoadMapVisualization(Roadmap::VisualizationInfo& vis_info) const;
  void getPlanVisualization(std::vector<geometry::Vertex>& plan) const;
  std::vector<std::vector<geometry::Vertex>> getInflatedObstacles() const;

  std::optional<std::vector<cartesian_reference_point>> getPath() override;

  // The following functions are inherited, but unused
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
  std::vector<cartesian_reference_point>
  getPlannedTrajectory(const crs_models::kinematic_model::kinematic_car_state state, double timestamp = 0) override
  {
    return {};
  }

  bool goalReached(const crs_models::kinematic_model::kinematic_car_state state,
                   const std::vector<cartesian_reference_point>& trajectory) override
  {
    return false;
  }

  std::vector<std::vector<double>> getVorEdgesX() override
  {
    return {};
  }
  std::vector<std::vector<double>> getVorEdgesY() override
  {
    return {};
  }
#pragma GCC diagnostic pop

private:
  struct Private;
  std::unique_ptr<Private> impl_;
};
}  // namespace crs_planning
