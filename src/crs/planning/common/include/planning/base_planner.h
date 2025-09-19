#ifndef SRC_CRS_PLANNING_COMMON_INCLUDE_CONTROLS_BASE_PLANNER
#define SRC_CRS_PLANNING_COMMON_INCLUDE_CONTROLS_BASE_PLANNER

#include <commons/static_track_trajectory.h>
#include <commons/trajectory.h>
#include <commons/obstacle.h>
#include <memory>

namespace crs_planning
{

template <typename TrajectoryType, typename StateType>
class BasePlanner
{
public:
  /**
   * @brief Construct a new Base Planner object
   *
   */
  BasePlanner(){};

  /**
   * @brief Returns the future trajectory for the current state.
   *
   * @param state measured state
   * @param timestamp current timestamp in seconds
   * @return InputType control input to apply
   */
  virtual std::vector<TrajectoryType> getPlannedTrajectory(const StateType state, double timestamp = 0) = 0;

  virtual void setObstacles(std::shared_ptr<const crs_controls::ObstacleVector> obstacles [[maybe_unused]]) {};

  virtual void setInitialState(const StateType& state [[maybe_unused]])
  {
  }

  virtual void setTarget(const geometry::Vertex& target [[maybe_unused]])
  {
  }

  // Return a path, if it should be updated.
  virtual std::optional<std::vector<TrajectoryType>> getPath()
  {
    return std::nullopt;
  }

  ///  Callback to update the planner when the controller obtains a new trajectory
  virtual void controllerTrajectoryCallback(const std::vector<std::vector<double>>& controller_trajectory
                                            [[maybe_unused]])
  {
    std::cerr << "UNIMPLIMENTED" << std::endl;
    abort();
  }

  virtual std::vector<std::vector<double>> getVorEdgesX() = 0;

  virtual std::vector<std::vector<double>> getVorEdgesY() = 0;

  virtual bool goalReached(const StateType state, const std::vector<TrajectoryType>& trajectory) = 0;
};

}  // namespace crs_planning

#endif /* SRC_CRS_PLANNING_COMMON_INCLUDE_CONTROLS_BASE_PLANNER */
