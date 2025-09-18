#pragma once

#include <commons/geometry_utils.h>
#include <commons/obstacle.h>
#include <memory>
#include <optional>

namespace crs_planning
{
class PathProgressor
{
public:
  PathProgressor(int n_segments, double buffer, std::shared_ptr<const crs_controls::ObstacleVector> obstacles);
  ~PathProgressor();

  std::vector<geometry::Vertex> set_path(const std::vector<geometry::Vertex>& shortest_path);

  std::optional<std::vector<geometry::Vertex>> update_path(const std::vector<geometry::Vertex>& prefix);
  double compute_tail_length();

  // Needed for visualization
  void get_path(std::vector<geometry::Vertex>& plan) const;

private:
  struct Private;
  std::unique_ptr<Private> impl_;
};

}  // end namespace crs_planning
