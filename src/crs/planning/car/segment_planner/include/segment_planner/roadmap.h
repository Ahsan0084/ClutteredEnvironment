#pragma once

#include <commons/obstacle.h>
#include <memory>

namespace crs_planning
{
class Roadmap
{
public:
  // TODO: should be "static environment"
  struct bounds
  {
    double x_min;
    double x_max;
    double y_min;
    double y_max;
  };

  Roadmap(std::shared_ptr<const crs_controls::ObstacleVector> obstacles, double inflation_amount, bounds bounds);
  ~Roadmap();

  void shortestPath(const geometry::Vertex& v1, const geometry::Vertex& v2, std::vector<geometry::Vertex>& path);

  // Return true if the point is not inside the inflated obstacles
  bool pointIsSafe(const geometry::Vertex& v);

  // Visualization
  struct VisualizationInfo
  {
    std::vector<geometry::Vertex> vertices;
    std::vector<std::pair<int, int>> edges;  // refers to the point indices
  };

  void getVisualizationInfo(VisualizationInfo& vis_info) const;
  std::vector<std::vector<geometry::Vertex>> getPolygonVertices() const;

private:
  struct Private;
  std::unique_ptr<Private> impl_;
};

}  // namespace crs_planning
