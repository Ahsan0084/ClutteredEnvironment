#pragma once

#include <commons/geometry_utils.h>
#include <memory>

namespace crs_planning
{
class PolygonTree
{
public:
  // An Id corresponding to the polygon. Guaranteed to start at 0 increase by 1 for each polygon.
  typedef int PolygonId;

  // Struct referring to a specific vertex inside of a polygon. Used for the AABB tree.
  struct VertexLookup
  {
    PolygonId polygon_idx;
    int point_idx;
  };

  PolygonTree();
  ~PolygonTree();

  // Insert a polygon into the tree
  PolygonId insert(const geometry::Polygon<>& polygon);

  // There are three visibility functions for determining if two points are visible.
  // The points are specified either by coordinates or by their indices.
  //
  // If the points are distinct from vertex polygon vertices:
  //  Checks if the segment between intersects with a polygon edge
  // If (at least) one of the points is a polygon vertex
  //  Additionally checks that the segment does not lead into any polygon
  // If the points form the edge of a polygon:
  //  Numerical error is possible. Instead use the function visible_polygon_edge, which ensures
  //  that this polygon edge does not intersect another polygon edge.
  //
  // Note: for simplicity, we assume general position, i.e. no three points are collinear.
  // This includes polygons and query points. If a point corresponds exactly to a polygon vertex,
  // it should be passed in as a VertexLookup.
  //
  // Note: if two points are strictly inside of a polygon, they are visible!

  bool visible(const VertexLookup& v1, const VertexLookup& v2);
  bool visible(const VertexLookup& v1, const geometry::Vertex& v2);
  bool visible(const geometry::Vertex& v1, const geometry::Vertex& v2);

  bool visible_polygon_edge(const VertexLookup& v1, const VertexLookup& v2);

  // Given a vertex that might be inside a polygon, find the closest point
  // outside the polygons
  geometry::Vertex closest_point_outside_polygons(const geometry::Vertex& v);

  // Returns true if the point is outside of all the polygons
  bool point_is_safe(const geometry::Vertex& v);

  /// Visualization
  std::vector<std::vector<geometry::Vertex>> getPolygonVertices() const;

private:
  struct Private;
  std::unique_ptr<Private> impl_;
};

}  // end namespace crs_planning
