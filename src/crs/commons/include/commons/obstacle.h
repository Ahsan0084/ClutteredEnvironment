#ifndef OBSTACLE_INCLUDE
#define OBSTACLE_INCLUDE

#include <commons/geometry_utils.h>
#include <vector>
#include <memory>
#include <Eigen/Core>

namespace crs_controls
{

class Obstacle
{
public:
  // This struct is used for triangulating an obstacle. It is not meant to represent a triangular
  // obstacle itself

  virtual void getVertices(std::vector<geometry::Vertex>& vertices) const = 0;

  virtual geometry::Polygon<Eigen::Dynamic> inflate(double amount) const = 0;

  virtual void triangulate(std::vector<geometry::Triangle>& triangles) const = 0;

  virtual geometry::Polygon<Eigen::Dynamic> getVertexMatrix() const = 0;
};

class Rectangle : public Obstacle
{
public:
  Rectangle(double x, double y, double width, double height);

  void getVertices(std::vector<geometry::Vertex>& vertices) const override;

  geometry::Polygon<Eigen::Dynamic> inflate(double amount) const override;

  void triangulate(std::vector<geometry::Triangle>& triangles) const override;

  geometry::Polygon<Eigen::Dynamic> getVertexMatrix() const override;

  double getWidth() const;
  double getHeight() const;
  geometry::Vertex getLowerLeft() const;

private:
  geometry::Vertex lower_left_;
  double width_;
  double height_;

  geometry::Polygon<4> vertex_matrix_;
};

class Rhombus : public Obstacle
{
public:
  // The dimensions of the physical yellow rhombus obstacles
  static constexpr double WIDTH = .235;
  static constexpr double HEIGHT = .155;

  Rhombus(double x, double y, double theta_rad);

  void getVertices(std::vector<geometry::Vertex>& vertices) const override;

  geometry::Polygon<Eigen::Dynamic> inflate(double amount) const override;

  void triangulate(std::vector<geometry::Triangle>& triangles) const override;

  geometry::Polygon<Eigen::Dynamic> getVertexMatrix() const override;

private:
  Eigen::Vector2d center_;
  double width_;
  double height_;
  double theta_rad_;  // rotation in radians

  geometry::Polygon<4> vertex_matrix_;
};

typedef std::vector<std::unique_ptr<Obstacle>> ObstacleVector;

// TODO: Add more flexibility to make it not necessarily rectangular
// struct obstacle {
//   Eigen::Vector2d lower_left_;
//   double width_;
//   double height_;

//   obstacle(double x, double y, double width, double height) :
//     lower_left_(x, y), width_(width), height_(height)
//   { }

//   std::vector<ObstacleVertex> get_vertices() const
//   {
//     double llx = lower_left_[0];
//     double lly = lower_left_[1];
//     return {
//       {llx,           lly},
//       {llx,           lly + height_},
//       {llx + width_,  lly + height_},
//       {llx + width_,  lly},
//     };
//   }

//   std::vector<ObstacleEdge> get_edges() const
//   {
//     std::vector<ObstacleVertex> vs = get_vertices();
//     ObstacleVertex ll = vs[0], ul = vs[1], ur = vs[2], lr = vs[3];
//     return {
//       {ll, ul},
//       {ul, ur},
//       {ur, lr},
//       {lr, ll},
//     };
//   }

// };

}  // namespace crs_controls

#endif  // OBSTACLE_INCLUDE
