#ifndef COMMONS_GEOMETRY_UTILS_INCLUDE
#define COMMONS_GEOMETRY_UTILS_INCLUDE

#include <Eigen/Core>
#include <Eigen/Geometry>

// In this header file, we define common transformations for polygons.
// Polygons are represented as 2 x N matrices, where N is the number of vertices. These matrices
// are implemented with Eigen

namespace geometry
{

/////////////////////////////// DEFINITIONS /////////////////////////////////

template <int N = Eigen::Dynamic>
using Polygon = Eigen::Matrix<double, 2, N>;

using Vertex = Eigen::Vector2d;

struct Triangle
{
  Vertex v1;
  Vertex v2;
  Vertex v3;

  Triangle(const Vertex& v1_, const Vertex& v2_, const Vertex& v3_) : v1(v1_), v2(v2_), v3(v3_)
  {
  }
};

template <int N>
Polygon<N> create(std::array<Vertex, N> vertices);

template <int N>
Polygon<N> transform(const Polygon<N>& polygon, double theta_rad = 0.0, double xOffset = 0.0, double yOffset = 0.0);

template <int N>
void triangulate(const Polygon<N>& polygon, std::vector<Triangle>& triangles);

/*
 * @param poly1: a polygon represented by a 2x4 matrix, where each column is an xy-coordinate of a
 *               vertex
 * @param poly2: another polygon, with the same representation as poly1
 * @returns: the shortest distance between any two points in poly1 and poly2
 * Also returns the two nearest points, on polygons 1 and 2, respectively
 */
template <int N1, int N2>
double closest_points(const Polygon<N1>& polygon1, const Polygon<N2>& polygon2, Vertex& point1, Vertex& point2);

/////////////////////////////// IMPLEMENTATIONS //////////////////////////////

template <int N>
Polygon<N> create(std::array<Vertex, N> vertices)
{
  Polygon<N> polygon;
  for (int i = 0; i < polygon.cols(); ++i)
  {
    polygon.col(i) = vertices[i];
  }
  return polygon;
}

template <int N>
Polygon<N> transform(const Polygon<N>& polygon, double theta_rad, double xOffset, double yOffset)
{
  Eigen::Rotation2Dd rotation(theta_rad);
  Eigen::Translation<double, 2> translation(xOffset, yOffset);
  Eigen::Transform<double, 2, Eigen::Affine> transform = translation * rotation;

  return transform * polygon;
}

template <int N>
void triangulate(const Polygon<N>& polygon, std::vector<Triangle>& triangles)
{
  // Triangulate with a very naive implementation
  for (int i = 1; i < polygon.cols() - 1; ++i)
  {
    triangles.emplace_back(polygon.col(0), polygon.col(i), polygon.col(i + 1));
  }
}

static double squaredDistance(const Eigen::Vector2d& p1, const Eigen::Vector2d& p2)
{
  return (p1 - p2).squaredNorm();
}

static double pointToSegmentSquaredDistance(const Eigen::Vector2d& p, const Eigen::Vector2d& v1,
                                            const Eigen::Vector2d& v2, Eigen::Vector2d& closestPoint)
{
  Eigen::Vector2d segment = v2 - v1;
  Eigen::Vector2d pointToV1 = p - v1;

  double t = pointToV1.dot(segment) / segment.squaredNorm();
  t = std::max(0.0, std::min(1.0, t));  // Clamp t to [0, 1]

  closestPoint = v1 + t * segment;
  return squaredDistance(p, closestPoint);
}

template <int N1, int N2>
double closest_points(const Polygon<N1>& polygon1, const Polygon<N2>& polygon2, Vertex& point1, Vertex& point2)
{
  double minDistSquared = std::numeric_limits<double>::max();

  // Check distances between all pairs of edges (each polygon has 4 edges)
  for (int i = 0; i < polygon1.cols(); ++i)
  {
    // Vertices for polygon 1 edge
    Eigen::Vector2d p1_1 = polygon1.col(i);
    Eigen::Vector2d p1_2 = polygon1.col((i + 1) % polygon1.cols());  // Loop around to the first vertex

    for (int j = 0; j < polygon2.cols(); ++j)
    {
      // Vertices for polygon 2 edge
      Eigen::Vector2d p2_1 = polygon2.col(j);
      Eigen::Vector2d p2_2 = polygon2.col((j + 1) % polygon2.cols());

      Eigen::Vector2d closestPoint;
      double distSquared = pointToSegmentSquaredDistance(p1_1, p2_1, p2_2, closestPoint);
      if (distSquared < minDistSquared)
      {
        minDistSquared = distSquared;
        point1 = p1_1;
        point2 = closestPoint;
      }

      distSquared = pointToSegmentSquaredDistance(p1_2, p2_1, p2_2, closestPoint);
      if (distSquared < minDistSquared)
      {
        minDistSquared = distSquared;
        point1 = p1_2;
        point2 = closestPoint;
      }

      distSquared = pointToSegmentSquaredDistance(p2_1, p1_1, p1_2, closestPoint);
      if (distSquared < minDistSquared)
      {
        minDistSquared = distSquared;
        point1 = closestPoint;
        point2 = p2_1;
      }

      distSquared = pointToSegmentSquaredDistance(p2_2, p1_1, p1_2, closestPoint);
      if (distSquared < minDistSquared)
      {
        minDistSquared = distSquared;
        point1 = closestPoint;
        point2 = p2_2;
      }
    }
  }

  return std::sqrt(minDistSquared);  // Return the actual distance
}

}  // end namespace geometry

#endif  // COMMONS_GEOMETRY_UTILS_INCLUDE
