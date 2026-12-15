#pragma once

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Core>

namespace cluster {

struct Box3d {
    Eigen::Vector3f center;
    Eigen::Vector3f dimensions;
    Eigen::Matrix3f matrix;
};

// Returns the finite XY points on the convex hull in counterclockwise order.
// The first point is not repeated at the end.
std::vector<Eigen::Vector2d> ConvexHull2d(const std::vector<Eigen::Vector2d>& points);

// Returns the four corners in XY coordinates for an ordered convex hull.
// A point or segment produces a rectangle of zero area.
std::optional<std::array<Eigen::Vector2d, 4>> FindMinRectangle(
    const std::vector<Eigen::Vector2d>& hull);

}  // namespace cluster
