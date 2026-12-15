#include "box3d.hpp"

#include <algorithm>
#include <limits>

#include <boost/geometry.hpp>

namespace bg = boost::geometry;

namespace cluster {

std::vector<Eigen::Vector2d> ConvexHull2d(const std::vector<Eigen::Vector2d>& points) {
    using BoostPoint = bg::model::d2::point_xy<double>;
    bg::model::multi_point<BoostPoint> finite_points;
    finite_points.reserve(points.size());
    for (const auto& point : points) {
        if (point.allFinite()) {
            finite_points.emplace_back(point.x(), point.y());
        }
    }
    if (finite_points.empty()) {
        return {};
    }

    bg::model::ring<BoostPoint, false, false> ring;
    bg::convex_hull(finite_points, ring);

    std::vector<Eigen::Vector2d> hull;
    hull.reserve(ring.size());
    for (const auto& point : ring) {
        const Eigen::Vector2d vertex(point.x(), point.y());
        if (hull.empty() || hull.back() != vertex) {
            hull.push_back(vertex);
        }
    }
    if (hull.size() > 1 && hull.front() == hull.back()) {
        hull.pop_back();
    }
    return hull;
}

std::optional<std::array<Eigen::Vector2d, 4>> FindMinRectangle(
    const std::vector<Eigen::Vector2d>& hull) {
    if (hull.empty()) {
        return std::nullopt;
    }

    const Eigen::Vector2d& origin = hull.front();
    std::array<Eigen::Vector2d, 4> corners{origin, origin, origin, origin};
    double min_area = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < hull.size(); ++i) {
        const Eigen::Vector2d edge = hull[(i + 1) % hull.size()] - hull[i];
        if (edge.isZero(0.0)) {
            continue;
        }

        const Eigen::Vector2d u = edge.normalized();
        const Eigen::Vector2d v(-u.y(), u.x());
        double min_u = 0.0;
        double max_u = 0.0;
        double min_v = 0.0;
        double max_v = 0.0;
        for (const auto& point : hull) {
            const Eigen::Vector2d offset = point - origin;
            const double projected_u = u.dot(offset);
            const double projected_v = v.dot(offset);
            min_u = std::min(min_u, projected_u);
            max_u = std::max(max_u, projected_u);
            min_v = std::min(min_v, projected_v);
            max_v = std::max(max_v, projected_v);
        }

        const double area = (max_u - min_u) * (max_v - min_v);
        if (area < min_area) {
            min_area = area;
            corners = {
                origin + min_u * u + min_v * v,
                origin + max_u * u + min_v * v,
                origin + max_u * u + max_v * v,
                origin + min_u * u + max_v * v
            };
        }
    }
    return corners;
}

}  // namespace cluster
