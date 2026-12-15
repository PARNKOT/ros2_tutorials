#include "clustering.hpp"

#include <algorithm>
#include <limits>
#include <utility>

#include <pcl/common/centroid.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/search/kdtree.h>

namespace cluster {

bool Cluster::IsValid() const {
    if (!cloud || !indices || indices->indices.empty()) {
        return false;
    }

    for (const auto index : indices->indices) {
        if (index < 0 || static_cast<std::size_t>(index) >= cloud->size()) {
            return false;
        }
    }

    return true;
}

PclCloudType::Ptr Cluster::GetClusterCloud() {
    if(!IsValid()) {
        return nullptr;
    }

    PclCloudType::Ptr cloud_filtered(new PclCloudType);

    // Populate cloud and indices->indices (e.g., indices->indices = {0, 2, 5};)

    pcl::ExtractIndices<PclPointType> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(indices);
    extract.setNegative(false); // false = keep indexed points; true = remove indexed points
    extract.filter(*cloud_filtered);

    return cloud_filtered;
}

std::optional<Box3d> Cluster::GetObb() const {
    if(!IsValid()) {
        return std::nullopt;
    }

    Eigen::Vector3f centroid;
    Box3d box;

    const auto valid_points = pcl::computeCentroidAndOBB(
        *cloud,
        indices->indices,
        centroid,
        box.center,
        box.dimensions,
        box.matrix
    );

    if (valid_points == 0) {
        return std::nullopt;
    }

    return box;
}

std::optional<Box3d> Cluster::GetVerticalObb() const {
    if(!IsValid()) {
        return std::nullopt;
    }

    std::vector<Eigen::Vector2d> points;
    points.reserve(indices->indices.size());
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -min_z;
    for (const auto index : indices->indices) {
        const auto& point = (*cloud)[index];
        if (!pcl::isFinite(point)) {
            continue;
        }
        points.emplace_back(point.x, point.y);
        min_z = std::min(min_z, static_cast<double>(point.z));
        max_z = std::max(max_z, static_cast<double>(point.z));
    }

    const auto rectangle = FindMinRectangle(ConvexHull2d(points));
    if (!rectangle) {
        return std::nullopt;
    }

    const auto& corners = *rectangle;
    const Eigen::Vector2d edge_x = corners[1] - corners[0];
    const Eigen::Vector2d edge_y = corners[3] - corners[0];
    const Eigen::Vector2d center_xy = corners[0] + 0.5 * (corners[2] - corners[0]);

    Box3d box;
    box.center = Eigen::Vector3f(center_xy.x(), center_xy.y(), (min_z + max_z) / 2.0);
    box.dimensions = Eigen::Vector3f(edge_x.norm(), edge_y.norm(), max_z - min_z);
    box.matrix = Eigen::Matrix3f::Identity();
    // Use the longer edge to recover the orientation of a thin or flat box.
    if (box.dimensions.x() > 0.0f || box.dimensions.y() > 0.0f) {
        Eigen::Vector2d x_axis;
        if (box.dimensions.x() >= box.dimensions.y()) {
            x_axis = edge_x.normalized();
        } else {
            x_axis = Eigen::Vector2d(edge_y.y(), -edge_y.x()).normalized();
        }
        box.matrix.col(0) = Eigen::Vector3f(x_axis.x(), x_axis.y(), 0.0f);
        box.matrix.col(1) = Eigen::Vector3f(-x_axis.y(), x_axis.x(), 0.0f);
    }
    return box;
}

ClusterExtractor::ClusterExtractor(double tolerance, int min_cluster_size, int max_cluster_size) {
    voxel_grid_.setLeafSize (0.1f, 0.1f, 0.1f);

    euclidean_cluster_.setClusterTolerance(tolerance);
    euclidean_cluster_.setMinClusterSize(min_cluster_size);
    euclidean_cluster_.setMaxClusterSize(max_cluster_size);
}


std::vector<Cluster> ClusterExtractor::Extract(const PclCloudType::ConstPtr& cloud) {
    // Voxel filtering
    PclCloudType::Ptr cloud_filtered(new PclCloudType);
    voxel_grid_.setInputCloud(cloud);
    voxel_grid_.filter(*cloud_filtered);

    // Create KDTree
    pcl::search::KdTree<PclPointType>::Ptr tree (new pcl::search::KdTree<PclPointType>);
    tree->setInputCloud(cloud_filtered);
    euclidean_cluster_.setSearchMethod(tree);

    // Extract clusters indices
    std::vector<pcl::PointIndices> cluster_indices;
    euclidean_cluster_.setInputCloud(cloud_filtered);
    euclidean_cluster_.extract(cluster_indices);

    // These indices address the filtered cloud.
    std::vector<Cluster> clusters;
    clusters.reserve(cluster_indices.size());
    for (auto& indices : cluster_indices) {
        clusters.push_back(Cluster{
            cloud_filtered, pcl::make_shared<pcl::PointIndices>(std::move(indices))
        });
    }
    return clusters;
}
}  // namespace cluster
