#pragma once

#include <optional>
#include <vector>

#include <pcl/PointIndices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>

#include "box3d.hpp"
#include "types.hpp"

namespace cluster {

struct Cluster {
    PclCloudType::ConstPtr cloud = nullptr;
    pcl::PointIndices::ConstPtr indices = nullptr;

    bool IsValid() const;
    PclCloudType::Ptr GetClusterCloud();
    std::optional<Box3d> GetObb() const;
    std::optional<Box3d> GetVerticalObb() const;
};


class ClusterExtractor {
public:
    ClusterExtractor(double tolerance, int min_cluster_size, int max_cluster_size);
    std::vector<Cluster> Extract(const PclCloudType::ConstPtr& cloud);

private:
    pcl::VoxelGrid<PclPointType> voxel_grid_;
    pcl::EuclideanClusterExtraction<PclPointType> euclidean_cluster_;
};

}  // namespace cluster
