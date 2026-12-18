#include "ground_plane_segmenter.hpp"

#include <pcl/common/angles.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>


GroundPlaneSegmenter::GroundPlaneSegmenter(double eps_angle_deg, double distance_threshold) 
    : eps_angle_{pcl::deg2rad(eps_angle_deg)}, distance_threshold_{distance_threshold} {}

GroundPlaneSegmenter::Result GroundPlaneSegmenter::Segment(
    const PclCloudType::ConstPtr& cloud) const {
    Result result{{}, pcl::make_shared<pcl::PointIndices>(), cloud};
    if (cloud->size() < 3) {
        return result;
    }

    pcl::SACSegmentation<PclPointType> segmentation;
    segmentation.setOptimizeCoefficients(true);
    segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    segmentation.setMethodType(pcl::SAC_RANSAC);
    segmentation.setAxis(Eigen::Vector3f::UnitZ());

    segmentation.setEpsAngle(eps_angle_);
    segmentation.setDistanceThreshold(distance_threshold_);
    segmentation.setInputCloud(cloud);
    segmentation.segment(*result.ground_indices, result.coefficients);

    if (!result.ground_indices->indices.empty()) {
        auto obstacles = pcl::make_shared<PclCloudType>();
        pcl::ExtractIndices<PclPointType> extract;
        extract.setInputCloud(cloud);
        extract.setIndices(result.ground_indices);
        extract.setNegative(true);
        extract.filter(*obstacles);
        result.obstacles = obstacles;
    }

    return result;
}
