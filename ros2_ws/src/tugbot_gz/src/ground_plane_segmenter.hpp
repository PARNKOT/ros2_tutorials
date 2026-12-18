#pragma once

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>

#include "types.hpp"

class GroundPlaneSegmenter {
public:
    struct Result {
        pcl::ModelCoefficients coefficients;
        pcl::PointIndices::Ptr ground_indices;
        PclCloudType::ConstPtr obstacles;
    };

    GroundPlaneSegmenter(double eps_angle_deg, double distance_threshold);
    Result Segment(const PclCloudType::ConstPtr& cloud) const;

private:
    double eps_angle_ = 0.0;
    double distance_threshold_ = 0.0;
};
