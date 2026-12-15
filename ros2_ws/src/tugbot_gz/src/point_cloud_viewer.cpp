#include "clustering.hpp"

#include <iostream>
#include <string>
#include <string_view>

#include <Eigen/Geometry>
#include <pcl/common/io.h>
#include <pcl/conversions.h>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>

namespace vis = pcl::visualization;

int main(int argc, char* argv[]) {
    const bool vertical = argc == 3 && std::string_view(argv[2]) == "--vertical";
    if (argc != 2 && !vertical) {
        std::cerr << "Usage: " << argv[0] << " <cloud.pcd> [--vertical]\n";
        return 2;
    }

    pcl::PCLPointCloud2 pcd;
    if (pcl::io::loadPCDFile(argv[1], pcd) < 0) {
        return 1;
    }
    if (pcl::getFieldIndex(pcd, "x") == -1 || pcl::getFieldIndex(pcd, "y") == -1 ||
        pcl::getFieldIndex(pcd, "z") == -1) {
        std::cerr << "PCD must contain x, y and z fields.\n";
        return 1;
    }

    auto cloud = pcl::make_shared<PclCloudType>();
    if (pcl::getFieldIndex(pcd, "rgb") >= 0 || pcl::getFieldIndex(pcd, "rgba") >= 0) {
        pcl::fromPCLPointCloud2(pcd, *cloud);
    } else {
        pcl::PointCloud<pcl::PointXYZ> xyz;
        pcl::fromPCLPointCloud2(pcd, xyz);
        pcl::copyPointCloud(xyz, *cloud);
        for (auto& point : *cloud) {
            point.r = point.g = point.b = 230;
        }
    }

    // The ASCII PCD reader can leave is_dense set for infinite coordinates.
    cloud->is_dense = false;
    pcl::Indices finite_indices;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, finite_indices);
    if (cloud->empty()) {
        std::cerr << "No finite points in " << argv[1] << '\n';
        return 1;
    }

    cluster::ClusterExtractor extractor(0.3, 50, 20000);
    const auto clusters = extractor.Extract(cloud);
    std::cout << "Points: " << cloud->size() << ", clusters: " << clusters.size() << std::endl;

    vis::PCLVisualizer viewer("LiDAR clusters");
    viewer.setBackgroundColor(0.08, 0.08, 0.10);
    vis::PointCloudColorHandlerRGBField<PclPointType> rgb(cloud);
    viewer.addPointCloud<PclPointType>(cloud, rgb, "lidar_cloud");
    viewer.setPointCloudRenderingProperties(vis::PCL_VISUALIZER_POINT_SIZE, 2, "lidar_cloud");

    for (std::size_t i = 0; i < clusters.size(); ++i) {
        const auto box = vertical ? clusters[i].GetVerticalObb() : clusters[i].GetObb();
        if (!box) {
            continue;
        }

        const auto id = "cluster_box_" + std::to_string(i);
        viewer.addCube(box->center, Eigen::Quaternionf(box->matrix),
                       box->dimensions.x(), box->dimensions.y(), box->dimensions.z(), id);
        viewer.setShapeRenderingProperties(vis::PCL_VISUALIZER_REPRESENTATION,
                                           vis::PCL_VISUALIZER_REPRESENTATION_WIREFRAME, id);
        viewer.setShapeRenderingProperties(vis::PCL_VISUALIZER_COLOR, 0.0, 1.0, 1.0, id);
    }

    viewer.addCoordinateSystem(1.0);
    viewer.resetCamera();
    viewer.spin();
    return 0;
}
