#include <optional>

#include <pcl/ModelCoefficients.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <iomanip> // for setw, setfill


using PclPointType = pcl::PointXYZRGB;
using PclCloudType = pcl::PointCloud<PclPointType>;

namespace cluster {

struct Box3d {
    Eigen::Vector3f center;
    Eigen::Vector3f dimensions;
    Eigen::Matrix3f matrix;
};

struct Cluster {
    PclCloudType::ConstPtr cloud = nullptr;
    pcl::PointIndices::ConstPtr indices = nullptr;

    PclCloudType::Ptr GetClusterCloud() {
        if (!cloud || !indices) {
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

    std::optional<Box3d> GetObb() const {
        if (!cloud || !indices || indices->indices.empty()) {
            return std::nullopt;
        }

        for (const auto index : indices->indices) {
            if (index < 0 || static_cast<std::size_t>(index) >= cloud->size()) {
                return std::nullopt;
            }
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
};

class ClusterExtractor {
public:
    ClusterExtractor(double tolerance, int min_cluster_size, int max_cluster_size) {
        voxel_grid_.setLeafSize (0.1f, 0.1f, 0.1f);

        euclidean_cluster_.setClusterTolerance(tolerance);
        euclidean_cluster_.setMinClusterSize(min_cluster_size);
        euclidean_cluster_.setMaxClusterSize(max_cluster_size);
    }

    std::vector<Cluster> Extract(const PclCloudType::ConstPtr& cloud) {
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

private:
    pcl::VoxelGrid<PclPointType> voxel_grid_;
    pcl::EuclideanClusterExtraction<PclPointType> euclidean_cluster_;
};
}  // namespace cluster


int main(int argc, char* argv[]) {
    pcl::PCDReader reader;
    pcl::PointCloud<PclPointType>::Ptr cloud (new pcl::PointCloud<PclPointType>);
    if (reader.read("cloud_cluster.pcd", *cloud) < 0) {
        return 1;
    }

    // The ASCII PCD reader can leave is_dense true for coordinates at infinity.
    cloud->is_dense = false;
    pcl::Indices finite_indices;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, finite_indices);

    // Clusters
    cluster::ClusterExtractor extractor(0.5, 50, 20000);
    const auto clusters = extractor.Extract(cloud);

    // Visualization

    namespace vis = pcl::visualization;
    vis::PCLVisualizer viewer("LiDAR clusters");
    viewer.setBackgroundColor(0.08, 0.08, 0.10);

    // Сохраняем цвета точек из PCD.
    vis::PointCloudColorHandlerRGBField<PclPointType> rgb(cloud);
    viewer.addPointCloud<PclPointType>(cloud, rgb, "raw_cloud");
    viewer.setPointCloudRenderingProperties(
        vis::PCL_VISUALIZER_POINT_SIZE, 2, "raw_cloud");

    int idx = 0;
    for (const auto& cl : clusters) {
        const auto box = cl.GetObb();
        const std::string id = "cluster_box_" + std::to_string(idx);

        if (box) {
            std::cout << "New Obb box: x = " << box->center.x() << std::endl;
            viewer.addCube(box->center, Eigen::Quaternionf(box->matrix),
                        box->dimensions.x(), box->dimensions.y(), box->dimensions.z(),
                        id);
            idx++;
        }
    }

    viewer.addCoordinateSystem(1.0);
    viewer.resetCamera();
    viewer.spin();

    // pcl::visualization::CloudViewer viewer("Cloud Viewer");
    // std::cout << "Size: " << cloud->points.size() << std::endl; 
    // viewer.showCloud(cloud);
    // while (!viewer.wasStopped ())
    // {
    // }

    return 0;
}
