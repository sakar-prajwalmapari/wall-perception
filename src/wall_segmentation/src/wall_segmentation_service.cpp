#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <Eigen/Dense>
#include <mutex>

#include "wall_segmentation/srv/segment_walls.hpp"

// --------------------------------------------------
class WallSegmentationNode : public rclcpp::Node
{
public:
    WallSegmentationNode()
    : Node("wall_segmentation_service")
    {
        sub_ = this->create_subscription<
            sensor_msgs::msg::PointCloud2>(
            "/points",
            rclcpp::SensorDataQoS(),
            std::bind(&WallSegmentationNode::cloudCallback,
                      this, std::placeholders::_1));

        srv_ = this->create_service<
            wall_segmentation::srv::SegmentWalls>(
            "segment_walls",
            std::bind(&WallSegmentationNode::serviceCallback,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2));

        RCLCPP_INFO(get_logger(),
            "Wall Segmentation Service ready");
    }

private:
    // --------- CALLBACKS ---------
    void cloudCallback(
        const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pcl::fromROSMsg(*msg, *latest_cloud_);
        cloud_received_ = true;
    }

    void serviceCallback(
        const std::shared_ptr<
            wall_segmentation::srv::SegmentWalls::Request>,
        std::shared_ptr<
            wall_segmentation::srv::SegmentWalls::Response> res)
    {
        std::lock_guard<std::mutex> lock(mutex_);

        if (!cloud_received_)
        {
            res->success = false;
            res->message = "No point cloud received yet";
            return;
        }

        std::vector<Eigen::Vector4f> planes;
        bool ok = segmentWalls(latest_cloud_, planes);

        res->success = ok;
        res->wall_count = planes.size();

        for (const auto& p : planes)
            for (int i = 0; i < 4; ++i)
                res->plane_coeffs.push_back(p[i]);

        res->message = ok ? "Segmentation OK" : "Segmentation failed";
    }

    // --------- CORE ALGORITHM (YOUR CODE) ---------
    bool segmentWalls(
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud,
        std::vector<Eigen::Vector4f>& planes_out)
    {
        /* === YOUR EXISTING PIPELINE STARTS HERE === */
        /* Only changes:
           - no file I/O
           - no visualization
           - planes pushed to planes_out
        */

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
            new pcl::PointCloud<pcl::PointXYZ>);

        pcl::VoxelGrid<pcl::PointXYZ> voxel;
        voxel.setInputCloud(cloud);
        voxel.setLeafSize(0.05f, 0.05f, 0.05f);
        voxel.filter(*cloud_ds);

        pcl::PointCloud<pcl::Normal>::Ptr normals(
            new pcl::PointCloud<pcl::Normal>);
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
            new pcl::search::KdTree<pcl::PointXYZ>);

        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
        ne.setInputCloud(cloud_ds);
        ne.setSearchMethod(tree);
        ne.setRadiusSearch(0.2);
        ne.compute(*normals);

        pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(
            new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::Normal>::Ptr wall_normals(
            new pcl::PointCloud<pcl::Normal>);

        for (size_t i = 0; i < normals->size(); ++i)
        {
            if (std::fabs(normals->points[i].normal_z) < 0.8f)
            {
                wall_cloud->push_back(cloud_ds->points[i]);
                wall_normals->push_back(normals->points[i]);
            }
        }

        pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
        reg.setInputCloud(wall_cloud);
        reg.setInputNormals(wall_normals);
        reg.setSearchMethod(tree);
        reg.setSmoothnessThreshold(20.0f / 180.0f * M_PI);
        reg.setMinClusterSize(250);

        std::vector<pcl::PointIndices> clusters;
        reg.extract(clusters);

        for (const auto& c : clusters)
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr cluster(
                new pcl::PointCloud<pcl::PointXYZ>);
            for (int i : c.indices)
                cluster->push_back(wall_cloud->points[i]);

            pcl::SACSegmentation<pcl::PointXYZ> seg;
            pcl::PointIndices inliers;
            pcl::ModelCoefficients coeffs;

            seg.setModelType(pcl::SACMODEL_PLANE);
            seg.setMethodType(pcl::SAC_RANSAC);
            seg.setDistanceThreshold(0.02);
            seg.setInputCloud(cluster);
            seg.segment(inliers, coeffs);

            if (inliers.indices.size() > 500)
            {
                planes_out.emplace_back(
                    coeffs.values[0],
                    coeffs.values[1],
                    coeffs.values[2],
                    coeffs.values[3]);
            }
        }

        return !planes_out.empty();
    }

    // --------- MEMBERS ---------
    rclcpp::Subscription<
        sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    rclcpp::Service<
        wall_segmentation::srv::SegmentWalls>::SharedPtr srv_;

    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_cloud_{
        new pcl::PointCloud<pcl::PointXYZ>};

    bool cloud_received_{false};
    std::mutex mutex_;
};

// --------------------------------------------------
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(
        std::make_shared<WallSegmentationNode>());
    rclcpp::shutdown();
    return 0;
}
