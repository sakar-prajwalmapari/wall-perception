#include <memory>
#include <vector>
#include <algorithm>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "mmr_wall_detection/srv/detect_walls.hpp"
#include "mmr_wall_detection/msg/wall_info.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/region_growing.h>
#include <pcl/common/centroid.h>
#include <pcl_conversions/pcl_conversions.h>

/* =========================================================
 * WALL SEGMENT STRUCT
 * ========================================================= */
struct WallSegment
{
    int id;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    Eigen::Vector3f centroid;
    float distance_from_sensor;
    float distance_from_previous_wall;
};

/* =========================================================
 * Compute centroid of wall
 * ========================================================= */
Eigen::Vector3f computeCentroid(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
    Eigen::Vector4f c4;
    pcl::compute3DCentroid(*cloud, c4);
    return Eigen::Vector3f(c4[0], c4[1], c4[2]);
}

/* =========================================================
 * Convert OccupancyGrid to PointCloud2
 * ========================================================= */
sensor_msgs::msg::PointCloud2 occupancyGridToPointCloud2(
    const nav_msgs::msg::OccupancyGrid& grid)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    
    for (unsigned int y = 0; y < grid.info.height; ++y)
    {
        for (unsigned int x = 0; x < grid.info.width; ++x)
        {
            int index = x + y * grid.info.width;
            if (grid.data[index] > 50) // Occupied cells
            {
                pcl::PointXYZ point;
                point.x = grid.info.origin.position.x + x * grid.info.resolution;
                point.y = grid.info.origin.position.y + y * grid.info.resolution;
                point.z = 0.0; // Assume 2D grid
                cloud->points.push_back(point);
            }
        }
    }
    
    cloud->width = cloud->points.size();
    cloud->height = 1;
    cloud->is_dense = false;
    
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*cloud, output);
    output.header = grid.header;
    
    return output;
}

/* =========================================================
 * WALL DETECTION SERVICE NODE
 * ========================================================= */
class WallDetectionService : public rclcpp::Node
{
public:
    WallDetectionService() : Node("wall_detection_service")
    {
        // Declare parameters
        this->declare_parameter<double>("voxel_leaf_size", 0.05);
        this->declare_parameter<double>("normal_radius_search", 0.2);
        this->declare_parameter<double>("vertical_threshold", 0.8);
        this->declare_parameter<double>("smoothness_threshold", 20.0);
        this->declare_parameter<int>("min_cluster_size", 250);
        
        // Get parameters
        voxel_leaf_size_ = this->get_parameter("voxel_leaf_size").as_double();
        normal_radius_search_ = this->get_parameter("normal_radius_search").as_double();
        vertical_threshold_ = this->get_parameter("vertical_threshold").as_double();
        smoothness_threshold_ = this->get_parameter("smoothness_threshold").as_double();
        min_cluster_size_ = this->get_parameter("min_cluster_size").as_int();
        
        // Create service
        service_ = this->create_service<mmr_wall_detection::srv::DetectWalls>(
            "detect_walls",
            std::bind(&WallDetectionService::detectWallsCallback, this,
                     std::placeholders::_1, std::placeholders::_2));
        
        RCLCPP_INFO(this->get_logger(), "Wall Detection Service ready");
    }

private:
    void detectWallsCallback(
        const std::shared_ptr<mmr_wall_detection::srv::DetectWalls::Request> request,
        std::shared_ptr<mmr_wall_detection::srv::DetectWalls::Response> response)
    {
        RCLCPP_INFO(this->get_logger(), "Received wall detection request");
        
        try
        {
            sensor_msgs::msg::PointCloud2 input_cloud;
            
            // Handle input type
            if (request->use_pointcloud)
            {
                input_cloud = request->input_cloud;
                RCLCPP_INFO(this->get_logger(), "Processing PointCloud2 input");
            }
            else
            {
                input_cloud = occupancyGridToPointCloud2(request->input_grid);
                RCLCPP_INFO(this->get_logger(), "Processing OccupancyGrid input (converted to PointCloud2)");
            }
            
            // Convert ROS PointCloud2 to PCL
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::fromROSMsg(input_cloud, *cloud);
            
            if (cloud->points.empty())
            {
                response->success = false;
                response->message = "Input cloud is empty";
                RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
                return;
            }
            
            // Process the point cloud
            std::vector<WallSegment> wall_segments = processPointCloud(cloud);
            
            // Convert to ROS message format
            response->walls.clear();
            for (const auto& ws : wall_segments)
            {
                mmr_wall_detection::msg::WallInfo wall_msg;
                wall_msg.id = ws.id;
                
                // Convert PCL cloud to ROS PointCloud2
                pcl::toROSMsg(*ws.cloud, wall_msg.wall_cloud);
                wall_msg.wall_cloud.header = input_cloud.header;
                
                // Set centroid
                wall_msg.centroid.x = ws.centroid[0];
                wall_msg.centroid.y = ws.centroid[1];
                wall_msg.centroid.z = ws.centroid[2];
                
                // Set distances
                wall_msg.distance_from_sensor = ws.distance_from_sensor;
                wall_msg.distance_from_previous_wall = ws.distance_from_previous_wall;
                
                response->walls.push_back(wall_msg);
            }
            
            response->success = true;
            response->message = "Detected " + std::to_string(wall_segments.size()) + " walls";
            RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
        }
        catch (const std::exception& e)
        {
            response->success = false;
            response->message = std::string("Error processing request: ") + e.what();
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
        }
    }
    
    std::vector<WallSegment> processPointCloud(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
    {
        // Downsample
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::VoxelGrid<pcl::PointXYZ> voxel;
        voxel.setInputCloud(cloud);
        voxel.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
        voxel.filter(*cloud_ds);
        
        RCLCPP_INFO(this->get_logger(), "Downsampled cloud: %zu -> %zu points",
                    cloud->points.size(), cloud_ds->points.size());
        
        // Compute normals
        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud_ds);
        
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
        ne.setInputCloud(cloud_ds);
        ne.setSearchMethod(tree);
        ne.setRadiusSearch(normal_radius_search_);
        ne.compute(*normals);
        
        // Extract vertical surfaces (walls)
        pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::Normal>::Ptr wall_normals(new pcl::PointCloud<pcl::Normal>);
        
        for (size_t i = 0; i < normals->size(); ++i)
        {
            if (std::fabs(normals->points[i].normal_z) < vertical_threshold_)
            {
                wall_cloud->points.push_back(cloud_ds->points[i]);
                wall_normals->points.push_back(normals->points[i]);
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "Extracted wall points: %zu", wall_cloud->points.size());
        
        if (wall_cloud->points.empty())
        {
            RCLCPP_WARN(this->get_logger(), "No wall points found");
            return {};
        }
        
        // Region growing segmentation
        pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
        reg.setInputCloud(wall_cloud);
        reg.setInputNormals(wall_normals);
        reg.setSearchMethod(tree);
        reg.setSmoothnessThreshold(smoothness_threshold_ / 180.0 * M_PI);
        reg.setMinClusterSize(min_cluster_size_);
        
        std::vector<pcl::PointIndices> wall_clusters;
        reg.extract(wall_clusters);
        
        RCLCPP_INFO(this->get_logger(), "Found %zu wall clusters", wall_clusters.size());
        
        // Create wall segments
        std::vector<WallSegment> wall_segments;
        
        for (const auto& cluster : wall_clusters)
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(new pcl::PointCloud<pcl::PointXYZ>);
            for (int idx : cluster.indices)
            {
                wall_i->points.push_back(wall_cloud->points[idx]);
            }
            
            WallSegment ws;
            ws.cloud = wall_i;
            ws.centroid = computeCentroid(wall_i);
            ws.distance_from_sensor = ws.centroid.norm();
            wall_segments.push_back(ws);
        }
        
        // Sort by distance from sensor
        std::sort(wall_segments.begin(), wall_segments.end(),
            [](const WallSegment& a, const WallSegment& b)
            {
                return a.distance_from_sensor < b.distance_from_sensor;
            });
        
        // Assign IDs and compute relative distances
        for (size_t i = 0; i < wall_segments.size(); ++i)
        {
            wall_segments[i].id = static_cast<int>(i);
            
            if (i == 0)
            {
                wall_segments[i].distance_from_previous_wall =
                    wall_segments[i].distance_from_sensor;
            }
            else
            {
                wall_segments[i].distance_from_previous_wall =
                    (wall_segments[i].centroid -
                     wall_segments[i - 1].centroid).norm();
            }
        }
        
        return wall_segments;
    }
    
    rclcpp::Service<mmr_wall_detection::srv::DetectWalls>::SharedPtr service_;
    
    // Parameters
    double voxel_leaf_size_;
    double normal_radius_search_;
    double vertical_threshold_;
    double smoothness_threshold_;
    int min_cluster_size_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallDetectionService>());
    rclcpp::shutdown();
    return 0;
}
