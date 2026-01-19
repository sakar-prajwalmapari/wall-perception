#include <memory>
#include <vector>
#include <cmath>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <octomap/octomap.h>
#include <octomap/OcTree.h>

class WallOctomap2DNode : public rclcpp::Node
{
public:
    WallOctomap2DNode()
    : Node("wall_octomap_2d_node"),
      octree_(declare_parameter("resolution", 0.05))
    {
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "/segmented_walls",
            rclcpp::SensorDataQoS(),
            std::bind(&WallOctomap2DNode::cloudCallback, this, std::placeholders::_1)
        );

        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/wall_map",
            10
        );

        frame_id_ = declare_parameter("map_frame", "map");

        RCLCPP_INFO(get_logger(), "Wall 2D Octomap node started");
    }

private:
    /* =========================================================
     * CALLBACK
     * ========================================================= */
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        pcl::fromROSMsg(*msg, cloud);

        if (cloud.empty())
            return;

        insertWallCloud(cloud);
        publish2DMap();
    }

    /* =========================================================
     * PROJECT + INSERT INTO OCTOMAP
     * ========================================================= */
    void insertWallCloud(const pcl::PointCloud<pcl::PointXYZ>& cloud)
    {
        for (const auto& p : cloud.points)
        {
            if (!std::isfinite(p.x) || !std::isfinite(p.y))
                continue;

            octree_.updateNode(
                octomap::point3d(p.x, p.y, 0.0),
                true   // occupied
            );
        }
        octree_.updateInnerOccupancy();
    }

    /* =========================================================
     * OCTOMAP → 2D OCCUPANCY GRID
     * ========================================================= */
    void publish2DMap()
    {
        double min_x, min_y, min_z;
        double max_x, max_y, max_z;

        octree_.getMetricMin(min_x, min_y, min_z);
        octree_.getMetricMax(max_x, max_y, max_z);

        nav_msgs::msg::OccupancyGrid grid;
        grid.header.stamp = now();
        grid.header.frame_id = frame_id_;

        grid.info.resolution = octree_.getResolution();
        grid.info.origin.position.x = min_x;
        grid.info.origin.position.y = min_y;
        grid.info.origin.position.z = 0.0;

        grid.info.width =
            static_cast<uint32_t>((max_x - min_x) / grid.info.resolution) + 1;
        grid.info.height =
            static_cast<uint32_t>((max_y - min_y) / grid.info.resolution) + 1;

        grid.data.assign(grid.info.width * grid.info.height, -1);

        for (auto it = octree_.begin_leafs();
             it != octree_.end_leafs(); ++it)
        {
            if (!octree_.isNodeOccupied(*it))
                continue;

            int x = static_cast<int>(
                (it.getX() - min_x) / grid.info.resolution);
            int y = static_cast<int>(
                (it.getY() - min_y) / grid.info.resolution);

            int idx = y * grid.info.width + x;
            if (idx >= 0 && idx < static_cast<int>(grid.data.size()))
                grid.data[idx] = 100;   // occupied
        }

        map_pub_->publish(grid);
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    octomap::OcTree octree_;
    std::string frame_id_;
};

/* =========================================================
 * MAIN
 * ========================================================= */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallOctomap2DNode>());
    rclcpp::shutdown();
    return 0;
}
