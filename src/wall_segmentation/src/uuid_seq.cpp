#include <iostream>
#include <cmath>
#include <vector>
#include <algorithm>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_types.h>

#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>

#include <pcl/segmentation/region_growing.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>

#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/common/centroid.h>

/* =========================================================
 * WALL SEGMENT STRUCT
 * ========================================================= */
struct WallSegment
{
    int id;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    pcl::ModelCoefficients plane;

    Eigen::Vector3f centroid;

    float distance_from_sensor;
    float distance_from_previous_wall;

    int r, g, b;
};

/* =========================================================
 * Compute centroid of wall
 * ========================================================= */
Eigen::Vector3f computeCentroid(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
    Eigen::Vector4f c4;
    pcl::compute3DCentroid(*cloud, c4);
    return Eigen::Vector3f(c4[0], c4[1], c4[2]);
}

/* =========================================================
 * Human-readable color name
 * ========================================================= */
std::string colorNameFromRGB(int r, int g, int b)
{
    if (r > 200 && g < 80  && b < 80)  return "Red";
    if (r < 80  && g > 200 && b < 80)  return "Green";
    if (r < 80  && g < 80  && b > 200) return "Blue";
    if (r > 200 && g > 200 && b < 80)  return "Yellow";
    if (r > 200 && g < 80  && b > 200) return "Magenta";
    if (r < 80  && g > 200 && b > 200) return "Cyan";
    return "Mixed Color";
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./wall_segmentation_livox data.pcd\n";
        return -1;
    }

    /* ================= Load RAW PCD ================= */
    pcl::PCLPointCloud2 cloud_blob;
    pcl::io::loadPCDFile(argv[1], cloud_blob);

    int x_off = -1, y_off = -1, z_off = -1;
    for (const auto& f : cloud_blob.fields)
    {
        if (f.name == "x") x_off = f.offset;
        if (f.name == "y") y_off = f.offset;
        if (f.name == "z") z_off = f.offset;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    cloud->points.resize(cloud_blob.width * cloud_blob.height);

    for (size_t i = 0; i < cloud->points.size(); ++i)
    {
        const uint8_t* ptr = &cloud_blob.data[i * cloud_blob.point_step];
        cloud->points[i].x = (*reinterpret_cast<const int*>(ptr + x_off)) * 0.001f;
        cloud->points[i].y = (*reinterpret_cast<const int*>(ptr + y_off)) * 0.001f;
        cloud->points[i].z = (*reinterpret_cast<const int*>(ptr + z_off)) * 0.001f;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);
    voxel.filter(*cloud_ds);

    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_ds);

    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    ne.setInputCloud(cloud_ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);
    ne.compute(*normals);

    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(new pcl::PointCloud<pcl::Normal>);

    for (size_t i = 0; i < normals->size(); ++i)
        if (std::fabs(normals->points[i].normal_z) < 0.8f)
        {
            wall_cloud->points.push_back(cloud_ds->points[i]);
            wall_normals->points.push_back(normals->points[i]);
        }

    pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setSmoothnessThreshold(20.0f / 180.0f * M_PI);
    reg.setMinClusterSize(250);

    std::vector<pcl::PointIndices> wall_clusters;
    reg.extract(wall_clusters);

    std::vector<WallSegment> wall_segments;

    for (const auto& cluster : wall_clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(new pcl::PointCloud<pcl::PointXYZ>);
        for (int idx : cluster.indices)
            wall_i->points.push_back(wall_cloud->points[idx]);

        WallSegment ws;
        ws.cloud = wall_i;
        ws.centroid = computeCentroid(wall_i);

        ws.r = (wall_segments.size() * 77) % 255-1;
        ws.g = (wall_segments.size() * 151) % 255-1;
        ws.b = (wall_segments.size() * 231) % 255-1;

        ws.distance_from_sensor = ws.centroid.norm();
        wall_segments.push_back(ws);
    }

    /* ================= SORT BY SENSOR DISTANCE ================= */
    std::sort(wall_segments.begin(), wall_segments.end(),
        [](const WallSegment& a, const WallSegment& b)
        {
            return a.distance_from_sensor < b.distance_from_sensor;
        });

    /* ================= RELATIVE DISTANCE CHAIN ================= */
    for (size_t i = 0; i < wall_segments.size(); ++i)
    {
        wall_segments[i].id = i;

        if (i == 0)
            wall_segments[i].distance_from_previous_wall =
                wall_segments[i].distance_from_sensor;
        else
            wall_segments[i].distance_from_previous_wall =
                (wall_segments[i].centroid -
                 wall_segments[i - 1].centroid).norm();
    }

    /* ================= LOGGING ================= */
    for (const auto& ws : wall_segments)
    {
        std::cout << "[WallID " << ws.id << "]\n"
                  << "  Distance from sensor : "
                  << ws.distance_from_sensor << " m\n"
                  << "  Distance from prev   : "
                  << ws.distance_from_previous_wall << " m\n"
                  << "  Color                : "
                  << colorNameFromRGB(ws.r, ws.g, ws.b)
                  << " (RGB " << ws.r << "," << ws.g << "," << ws.b << ")\n\n";
    }
    /* ================= VISUALIZATION ================= */
    pcl::visualization::PCLVisualizer viewer("Relative Wall Distances");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    for (const auto& ws : wall_segments)
    {
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            color(ws.cloud, ws.r, ws.g, ws.b);

        viewer.addPointCloud(ws.cloud, color,
            "wall_" + std::to_string(ws.id));
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();
    return 0;
}
