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

#include <pcl/common/centroid.h>
#include <pcl/filters/project_inliers.h>
#include <pcl/surface/convex_hull.h>

#include <pcl/visualization/pcl_visualizer.h>

/* =========================================================
 * WALL SEGMENT STRUCT
 * ========================================================= */
struct WallSegment
{
    int id;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    pcl::PointCloud<pcl::PointXYZ>::Ptr boundary;
    pcl::ModelCoefficients plane;

    Eigen::Vector3f centroid;
    float distance_from_sensor;
    float distance_from_previous_wall;

    int r, g, b;
};

/* =========================================================
 * Compute centroid
 * ========================================================= */
Eigen::Vector3f computeCentroid(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
    Eigen::Vector4f c;
    pcl::compute3DCentroid(*cloud, c);
    return Eigen::Vector3f(c[0], c[1], c[2]);
}

/* =========================================================
 * Extract wall boundary using plane projection + convex hull
 * ========================================================= */
pcl::PointCloud<pcl::PointXYZ>::Ptr extractWallBoundary(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& wall_cloud,
    const pcl::ModelCoefficients& plane)
{
    pcl::ProjectInliers<pcl::PointXYZ> projector;
    projector.setModelType(pcl::SACMODEL_PLANE);
    projector.setInputCloud(wall_cloud);
    projector.setModelCoefficients(
        pcl::make_shared<pcl::ModelCoefficients>(plane));

    pcl::PointCloud<pcl::PointXYZ>::Ptr projected(
        new pcl::PointCloud<pcl::PointXYZ>);
    projector.filter(*projected);

    pcl::ConvexHull<pcl::PointXYZ> hull;
    hull.setInputCloud(projected);
    hull.setDimension(2);

    pcl::PointCloud<pcl::PointXYZ>::Ptr boundary(
        new pcl::PointCloud<pcl::PointXYZ>);
    std::vector<pcl::Vertices> polygons;
    hull.reconstruct(*boundary, polygons);

    return boundary;
}

/* =========================================================
 * Human-readable color names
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

    /* ================= LOAD RAW PCD ================= */
    pcl::PCLPointCloud2 cloud_blob;
    pcl::io::loadPCDFile(argv[1], cloud_blob);

    int x_off = -1, y_off = -1, z_off = -1;
    for (const auto& f : cloud_blob.fields)
    {
        if (f.name == "x") x_off = f.offset;
        if (f.name == "y") y_off = f.offset;
        if (f.name == "z") z_off = f.offset;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    cloud->points.resize(cloud_blob.width * cloud_blob.height);

    for (size_t i = 0; i < cloud->points.size(); ++i)
    {
        const uint8_t* ptr =
            &cloud_blob.data[i * cloud_blob.point_step];
        cloud->points[i].x =
            (*reinterpret_cast<const int*>(ptr + x_off)) * 0.001f;
        cloud->points[i].y =
            (*reinterpret_cast<const int*>(ptr + y_off)) * 0.001f;
        cloud->points[i].z =
            (*reinterpret_cast<const int*>(ptr + z_off)) * 0.001f;
    }

    /* ================= DOWNSAMPLE ================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);
    voxel.filter(*cloud_ds);

    /* ================= NORMALS ================= */
    pcl::PointCloud<pcl::Normal>::Ptr normals(
        new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_ds);

    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    ne.setInputCloud(cloud_ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);
    ne.compute(*normals);

    /* ================= FILTER FLOOR/CEILING ================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(
        new pcl::PointCloud<pcl::Normal>);

    for (size_t i = 0; i < normals->size(); ++i)
        if (std::fabs(normals->points[i].normal_z) < 0.8f)
        {
            wall_cloud->points.push_back(cloud_ds->points[i]);
            wall_normals->points.push_back(normals->points[i]);
        }

    /* ================= REGION GROWING ================= */
    pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setSmoothnessThreshold(20.0f / 180.0f * M_PI);
    reg.setMinClusterSize(250);

    std::vector<pcl::PointIndices> clusters;
    reg.extract(clusters);

    /* ================= RANSAC + REFINEMENT ================= */
    std::vector<WallSegment> walls;

    for (const auto& c : clusters){
        pcl::PointCloud<pcl::PointXYZ>::Ptr wc(
            new pcl::PointCloud<pcl::PointXYZ>);
        for (int idx : c.indices)
            wc->points.push_back(wall_cloud->points[idx]);

        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::PointIndices inliers;
        pcl::ModelCoefficients plane;

        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.02);
        seg.setInputCloud(wc);
        seg.segment(inliers, plane);

        if (inliers.indices.size() < 500) continue;

        WallSegment ws;
        ws.cloud = wc;
        ws.plane = plane;
        ws.centroid = computeCentroid(wc);
        ws.distance_from_sensor = ws.centroid.norm();

        int seed = walls.size();
        ws.r = (seed * 77) % 255-1;
        ws.g = (seed * 151) % 255-1;
        ws.b = (seed * 231) % 255-1;

        ws.boundary = extractWallBoundary(wc, plane);
        walls.push_back(ws);
    }

    std::sort(walls.begin(), walls.end(),
        [](const WallSegment& a, const WallSegment& b)
        { return a.distance_from_sensor < b.distance_from_sensor; });

    for (size_t i = 0; i < walls.size(); ++i)
    {
        walls[i].id = i;
        if (i == 0)
            walls[i].distance_from_previous_wall =
                walls[i].distance_from_sensor;
        else
            walls[i].distance_from_previous_wall =
                (walls[i].centroid -
                 walls[i-1].centroid).norm();
    }

    /* ================= LOGGING + VIS ================= */
    pcl::visualization::PCLVisualizer viewer("Wall Boundaries");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    for (const auto& w : walls)
    {
        std::cout << "[WallID " << w.id << "]\n"
                  << "  Dist from sensor : "
                  << w.distance_from_sensor << " m\n"
                  << "  Dist from prev   : "
                  << w.distance_from_previous_wall << " m\n"
                  << "  Color            : "
                  << colorNameFromRGB(w.r, w.g, w.b)
                  << " (RGB "
                  << w.r << "," << w.g << "," << w.b << ")\n"
                  << "  Boundary points  : "
                  << w.boundary->size() << "\n\n";

        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            wc_color(w.cloud, w.r, w.g, w.b);
        viewer.addPointCloud(
            w.cloud, wc_color,
            "wall_" + std::to_string(w.id));

        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            bc_color(w.boundary, 255, 255, 255);
        viewer.addPointCloud(
            w.boundary, bc_color,
            "boundary_" + std::to_string(w.id));

        viewer.setPointCloudRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
            6,
            "boundary_" + std::to_string(w.id));
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();
    return 0;
}
