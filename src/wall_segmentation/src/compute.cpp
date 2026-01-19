#include <iostream>
#include <cmath>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_types.h>

#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/voxel_grid.h>

#include <pcl/segmentation/region_growing.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <pcl/visualization/pcl_visualizer.h>

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./wall_segmentation_livox data.pcd\n";
        return -1;
    }

    /* =========================================================
     * 1. Load RAW PCD (INT xyz in mm)
     * ========================================================= */
    pcl::PCLPointCloud2 cloud_blob;
    if (pcl::io::loadPCDFile(argv[1], cloud_blob) < 0)
    {
        std::cerr << "Failed to load PCD file.\n";
        return -1;
    }

    std::cout << "Loaded raw PCD with "
              << cloud_blob.width * cloud_blob.height
              << " points.\n";

    /* =========================================================
     * 2. Locate x,y,z offsets
     * ========================================================= */
    int x_off = -1, y_off = -1, z_off = -1;
    for (const auto& f : cloud_blob.fields)
    {
        if (f.name == "x") x_off = f.offset;
        if (f.name == "y") y_off = f.offset;
        if (f.name == "z") z_off = f.offset;
    }

    if (x_off < 0 || y_off < 0 || z_off < 0)
    {
        std::cerr << "PCD does not contain x/y/z fields.\n";
        return -1;
    }

    /* =========================================================
     * 3. Convert INT(mm) → FLOAT(m)
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);

    cloud->width  = cloud_blob.width;
    cloud->height = cloud_blob.height;
    cloud->is_dense = false;
    cloud->points.resize(cloud->width * cloud->height);

    for (size_t i = 0; i < cloud->points.size(); ++i)
    {
        const uint8_t* ptr =
            &cloud_blob.data[i * cloud_blob.point_step];

        int xi = *reinterpret_cast<const int*>(ptr + x_off);
        int yi = *reinterpret_cast<const int*>(ptr + y_off);
        int zi = *reinterpret_cast<const int*>(ptr + z_off);

        cloud->points[i].x = xi * 0.001f;
        cloud->points[i].y = yi * 0.001f;
        cloud->points[i].z = zi * 0.001f;
    }

    std::cout << "Converted to float XYZ in meters.\n";

    /* =========================================================
     * 4. Downsample
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
        new pcl::PointCloud<pcl::PointXYZ>);

    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);
    voxel.filter(*cloud_ds);

    std::cout << "Downsampled cloud to "
              << cloud_ds->size() << " points.\n";

    /* =========================================================
     * 5. Normal Estimation
     * ========================================================= */
    pcl::PointCloud<pcl::Normal>::Ptr normals(
        new pcl::PointCloud<pcl::Normal>);

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_ds);

    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    ne.setInputCloud(cloud_ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);
    ne.setViewPoint(0.0f, 0.0f, 0.0f);
    ne.compute(*normals);

    std::cout << "Computed normals.\n";

    /* =========================================================
     * 6. NORMAL FILTERING (remove floor & ceiling)
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(
        new pcl::PointCloud<pcl::Normal>);

    for (size_t i = 0; i < normals->size(); ++i)
    {
        const pcl::Normal& n = normals->points[i];
        if (!std::isfinite(n.normal_z)) continue;

        if (std::fabs(n.normal_z) < 0.8f)
        {
            wall_cloud->points.push_back(cloud_ds->points[i]);
            wall_normals->points.push_back(n);
        }
    }

    wall_cloud->width = wall_cloud->points.size();
    wall_cloud->height = 1;
    wall_cloud->is_dense = false;

    std::cout << "Wall-only points: "
              << wall_cloud->size() << "\n";

    /* =========================================================
     * 7. REGION GROWING (split walls at corners)
     * ========================================================= */
    pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setNumberOfNeighbours(30);
    reg.setSmoothnessThreshold(10.0f / 180.0f * M_PI);
    reg.setCurvatureThreshold(0.3);
    reg.setMinClusterSize(500);

    std::vector<pcl::PointIndices> wall_clusters;
    reg.extract(wall_clusters);

    std::cout << "Detected "
              << wall_clusters.size()
              << " wall segments.\n";

    /* =========================================================
     * 8. PER-WALL RANSAC
     * ========================================================= */
    std::vector<pcl::ModelCoefficients> wall_planes;

    for (size_t i = 0; i < wall_clusters.size(); ++i)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(
            new pcl::PointCloud<pcl::PointXYZ>);

        for (int idx : wall_clusters[i].indices)
            wall_i->points.push_back(wall_cloud->points[idx]);

        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::PointIndices inliers;
        pcl::ModelCoefficients coeffs;

        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.02);
        seg.setInputCloud(wall_i);
        seg.segment(inliers, coeffs);

        wall_planes.push_back(coeffs);

        std::cout << "Wall " << i << " plane: "
                  << coeffs.values[0] << "x + "
                  << coeffs.values[1] << "y + "
                  << coeffs.values[2] << "z + "
                  << coeffs.values[3] << " = 0\n";
    }

    /* =========================================================
     * 9. Visualization
     * ========================================================= */
    pcl::visualization::PCLVisualizer viewer("Wall Segmentation");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    int color_id = 0;
    for (const auto& cluster : wall_clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(
            new pcl::PointCloud<pcl::PointXYZ>);

        for (int idx : cluster.indices)
            wall_i->points.push_back(wall_cloud->points[idx]);

        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            color(wall_i,
                  (color_id * 77) % 255,
                  (color_id * 151) % 255,
                  (color_id * 231) % 255);

        viewer.addPointCloud(wall_i, color,
            "wall_" + std::to_string(color_id));
        color_id++;
    }

    viewer.addCoordinateSystem(1.0);
    viewer.initCameraParameters();
    viewer.spin();

    return 0;
}
