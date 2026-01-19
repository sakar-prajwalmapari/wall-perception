#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/visualization/pcl_visualizer.h>

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./compute_normals_livox data.pcd" << std::endl;
        return -1;
    }

    pcl::PCLPointCloud2 cloud_blob;
    if (pcl::io::loadPCDFile(argv[1], cloud_blob) < 0)
    {
        std::cerr << "Failed to load PCD file." << std::endl;
        return -1;
    }

    std::cout << "Loaded raw PCD with "
              << cloud_blob.width * cloud_blob.height
              << " points." << std::endl;

    int x_off = -1, y_off = -1, z_off = -1;
    for (const auto& f : cloud_blob.fields)
    {
        if (f.name == "x") x_off = f.offset;
        if (f.name == "y") y_off = f.offset;
        if (f.name == "z") z_off = f.offset;
    }

    if (x_off < 0 || y_off < 0 || z_off < 0)
    {
        std::cerr << "PCD does not contain x/y/z fields." << std::endl;
        return -1;
    }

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
        cloud->points[i].x = xi * 0.001f;  // mm → meters
        cloud->points[i].y = yi * 0.001f;
        cloud->points[i].z = zi * 0.001f;
    }

    std::cout << "Converted to float XYZ in meters." << std::endl;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
        new pcl::PointCloud<pcl::PointXYZ>);

    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);  // 5 cm
    voxel.filter(*cloud_ds);

    std::cout << "Downsampled cloud to "
              << cloud_ds->size() << " points." << std::endl;

    if (cloud_ds->size() < 100)
    {
        std::cerr << "Too few points after downsampling." << std::endl;
        return -1;
    }
    pcl::PointCloud<pcl::Normal>::Ptr normals(
        new pcl::PointCloud<pcl::Normal>);

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_ds);

    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    ne.setInputCloud(cloud_ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);   // 20 cm
    ne.setViewPoint(0.0f, 0.0f, 0.0f);
    ne.compute(*normals);

    std::cout << "Computed normals." << std::endl;

    /* ===============================
     * Visualization (SAFE)
     * =============================== */
    pcl::visualization::PCLVisualizer viewer("Livox Normals Viewer");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    viewer.addPointCloud<pcl::PointXYZ>(cloud_ds, "cloud");
    viewer.addPointCloudNormals<pcl::PointXYZ, pcl::Normal>(
        cloud_ds, normals,
        1,     // draw every 20th normal
        0.2,    // normal length (meters)
        "normals");

    viewer.addCoordinateSystem(1.0);
    viewer.initCameraParameters();

    std::cout << "Viewer started (press Q to exit)." << std::endl;
    viewer.spin();

    return 0;
}
