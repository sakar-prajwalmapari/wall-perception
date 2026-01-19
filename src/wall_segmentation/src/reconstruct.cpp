#include <iostream>
#include <cmath>
#include <vector>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/PCLPointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>

#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/region_growing.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/surface/gp3.h>
#include <pcl/visualization/pcl_visualizer.h>

struct WallSegment
{
    int id;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    pcl::ModelCoefficients plane;
};

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./wall_segmentation_and_reconstruction input.pcd\n";
        return -1;
    }

    /* =========================================================
     * 1. LOAD RAW PCD (INT xyz in mm)
     * ========================================================= */
    pcl::PCLPointCloud2 cloud_blob;
    if (pcl::io::loadPCDFile(argv[1], cloud_blob) < 0)
    {
        std::cerr << "Failed to load PCD file.\n";
        return -1;
    }

    std::cout << "Loaded raw PCD with "
              << cloud_blob.width * cloud_blob.height
              << " points\n";

    /* =========================================================
     * 2. LOCATE x,y,z OFFSETS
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
        std::cerr << "XYZ fields not found in PCD\n";
        return -1;
    }

    /* =========================================================
     * 3. CONVERT INT(mm) → FLOAT(m)
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);

    cloud->width  = cloud_blob.width;
    cloud->height = cloud_blob.height;
    cloud->is_dense = false;
    cloud->points.resize(cloud->width * cloud->height);

    for (size_t i = 0; i < cloud->points.size(); ++i)
    {
        const uint8_t* ptr = &cloud_blob.data[i * cloud_blob.point_step];
        cloud->points[i].x =
            (*reinterpret_cast<const int*>(ptr + x_off)) * 0.001f;
        cloud->points[i].y =
            (*reinterpret_cast<const int*>(ptr + y_off)) * 0.001f;
        cloud->points[i].z =
            (*reinterpret_cast<const int*>(ptr + z_off)) * 0.001f;
    }

    /* =========================================================
     * 4. DOWNSAMPLE
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
        new pcl::PointCloud<pcl::PointXYZ>);

    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);
    voxel.filter(*cloud_ds);

    /* =========================================================
     * 5. NORMAL ESTIMATION (GLOBAL)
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
    ne.compute(*normals);

    /* =========================================================
     * 6. NORMAL FILTERING (REMOVE FLOORS/CEILINGS)
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(
        new pcl::PointCloud<pcl::Normal>);

    for (size_t i = 0; i < normals->size(); ++i)
    {
        if (std::fabs(normals->points[i].normal_z) < 0.8f)
        {
            wall_cloud->points.push_back(cloud_ds->points[i]);
            wall_normals->points.push_back(normals->points[i]);
        }
    }

    wall_cloud->width = wall_cloud->points.size();
    wall_cloud->height = 1;

    /* =========================================================
     * 7. REGION GROWING (WALL PATCHES)
     * ========================================================= */
    pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setSmoothnessThreshold(20.0f / 180.0f * M_PI);
    reg.setMinClusterSize(250);

    std::vector<pcl::PointIndices> wall_clusters;
    reg.extract(wall_clusters);

    pcl::visualization::PCLVisualizer viewer(
        "Wall Segmentation + Reconstruction");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);
    int wall_id = 0;
    for (const auto& cluster : wall_clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_cloud(
            new pcl::PointCloud<pcl::PointXYZ>);
        for (int idx : cluster.indices)
            cluster_cloud->points.push_back(wall_cloud->points[idx]);

        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients coeffs;

        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.02);
        seg.setInputCloud(cluster_cloud);
        seg.segment(*inliers, coeffs);
        if (inliers->indices.size() < 500)
            continue;

        pcl::ExtractIndices<pcl::PointXYZ> extract;
        pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(
            new pcl::PointCloud<pcl::PointXYZ>);
        extract.setInputCloud(cluster_cloud);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);
        pcl::search::KdTree<pcl::PointXYZ>::Ptr ec_tree(
            new pcl::search::KdTree<pcl::PointXYZ>);
        ec_tree->setInputCloud(plane_cloud);
        std::vector<pcl::PointIndices> ec_clusters;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(0.3);
        ec.setMinClusterSize(250);
        ec.setSearchMethod(ec_tree);
        ec.setInputCloud(plane_cloud);
        ec.extract(ec_clusters);

        for (const auto& ec_c : ec_clusters)
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(
                new pcl::PointCloud<pcl::PointXYZ>);
            for (int idx : ec_c.indices)
                wall_i->points.push_back(plane_cloud->points[idx]);
            wall_i->width = wall_i->points.size();
            wall_i->height = 1;
            std::cout << "[WallID " << wall_id << "] Points: "
                      << wall_i->size() << "\n";

            /* ===== WALL NORMALS ===== */
            pcl::PointCloud<pcl::Normal>::Ptr wall_normals_i(
                new pcl::PointCloud<pcl::Normal>);
            pcl::search::KdTree<pcl::PointXYZ>::Ptr wall_tree(
                new pcl::search::KdTree<pcl::PointXYZ>);
            wall_tree->setInputCloud(wall_i);

            pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne_w;
            ne_w.setInputCloud(wall_i);
            ne_w.setSearchMethod(wall_tree);
            ne_w.setRadiusSearch(0.15);
            ne_w.compute(*wall_normals_i);

            /* ===== CONCATENATE ===== */
            pcl::PointCloud<pcl::PointNormal>::Ptr wall_pn(
                new pcl::PointCloud<pcl::PointNormal>);
            pcl::concatenateFields(*wall_i, *wall_normals_i, *wall_pn);

            /* ===== GREEDY TRIANGULATION ===== */
            pcl::GreedyProjectionTriangulation<pcl::PointNormal> gp3;
            gp3.setSearchRadius(0.25);
            gp3.setMu(2.5);
            gp3.setMaximumNearestNeighbors(100);
            gp3.setMaximumSurfaceAngle(M_PI / 4);
            gp3.setMinimumAngle(M_PI / 18);
            gp3.setMaximumAngle(2 * M_PI / 3);
            gp3.setNormalConsistency(false);

            pcl::PolygonMesh mesh;
            gp3.setInputCloud(wall_pn);
            gp3.setSearchMethod(
                pcl::search::KdTree<pcl::PointNormal>::Ptr(
                    new pcl::search::KdTree<pcl::PointNormal>));
            gp3.reconstruct(mesh);

            std::string mesh_name =
                "wall_mesh_" + std::to_string(wall_id) + ".ply";
            pcl::io::savePLYFile(mesh_name, mesh);

            viewer.addPolygonMesh(mesh, mesh_name);
            wall_id++;
        }
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();
    return 0;
}
