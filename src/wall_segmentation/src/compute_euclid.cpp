#include <iostream>
#include <cmath>
#include <vector>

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
    /* =========================================================
     * 3. Convert INT(mm) → FLOAT(m)
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    cloud->width = cloud_blob.width;
    cloud->height = cloud_blob.height;
    cloud->points.resize(cloud->width * cloud->height);

    for (size_t i = 0; i < cloud->points.size(); ++i)
    {
        const uint8_t* ptr = &cloud_blob.data[i * cloud_blob.point_step];
        cloud->points[i].x = (*reinterpret_cast<const int*>(ptr + x_off)) * 0.001f;
        cloud->points[i].y = (*reinterpret_cast<const int*>(ptr + y_off)) * 0.001f;
        cloud->points[i].z = (*reinterpret_cast<const int*>(ptr + z_off)) * 0.001f;
    }

    /* =========================================================
     * 4. Downsample
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);
    voxel.filter(*cloud_ds);

    /* =========================================================
     * 5. Normal Estimation
     * ========================================================= */
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_ds);

    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    ne.setInputCloud(cloud_ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);
    ne.compute(*normals);

    /* =========================================================
     * 6. NORMAL FILTERING
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(new pcl::PointCloud<pcl::Normal>);

    for (size_t i = 0; i < normals->size(); ++i)
    {
        if (std::fabs(normals->points[i].normal_z) < 0.8f)
        {
            wall_cloud->points.push_back(cloud_ds->points[i]);
            wall_normals->points.push_back(normals->points[i]);
        }
    }

    /* =========================================================
     * 7. REGION GROWING
     * ========================================================= */
    pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setSmoothnessThreshold(20.0f / 180.0f * M_PI);
    reg.setMinClusterSize(250);

    std::vector<pcl::PointIndices> wall_clusters;
    reg.extract(wall_clusters);
    std::vector<WallSegment> wall_segments;


    /* =========================================================
     * 8. RANSAC + EUCLIDEAN REFINEMENT (NEW)
     * ========================================================= */
    pcl::visualization::PCLVisualizer viewer("Hybrid Wall Segmentation");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    int wall_id = 0;

    for (const auto& cluster : wall_clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_cloud(new pcl::PointCloud<pcl::PointXYZ>);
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

        if (inliers->indices.size() < 500) continue;

        pcl::ExtractIndices<pcl::PointXYZ> extract;
        pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        extract.setInputCloud(cluster_cloud);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);

        pcl::search::KdTree<pcl::PointXYZ>::Ptr ec_tree(new pcl::search::KdTree<pcl::PointXYZ>);
        ec_tree->setInputCloud(plane_cloud);

        std::vector<pcl::PointIndices> ec_clusters;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(0.3);   // 30 cm gap
        ec.setMinClusterSize(250);
        ec.setSearchMethod(ec_tree);
        ec.setInputCloud(plane_cloud);
        ec.extract(ec_clusters);

        for (const auto& ec_c : ec_clusters){
            pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(
                new pcl::PointCloud<pcl::PointXYZ>);

            for (int idx : ec_c.indices)
                wall_i->points.push_back(plane_cloud->points[idx]);

            wall_i->width  = wall_i->points.size();
            wall_i->height = 1;
            wall_i->is_dense = false;

            // ===============================
            // UNIQUE WALL ID ASSIGNMENT
            // ===============================
            WallSegment ws;
            ws.id = wall_id;
            ws.cloud = wall_i;
            ws.plane = coeffs;

            wall_segments.push_back(ws);

            // ===============================
            // LOGGING (VERY IMPORTANT)
            // ===============================
            std::cout << "[WallID " << ws.id << "] "
                    << "Points: " << wall_i->size()
                    << " | Plane: "
                    << coeffs.values[0] << "x + "
                    << coeffs.values[1] << "y + "
                    << coeffs.values[2] << "z + "
                    << coeffs.values[3] << " = 0\n";

            // ===============================
            // VISUALIZATION (ID SAFE)
            // ===============================
            pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
                color(wall_i,
                    (wall_id * 77) % 255-1,
                    (wall_id * 151) % 255-1,
                    (wall_id * 231) % 255-1);

            viewer.addPointCloud(
                wall_i,
                color,
                "wall_" + std::to_string(wall_id));

            wall_id++;
        }

    }
    viewer.addCoordinateSystem(1.0);
    viewer.spin();
    return 0;
}