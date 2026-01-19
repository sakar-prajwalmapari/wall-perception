#include <iostream>
#include <cmath>
#include <vector>
#include <algorithm>

#include <Eigen/Dense>

#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/io/obj_io.h>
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
    * 1–3. LOAD POINT CLOUD (.pcd / .ply / .obj)
    * ========================================================= */

    std::string filename = argv[1];
    std::string ext = filename.substr(filename.find_last_of('.') + 1);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);

    if (ext == "pcd")
    {
        // ---- Existing RAW INT(mm) PCD path (UNCHANGED LOGIC) ----
        pcl::PCLPointCloud2 cloud_blob;
        if (pcl::io::loadPCDFile(filename, cloud_blob) < 0)
        {
            std::cerr << "Failed to load PCD file.\n";
            return -1;
        }

        std::cout << "Loaded PCD with "
                << cloud_blob.width * cloud_blob.height
                << " points.\n";

        int x_off = -1, y_off = -1, z_off = -1;
        for (const auto& f : cloud_blob.fields)
        {
            if (f.name == "x") x_off = f.offset;
            if (f.name == "y") y_off = f.offset;
            if (f.name == "z") z_off = f.offset;
        }

        if (x_off < 0 || y_off < 0 || z_off < 0)
        {
            std::cerr << "PCD missing x/y/z fields\n";
            return -1;
        }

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

        std::cout << "PCD converted INT(mm) → FLOAT(m)\n";
    }
    else if (ext == "ply")
    {
        if (pcl::io::loadPLYFile(filename, *cloud) < 0)
        {
            std::cerr << "Failed to load PLY file.\n";
            return -1;
        }

        std::cout << "Loaded PLY with "
                << cloud->size() << " points.\n";
    }
    else if (ext == "obj")
    {
        pcl::PolygonMesh mesh;
        if (pcl::io::loadOBJFile(filename, mesh) < 0)
        {
            std::cerr << "Failed to load OBJ file.\n";
            return -1;
        }

        pcl::fromPCLPointCloud2(mesh.cloud, *cloud);

        std::cout << "Loaded OBJ with "
                << cloud->size() << " vertices.\n";
    }
    else
    {
        std::cerr << "Unsupported file format: " << ext << "\n";
        std::cerr << "Supported: .pcd .ply .obj\n";
        return -1;
    }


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
     * 7. REGION GROWING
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
    }

    /* =========================================================
     * 8.5 HOUGH TRANSFORM ON PLANE NORMALS
     * ========================================================= */
    const int THETA_BINS = 36;
    const int PHI_BINS   = 18;
    const int MIN_VOTES = 3;

    std::vector<std::vector<int>> accumulator(
        THETA_BINS * PHI_BINS);

    for (size_t i = 0; i < wall_planes.size(); ++i)
    {
        const auto& c = wall_planes[i].values;
        Eigen::Vector3f n(c[0], c[1], c[2]);
        if (n.norm() < 1e-6) continue;
        n.normalize();

        if (std::fabs(n.z()) > 0.3f) continue;

        float theta = std::atan2(n.y(), n.x());
        float phi   = std::acos(n.z());

        int t_bin = (theta + M_PI) / (2 * M_PI) * THETA_BINS;
        int p_bin = phi / M_PI * PHI_BINS;

        t_bin = std::min(std::max(t_bin, 0), THETA_BINS - 1);
        p_bin = std::min(std::max(p_bin, 0), PHI_BINS - 1);

        accumulator[p_bin * THETA_BINS + t_bin].push_back(i);
    }

    std::vector<int> valid_planes;
    for (const auto& cell : accumulator)
        if (cell.size() >= MIN_VOTES)
            valid_planes.insert(valid_planes.end(),
                                cell.begin(), cell.end());

    std::sort(valid_planes.begin(), valid_planes.end());
    valid_planes.erase(
        std::unique(valid_planes.begin(), valid_planes.end()),
        valid_planes.end());

    std::cout << "Hough-filtered walls: "
              << valid_planes.size() << "\n";

    /* =========================================================
     * 9. Visualization
     * ========================================================= */
    pcl::visualization::PCLVisualizer viewer("Wall Segmentation");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    int color_id = 0;
    for (int pid : valid_planes)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(
            new pcl::PointCloud<pcl::PointXYZ>);

        for (int idx : wall_clusters[pid].indices)
            wall_i->points.push_back(wall_cloud->points[idx]);

        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            color(wall_i,
                  (color_id * 83) % 255 - 1 ,
                  (color_id * 157) % 255 - 1,
                  (color_id * 199) % 255 - 1);
        viewer.addPointCloud(
            wall_i, color,
            "wall_" + std::to_string(color_id));
        color_id++;
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();

    return 0;
}
