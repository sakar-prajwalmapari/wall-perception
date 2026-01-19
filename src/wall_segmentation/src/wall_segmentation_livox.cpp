#include <iostream>
#include <cmath>
#include <vector>
#include <string>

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

static std::string getExtension(const std::string& file)
{
    return file.substr(file.find_last_of('.') + 1);
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./wall_segmentation <input.{pcd|ply|obj}>\n";
        return -1;
    }

    std::string filename = argv[1];
    std::string ext = getExtension(filename);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    if (ext == "pcd")
    {
        pcl::PCLPointCloud2 cloud_blob;
        if (pcl::io::loadPCDFile(filename, cloud_blob) < 0)
        {
            std::cerr << "Failed to load PCD.\n";
            return -1;
        }

        bool is_int = false;
        int x_off=-1, y_off=-1, z_off=-1;

        for (const auto& f : cloud_blob.fields)
        {
            if (f.name == "x") x_off = f.offset;
            if (f.name == "y") y_off = f.offset;
            if (f.name == "z") z_off = f.offset;
            if (f.name == "x" && f.datatype == pcl::PCLPointField::INT32)
                is_int = true;
        }

        cloud->width  = cloud_blob.width;
        cloud->height = cloud_blob.height;
        cloud->points.resize(cloud->width * cloud->height);

        for (size_t i = 0; i < cloud->points.size(); ++i)
        {
            const uint8_t* ptr =
                &cloud_blob.data[i * cloud_blob.point_step];

            if (is_int)
            {
                int xi = *reinterpret_cast<const int*>(ptr + x_off);
                int yi = *reinterpret_cast<const int*>(ptr + y_off);
                int zi = *reinterpret_cast<const int*>(ptr + z_off);

                cloud->points[i].x = xi * 0.001f;
                cloud->points[i].y = yi * 0.001f;
                cloud->points[i].z = zi * 0.001f;
            }
            else
            {
                cloud->points[i].x =
                    *reinterpret_cast<const float*>(ptr + x_off);
                cloud->points[i].y =
                    *reinterpret_cast<const float*>(ptr + y_off);
                cloud->points[i].z =
                    *reinterpret_cast<const float*>(ptr + z_off);
            }
        }

        std::cout << "Loaded PCD (" << cloud->size() << " points)\n";
    }
    else if (ext == "ply")
    {
        if (pcl::io::loadPLYFile(filename, *cloud) < 0)
        {
            std::cerr << "Failed to load PLY.\n";
            return -1;
        }
        std::cout << "Loaded PLY (" << cloud->size() << " points)\n";
    }
    else if (ext == "obj")
    {
        pcl::PolygonMesh mesh;
        if (pcl::io::loadOBJFile(filename, mesh) < 0)
        {
            std::cerr << "Failed to load OBJ.\n";
            return -1;
        }
        pcl::fromPCLPointCloud2(mesh.cloud, *cloud);
        std::cout << "Loaded OBJ (" << cloud->size() << " vertices)\n";
    }
    else
    {
        std::cerr << "Unsupported format: " << ext << "\n";
        return -1;
    }

    /* =========================================================
     * 2. DOWNSAMPLE
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
        new pcl::PointCloud<pcl::PointXYZ>);

    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f, 0.05f, 0.05f);
    voxel.filter(*cloud_ds);

    std::cout << "Downsampled to " << cloud_ds->size() << " points\n";

    /* =========================================================
     * 3. NORMAL ESTIMATION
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
     * 4. FILTER NORMALS (REMOVE FLOOR / CEILING)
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

    std::cout << "Wall-only points: " << wall_cloud->size() << "\n";

    /* =========================================================
     * 5. REGION GROWING (SPLIT WALLS)
     * ========================================================= */
    pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setSmoothnessThreshold(10.0f / 180.0f * M_PI);
    reg.setMinClusterSize(500);

    std::vector<pcl::PointIndices> clusters;
    reg.extract(clusters);

    std::cout << "Detected " << clusters.size() << " walls\n";

    /* =========================================================
     * 6. VISUALIZATION
     * ========================================================= */
    pcl::visualization::PCLVisualizer viewer("Wall Segmentation");
    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    int id = 0;
    for (const auto& c : clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wall(
            new pcl::PointCloud<pcl::PointXYZ>);

        for (int idx : c.indices)
            wall->points.push_back(wall_cloud->points[idx]);

        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            color(wall, (id*77)%255, (id*151)%255, (id*231)%255);

        viewer.addPointCloud(wall, color, "wall_" + std::to_string(id));
        id++;
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();

    return 0;
}
