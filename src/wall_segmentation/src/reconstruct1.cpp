#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/PCLPointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>

#include <pcl/search/kdtree.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/common/common.h>

#include <iostream>
#include <vector>
#include <cstring>
#include <cmath>
#include <csignal>
#include <unistd.h>

/* ============================================================
   SEGFAULT HANDLER (VTK shutdown)
   ============================================================ */
void segfaultHandler(int sig)
{
    std::cerr << "\n=== SEGMENTATION FAULT CAUGHT ===\n";
    std::cerr << "Signal: " << sig << " (VTK shutdown)\n";
    std::cerr << "Detected objects already saved to .ply\n";
    std::cerr << "================================\n";
    fflush(stderr);
    _exit(1);
}

/* ============================================================
   Robust XYZ extraction
   ============================================================ */
pcl::PointCloud<pcl::PointXYZ>::Ptr extractXYZ(
    const pcl::PCLPointCloud2& blob)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);

    int xo=-1, yo=-1, zo=-1;
    int xd=-1, yd=-1, zd=-1;

    for (const auto& f : blob.fields)
    {
        if (f.name=="x"){ xo=f.offset; xd=f.datatype; }
        if (f.name=="y"){ yo=f.offset; yd=f.datatype; }
        if (f.name=="z"){ zo=f.offset; zd=f.datatype; }
    }

    const uint8_t* data = blob.data.data();
    size_t step = blob.point_step;
    size_t npts = blob.width * blob.height;

    auto readVal = [&](int off, int dt, size_t i)->float
    {
        const uint8_t* p = data + i*step + off;
        switch(dt)
        {
            case pcl::PCLPointField::FLOAT32:
            { float v; std::memcpy(&v,p,4); return v; }
            case pcl::PCLPointField::FLOAT64:
            { double v; std::memcpy(&v,p,8); return (float)v; }
            case pcl::PCLPointField::INT32:
            { int32_t v; std::memcpy(&v,p,4); return v*0.001f; }
            case pcl::PCLPointField::UINT32:
            { uint32_t v; std::memcpy(&v,p,4); return v*0.001f; }
            default: return 0.0f;
        }
    };

    cloud->reserve(npts);
    for (size_t i=0;i<npts;i++)
    {
        float x = readVal(xo,xd,i);
        float y = readVal(yo,yd,i);
        float z = readVal(zo,zd,i);

        if (std::isfinite(x)&&std::isfinite(y)&&std::isfinite(z))
            cloud->push_back({x,y,z});
    }

    cloud->width = cloud->size();
    cloud->height = 1;
    cloud->is_dense = false;
    return cloud;
}

/* ============================================================
   MAIN
   ============================================================ */
int main(int argc, char** argv)
{
    signal(SIGSEGV, segfaultHandler);

    if (argc < 2)
    {
        std::cerr << "Usage: " << argv[0] << " data.pcd\n";
        return -1;
    }

    /* ---------- Load PCD ---------- */
    pcl::PCLPointCloud2 blob;
    pcl::io::loadPCDFile(argv[1], blob);

    auto cloud = extractXYZ(blob);
    std::cout << "Loaded points: " << cloud->size() << "\n";

    /* ---------- Downsample ---------- */
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f,0.05f,0.05f);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
        new pcl::PointCloud<pcl::PointXYZ>);
    voxel.filter(*cloud_ds);

    /* ---------- Remove ground ---------- */
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coeff(new pcl::ModelCoefficients);

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.03);
    seg.setInputCloud(cloud_ds);
    seg.segment(*inliers, *coeff);

    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud_ds);
    extract.setIndices(inliers);
    extract.setNegative(true);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ng(
        new pcl::PointCloud<pcl::PointXYZ>);
    extract.filter(*cloud_ng);

    /* ---------- Remove walls ---------- */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_nowall = cloud_ng;

    for (int i=0;i<3;i++)
    {
        seg.setInputCloud(cloud_nowall);
        seg.segment(*inliers, *coeff);

        if (inliers->indices.size() < 5000)
            break;

        Eigen::Vector3f n(coeff->values[0],
                          coeff->values[1],
                          coeff->values[2]);

        if (std::abs(n[2]) < 0.3)
        {
            extract.setInputCloud(cloud_nowall);
            extract.setIndices(inliers);
            extract.setNegative(true);

            pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(
                new pcl::PointCloud<pcl::PointXYZ>);
            extract.filter(*tmp);
            cloud_nowall = tmp;
        }
    }

    std::cout << "After wall removal: "
              << cloud_nowall->size() << "\n";

    /* ---------- Object clustering ---------- */
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_nowall);

    std::vector<pcl::PointIndices> clusters;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(0.15);
    ec.setMinClusterSize(100);
    ec.setMaxClusterSize(50000);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud_nowall);
    ec.extract(clusters);

    std::cout << "Detected objects: "
              << clusters.size() << "\n";

    /* ---------- Save clusters to PLY ---------- */
    pcl::PointCloud<pcl::PointXYZ>::Ptr all_objects(
        new pcl::PointCloud<pcl::PointXYZ>);

    int id = 0;
    for (const auto& c : clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr obj(
            new pcl::PointCloud<pcl::PointXYZ>);
        for (int idx : c.indices)
        {
            obj->push_back(cloud_nowall->points[idx]);
            all_objects->push_back(cloud_nowall->points[idx]);
        }

        std::string fname = "object_" + std::to_string(id) + ".ply";
        pcl::io::savePLYFileBinary(fname, *obj);
        std::cout << "Saved " << fname << "\n";
        id++;
    }

    pcl::io::savePLYFileBinary("objects_all.ply", *all_objects);
    std::cout << "Saved objects_all.ply\n";

    /* ---------- Visualization ---------- */
    pcl::visualization::PCLVisualizer::Ptr viewer(
        new pcl::visualization::PCLVisualizer("Detected Objects"));
    viewer->setBackgroundColor(0,0,0);
    viewer->addCoordinateSystem(1.0);

    id = 0;
    for (const auto& c : clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr obj(
            new pcl::PointCloud<pcl::PointXYZ>);
        for (int idx : c.indices)
            obj->push_back(cloud_nowall->points[idx]);

        viewer->addPointCloud<pcl::PointXYZ>(
            obj, "obj_" + std::to_string(id++));
    }

    while (!viewer->wasStopped())
        viewer->spinOnce(100);

    _exit(0);
}
