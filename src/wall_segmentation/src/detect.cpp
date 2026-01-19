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
 * DATA STRUCTURES
 * ========================================================= */

struct DetectedObject
{
    int id;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    Eigen::Vector3f centroid;
};

struct WallSegment
{
    int id;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    pcl::PointCloud<pcl::PointXYZ>::Ptr boundary;
    pcl::ModelCoefficients plane;
    Eigen::Vector3f centroid;
    float distance_from_sensor;
    float distance_from_previous;
    std::vector<DetectedObject> objects;
    int r, g, b;
};

/* =========================================================
 * UTILS
 * ========================================================= */

Eigen::Vector3f computeCentroid(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
    Eigen::Vector4f c;
    pcl::compute3DCentroid(*cloud, c);
    return Eigen::Vector3f(c[0], c[1], c[2]);
}

pcl::PointCloud<pcl::PointXYZ>::Ptr extractBoundary(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& wall,
    const pcl::ModelCoefficients& plane)
{
    pcl::ProjectInliers<pcl::PointXYZ> proj;
    proj.setModelType(pcl::SACMODEL_PLANE);
    proj.setInputCloud(wall);
    proj.setModelCoefficients(
        pcl::make_shared<pcl::ModelCoefficients>(plane));

    pcl::PointCloud<pcl::PointXYZ>::Ptr projected(
        new pcl::PointCloud<pcl::PointXYZ>);
    proj.filter(*projected);

    pcl::ConvexHull<pcl::PointXYZ> hull;
    hull.setInputCloud(projected);
    hull.setDimension(2);

    pcl::PointCloud<pcl::PointXYZ>::Ptr boundary(
        new pcl::PointCloud<pcl::PointXYZ>);
    std::vector<pcl::Vertices> polys;
    hull.reconstruct(*boundary, polys);

    return boundary;
}

/* =========================================================
 * OBJECT DETECTION ON WALL
 * ========================================================= */

pcl::PointCloud<pcl::PointXYZ>::Ptr extractObjectCandidates(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& wall,
    const pcl::ModelCoefficients& plane,
    float min_d = 0.02f,
    float max_d = 0.40f)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr objs(
        new pcl::PointCloud<pcl::PointXYZ>);

    float A = plane.values[0];
    float B = plane.values[1];
    float C = plane.values[2];
    float D = plane.values[3];
    float norm = std::sqrt(A*A + B*B + C*C);

    for (const auto& p : wall->points)
    {
        float d = std::fabs(A*p.x + B*p.y + C*p.z + D) / norm;
        if (d > min_d && d < max_d)
            objs->points.push_back(p);
    }

    objs->width = objs->points.size();
    objs->height = 1;
    objs->is_dense = false;
    return objs;
}

std::vector<DetectedObject> clusterObjects(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
{
    std::vector<DetectedObject> objects;
    if (cloud->points.empty()) return objects;

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);

    std::vector<pcl::PointIndices> clusters;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(0.08);
    ec.setMinClusterSize(80);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);
    ec.extract(clusters);

    int id = 0;
    for (const auto& c : clusters)
    {
        DetectedObject obj;
        obj.id = id++;
        obj.cloud.reset(new pcl::PointCloud<pcl::PointXYZ>);

        for (int idx : c.indices)
            obj.cloud->points.push_back(cloud->points[idx]);

        obj.centroid = computeCentroid(obj.cloud);
        objects.push_back(obj);
    }

    return objects;
}

/* =========================================================
 * MAIN
 * ========================================================= */

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./wall_object_detection data.pcd\n";
        return -1;
    }

    /* ================= LOAD PCD ================= */
    pcl::PCLPointCloud2 blob;
    pcl::io::loadPCDFile(argv[1], blob);

    int x_off=-1,y_off=-1,z_off=-1;
    for (auto& f : blob.fields)
    {
        if (f.name=="x") x_off=f.offset;
        if (f.name=="y") y_off=f.offset;
        if (f.name=="z") z_off=f.offset;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    cloud->points.resize(blob.width * blob.height);

    for (size_t i=0;i<cloud->points.size();++i)
    {
        const uint8_t* p=&blob.data[i*blob.point_step];
        cloud->points[i].x=(*(int*)(p+x_off))*0.001f;
        cloud->points[i].y=(*(int*)(p+y_off))*0.001f;
        cloud->points[i].z=(*(int*)(p+z_off))*0.001f;
    }

    /* ================= DOWNSAMPLE ================= */
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(0.05f,0.05f,0.05f);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(
        new pcl::PointCloud<pcl::PointXYZ>);
    vg.filter(*cloud_ds);

    /* ================= NORMALS ================= */
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_ds);

    pcl::PointCloud<pcl::Normal>::Ptr normals(
        new pcl::PointCloud<pcl::Normal>);
    pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> ne;
    ne.setInputCloud(cloud_ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);
    ne.compute(*normals);

    /* ================= FILTER WALLS ================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(
        new pcl::PointCloud<pcl::Normal>);

    for (size_t i=0;i<normals->size();++i)
        if (std::fabs(normals->points[i].normal_z)<0.8f)
        {
            wall_cloud->points.push_back(cloud_ds->points[i]);
            wall_normals->points.push_back(normals->points[i]);
        }

    /* ================= REGION GROWING ================= */
    pcl::RegionGrowing<pcl::PointXYZ,pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setSmoothnessThreshold(20.0f*M_PI/180.0f);
    reg.setMinClusterSize(300);

    std::vector<pcl::PointIndices> clusters;
    reg.extract(clusters);

    std::vector<WallSegment> walls;

    /* ================= WALL + OBJECT EXTRACTION ================= */
    for (const auto& c : clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wc(
            new pcl::PointCloud<pcl::PointXYZ>);
        for (int idx : c.indices)
            wc->points.push_back(wall_cloud->points[idx]);

        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::ModelCoefficients plane;
        pcl::PointIndices inliers;
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.02);
        seg.setInputCloud(wc);
        seg.segment(inliers, plane);

        if (inliers.indices.size()<500) continue;

        WallSegment w;
        w.cloud=wc;
        w.plane=plane;
        w.centroid=computeCentroid(wc);
        w.distance_from_sensor=w.centroid.norm();
        w.boundary=extractBoundary(wc,plane);

        auto obj_pts=extractObjectCandidates(wc,plane);
        w.objects=clusterObjects(obj_pts);

        int seed=walls.size();
        w.r=(seed*77)%255;
        w.g=(seed*151)%255;
        w.b=(seed*231)%255;

        walls.push_back(w);
    }

    std::sort(walls.begin(),walls.end(),
        [](auto&a,auto&b){
            return a.distance_from_sensor<b.distance_from_sensor;
        });

    for(size_t i=0;i<walls.size();++i)
    {
        walls[i].id=i;
        walls[i].distance_from_previous =
            (i==0)?walls[i].distance_from_sensor:
            (walls[i].centroid-walls[i-1].centroid).norm();
    }

    /* ================= VISUALIZATION ================= */
    pcl::visualization::PCLVisualizer viewer("Walls + Objects");
    viewer.setBackgroundColor(0.05,0.05,0.05);

    for (const auto& w : walls)
    {
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            wc(w.cloud,w.r,w.g,w.b);
        viewer.addPointCloud(w.cloud,wc,"wall_"+std::to_string(w.id));

        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
            bc(w.boundary,255,255,255);
        viewer.addPointCloud(w.boundary,bc,"boundary_"+std::to_string(w.id));
        viewer.setPointCloudRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_POINT_SIZE,6,
            "boundary_"+std::to_string(w.id));

        int oid=0;
        for (const auto& o : w.objects)
        {
            pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
                oc(o.cloud,255,0,0);
            viewer.addPointCloud(
                o.cloud,oc,
                "wall_"+std::to_string(w.id)+"_obj_"+std::to_string(oid++));
        }

        std::cout<<"[Wall "<<w.id<<"] Objects: "
                 <<w.objects.size()<<std::endl;
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();
    return 0;
}
