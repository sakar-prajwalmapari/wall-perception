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
 * WALL STRUCT
 * ========================================================= */
struct WallSegment
{
    int id;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    pcl::PointCloud<pcl::PointXYZ>::Ptr boundary;
    pcl::ModelCoefficients plane;

    Eigen::Vector3f centroid;
    float distance_from_sensor;
    float distance_from_previous;

    int r, g, b;
};

/* =========================================================
 * COLOR NAME
 * ========================================================= */
std::string colorName(int r, int g, int b)
{
    if (r > 200 && g < 80  && b < 80)  return "Red";
    if (r < 80  && g > 200 && b < 80)  return "Green";
    if (r < 80  && g < 80  && b > 200) return "Blue";
    if (r > 200 && g > 200 && b < 80)  return "Yellow";
    if (r > 200 && g < 80  && b > 200) return "Magenta";
    if (r < 80  && g > 200 && b > 200) return "Cyan";
    return "Mixed";
}

/* =========================================================
 * CENTROID
 * ========================================================= */
Eigen::Vector3f centroidOf(const pcl::PointCloud<pcl::PointXYZ>::Ptr& c)
{
    Eigen::Vector4f v;
    pcl::compute3DCentroid(*c, v);
    return Eigen::Vector3f(v[0], v[1], v[2]);
}

/* =========================================================
 * WALL BOUNDARY EXTRACTION
 * ========================================================= */
pcl::PointCloud<pcl::PointXYZ>::Ptr extractBoundary(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    const pcl::ModelCoefficients& plane)
{
    pcl::ProjectInliers<pcl::PointXYZ> proj;
    proj.setModelType(pcl::SACMODEL_PLANE);
    proj.setInputCloud(cloud);
    proj.setModelCoefficients(pcl::make_shared<pcl::ModelCoefficients>(plane));

    pcl::PointCloud<pcl::PointXYZ>::Ptr projected(new pcl::PointCloud<pcl::PointXYZ>);
    proj.filter(*projected);

    pcl::ConvexHull<pcl::PointXYZ> hull;
    hull.setInputCloud(projected);
    hull.setDimension(2);

    pcl::PointCloud<pcl::PointXYZ>::Ptr boundary(new pcl::PointCloud<pcl::PointXYZ>);
    std::vector<pcl::Vertices> polys;
    hull.reconstruct(*boundary, polys);

    return boundary;
}

/* =========================================================
 * CORRECT WALL AREA COMPUTATION
 * ========================================================= */
float wallArea(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& boundary,
    const pcl::ModelCoefficients& plane)
{
    if (boundary->size() < 3) return 0.0f;

    float nx = std::fabs(plane.values[0]);
    float ny = std::fabs(plane.values[1]);
    float nz = std::fabs(plane.values[2]);

    float area = 0.0f;

    for (size_t i = 0; i < boundary->size(); ++i)
    {
        const auto& p1 = boundary->points[i];
        const auto& p2 = boundary->points[(i + 1) % boundary->size()];

        if (nx > ny && nx > nz)
            area += (p1.y * p2.z - p2.y * p1.z);   // YZ
        else if (ny > nz)
            area += (p1.x * p2.z - p2.x * p1.z);   // XZ
        else
            area += (p1.x * p2.y - p2.x * p1.y);   // XY
    }

    return std::fabs(area) * 0.5f;
}

/* =========================================================
 * MAIN
 * ========================================================= */
int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./wall_segmentation_livox data.pcd\n";
        return -1;
    }

    /* ---------- LOAD RAW PCD ---------- */
    pcl::PCLPointCloud2 blob;
    pcl::io::loadPCDFile(argv[1], blob);

    int xo=-1, yo=-1, zo=-1;
    for (auto& f : blob.fields)
    {
        if (f.name=="x") xo=f.offset;
        if (f.name=="y") yo=f.offset;
        if (f.name=="z") zo=f.offset;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    cloud->points.resize(blob.width * blob.height);

    for (size_t i=0;i<cloud->points.size();++i)
    {
        const uint8_t* p = &blob.data[i*blob.point_step];
        cloud->points[i].x = (*reinterpret_cast<const int*>(p+xo))*0.001f;
        cloud->points[i].y = (*reinterpret_cast<const int*>(p+yo))*0.001f;
        cloud->points[i].z = (*reinterpret_cast<const int*>(p+zo))*0.001f;
    }

    /* ---------- DOWNSAMPLE ---------- */
    pcl::PointCloud<pcl::PointXYZ>::Ptr ds(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(0.05f,0.05f,0.05f);
    vg.filter(*ds);

    /* ---------- NORMALS ---------- */
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(ds);

    pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> ne;
    ne.setInputCloud(ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);
    ne.compute(*normals);

    /* ---------- WALL FILTER ---------- */
    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(new pcl::PointCloud<pcl::Normal>);

    for (size_t i=0;i<normals->size();++i)
        if (std::fabs(normals->points[i].normal_z) < 0.8f)
        {
            wall_cloud->points.push_back(ds->points[i]);
            wall_normals->points.push_back(normals->points[i]);
        }

    /* ---------- REGION GROWING ---------- */
    pcl::search::KdTree<pcl::PointXYZ>::Ptr wall_tree(new pcl::search::KdTree<pcl::PointXYZ>);
    wall_tree->setInputCloud(wall_cloud);

    pcl::RegionGrowing<pcl::PointXYZ,pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(wall_tree);
    reg.setSmoothnessThreshold(20.0/180.0*M_PI);
    reg.setMinClusterSize(300);

    std::vector<pcl::PointIndices> clusters;
    reg.extract(clusters);

    /* ---------- RANSAC + REFINEMENT ---------- */
    std::vector<WallSegment> walls;

    for (auto& c : clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wc(new pcl::PointCloud<pcl::PointXYZ>);
        for (int id : c.indices) wc->points.push_back(wall_cloud->points[id]);

        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::PointIndices inliers;
        pcl::ModelCoefficients plane;

        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.02);
        seg.setInputCloud(wc);
        seg.segment(inliers, plane);

        if (inliers.indices.size() < 500) continue;
        if (std::fabs(plane.values[2]) > 0.3f) continue; // verticality

        auto boundary = extractBoundary(wc, plane);
        float area = wallArea(boundary, plane);
        if (area < 0.1f) continue;

        WallSegment w;
        w.cloud = wc;
        w.boundary = boundary;
        w.plane = plane;
        w.centroid = centroidOf(wc);
        w.distance_from_sensor = w.centroid.norm();

        int s = walls.size();
        w.r=(s*77)%255; w.g=(s*151)%255; w.b=(s*231)%255;
        walls.push_back(w);
    }

    /* ---------- SORT & IDS ---------- */
    std::sort(walls.begin(),walls.end(),
        [](auto&a,auto&b){return a.distance_from_sensor<b.distance_from_sensor;});

    for (size_t i=0;i<walls.size();++i)
    {
        walls[i].id=i;
        walls[i].distance_from_previous =
            (i==0)?walls[i].distance_from_sensor:
            (walls[i].centroid-walls[i-1].centroid).norm();
    }

    /* ---------- LOG + VIS ---------- */
    pcl::visualization::PCLVisualizer viewer("Walls");
    viewer.setBackgroundColor(0.05,0.05,0.05);

    for (auto&w:walls)
    {
        std::cout<<"[Wall "<<w.id<<"] "
                 <<"Dist(sensor)="<<w.distance_from_sensor<<" m | "
                 <<"Dist(prev)="<<w.distance_from_previous<<" m | "
                 <<"Color="<<colorName(w.r,w.g,w.b)<<"\n";

        viewer.addPointCloud(
            w.cloud,
            pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>(
                w.cloud,w.r,w.g,w.b),
            "wall_"+std::to_string(w.id));

        viewer.addPointCloud(
            w.boundary,
            pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>(
                w.boundary,255,255,255),
            "boundary_"+std::to_string(w.id));

        viewer.setPointCloudRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
            6,
            "boundary_"+std::to_string(w.id));
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();
    return 0;
}
