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
#include <pcl/filters/extract_indices.h>

#include <pcl/segmentation/region_growing.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>

#include <pcl/visualization/pcl_visualizer.h>

/* =========================================================
 * Helper: get file extension
 * ========================================================= */
static std::string getExtension(const std::string& file)
{
    return file.substr(file.find_last_of('.') + 1);
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: ./wall_segmentation_hybrid <input.{pcd|ply|obj}>\n";
        return -1;
    }

    std::string filename = argv[1];
    std::string ext = getExtension(filename);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);

    /* =========================================================
     * 1–3. INPUT LOADING (UNCHANGED)
     * ========================================================= */
    if (ext == "pcd")
    {
        pcl::PCLPointCloud2 cloud_blob;
        pcl::io::loadPCDFile(filename, cloud_blob);

        int x_off=-1, y_off=-1, z_off=-1;
        bool is_int=false;

        for (const auto& f : cloud_blob.fields)
        {
            if (f.name=="x"){x_off=f.offset; if(f.datatype==pcl::PCLPointField::INT32) is_int=true;}
            if (f.name=="y") y_off=f.offset;
            if (f.name=="z") z_off=f.offset;
        }

        cloud->width=cloud_blob.width;
        cloud->height=cloud_blob.height;
        cloud->points.resize(cloud->width*cloud->height);

        for (size_t i=0;i<cloud->points.size();++i)
        {
            const uint8_t* ptr=&cloud_blob.data[i*cloud_blob.point_step];
            if(is_int){
                cloud->points[i].x=(*reinterpret_cast<const int*>(ptr+x_off))*0.001f;
                cloud->points[i].y=(*reinterpret_cast<const int*>(ptr+y_off))*0.001f;
                cloud->points[i].z=(*reinterpret_cast<const int*>(ptr+z_off))*0.001f;
            } else {
                cloud->points[i].x=*reinterpret_cast<const float*>(ptr+x_off);
                cloud->points[i].y=*reinterpret_cast<const float*>(ptr+y_off);
                cloud->points[i].z=*reinterpret_cast<const float*>(ptr+z_off);
            }
        }
    }
    else if (ext=="ply") pcl::io::loadPLYFile(filename,*cloud);
    else if (ext=="obj"){
        pcl::PolygonMesh mesh;
        pcl::io::loadOBJFile(filename,mesh);
        pcl::fromPCLPointCloud2(mesh.cloud,*cloud);
    }

    /* =========================================================
     * 4. Downsample (UNCHANGED)
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ds(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(0.05f,0.05f,0.05f);
    voxel.filter(*cloud_ds);

    /* =========================================================
     * 5. Normal Estimation (UNCHANGED)
     * ========================================================= */
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud_ds);

    pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> ne;
    ne.setInputCloud(cloud_ds);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(0.2);
    ne.compute(*normals);

    /* =========================================================
     * 6. Normal Filtering (UNCHANGED)
     * ========================================================= */
    pcl::PointCloud<pcl::PointXYZ>::Ptr wall_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::Normal>::Ptr wall_normals(new pcl::PointCloud<pcl::Normal>);

    for(size_t i=0;i<normals->size();++i)
        if(std::fabs(normals->points[i].normal_z)<0.8f){
            wall_cloud->points.push_back(cloud_ds->points[i]);
            wall_normals->points.push_back(normals->points[i]);
        }

    /* =========================================================
     * 7. Region Growing (UNCHANGED)
     * ========================================================= */
    pcl::RegionGrowing<pcl::PointXYZ,pcl::Normal> reg;
    reg.setInputCloud(wall_cloud);
    reg.setInputNormals(wall_normals);
    reg.setSearchMethod(tree);
    reg.setSmoothnessThreshold(15.0f/180.0f*M_PI);
    reg.setMinClusterSize(500);

    std::vector<pcl::PointIndices> wall_clusters;
    reg.extract(wall_clusters);

    /* =========================================================
     * 8. RANSAC + EUCLIDEAN REFINEMENT (NEW)
     * ========================================================= */
    pcl::visualization::PCLVisualizer viewer("Hybrid Wall Segmentation");
    viewer.setBackgroundColor(0.05,0.05,0.05);

    int final_id=0;

    for(const auto& cluster:wall_clusters)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr wall_i(new pcl::PointCloud<pcl::PointXYZ>);
        for(int idx:cluster.indices) wall_i->points.push_back(wall_cloud->points[idx]);

        // ---- RANSAC ----
        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients coeffs;

        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.01);
        seg.setInputCloud(wall_i);
        seg.segment(*inliers, coeffs);

        if(inliers->indices.size()<500) continue;

        // ---- Extract inliers ----
        pcl::ExtractIndices<pcl::PointXYZ> extract;
        pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        extract.setInputCloud(wall_i);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);

        // ---- Euclidean Clustering ----
        pcl::search::KdTree<pcl::PointXYZ>::Ptr ec_tree(new pcl::search::KdTree<pcl::PointXYZ>);
        ec_tree->setInputCloud(plane_cloud);

        std::vector<pcl::PointIndices> ec_clusters;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(0.4);   // 30 cm gap
        ec.setMinClusterSize(500);
        ec.setSearchMethod(ec_tree);
        ec.setInputCloud(plane_cloud);
        ec.extract(ec_clusters);

        // ---- Final wall instances ----
        for(const auto& ec_idx:ec_clusters)
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr final_wall(new pcl::PointCloud<pcl::PointXYZ>);
            for(int i:ec_idx.indices) final_wall->points.push_back(plane_cloud->points[i]);

            pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>
                color(final_wall,(final_id*77)%255,(final_id*151)%255,(final_id*231)%255);

            viewer.addPointCloud(final_wall,color,"wall_"+std::to_string(final_id));
            final_id++;
        }
    }

    viewer.addCoordinateSystem(1.0);
    viewer.spin();
    return 0;
}
