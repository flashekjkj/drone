#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/features/normal_3d.h>
#include <pcl/surface/gp3.h>
#include <iostream>
int main(int argc,char**argv){
 if(argc<3){std::cerr<<"Usage: reconstruct_mesh input.pcd output.ply [voxel_m=0.05] [radius_m=0.6]\n";return 1;}
 double leaf=argc>3?std::stod(argv[3]):.05, radius=argc>4?std::stod(argv[4]):.6;
 if(leaf<=0||radius<=leaf)return 1;
 pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>), cloud(new pcl::PointCloud<pcl::PointXYZ>);
 if(pcl::io::loadPCDFile(argv[1],*raw)<0||raw->size()<100){std::cerr<<"Need at least 100 valid points\n";return 2;}
 pcl::VoxelGrid<pcl::PointXYZ> vg;vg.setInputCloud(raw);vg.setLeafSize(leaf,leaf,leaf);vg.filter(*cloud);
 pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
 pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> ne;ne.setInputCloud(cloud);ne.setSearchMethod(tree);ne.setKSearch(20);
 pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);ne.compute(*normals);
 pcl::PointCloud<pcl::PointNormal>::Ptr both(new pcl::PointCloud<pcl::PointNormal>);pcl::concatenateFields(*cloud,*normals,*both);
 pcl::search::KdTree<pcl::PointNormal>::Ptr nt(new pcl::search::KdTree<pcl::PointNormal>);
 pcl::GreedyProjectionTriangulation<pcl::PointNormal> gp;gp.setSearchRadius(radius);gp.setMu(2.5);gp.setMaximumNearestNeighbors(80);gp.setMaximumSurfaceAngle(0.785398);gp.setMinimumAngle(0.174533);gp.setMaximumAngle(2.0944);gp.setNormalConsistency(false);gp.setInputCloud(both);gp.setSearchMethod(nt);
 pcl::PolygonMesh mesh;gp.reconstruct(mesh);if(mesh.polygons.empty()){std::cerr<<"No triangles: acquire denser overlapping scans\n";return 3;}
 if(pcl::io::savePLYFile(argv[2],mesh)<0)return 4;
 std::cout<<"Saved "<<mesh.polygons.size()<<" triangles; partial observed surface, not watertight CAD; preserve original PCD for defect analysis.\n";return 0;
}
