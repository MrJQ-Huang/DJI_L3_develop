#include "qr_detect.hpp"
#include "lidar_detect.hpp"
int main(int argc,char**argv) {
 ros::init(argc,argv,"offline"); ros::NodeHandle nh;Params p=loadParameters(nh);
 QRDetect qr(nh,p);LidarDetect lidar(nh,p);
 auto cloud=pcl::PointCloud<Common::Point>::Ptr(new pcl::PointCloud<Common::Point>);
 if(pcl::io::loadPCDFile(p.bag_path,*cloud)<0)return 2;
 auto im=cv::imread(p.image_path);
 auto qc=pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
 auto lc=pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
 qr.detect_qr(im,qc);
 // Official PointCloud2 dispatch selects mech whenever ring exists.
 lidar.detect_mech_lidar(cloud,lc);
 pcl::io::savePCDFileBinary(p.output_path+"/edges.pcd",*lidar.getEdgeCloud());
 pcl::io::savePCDFileBinary(p.output_path+"/plane.pcd",*lidar.getPlaneCloud());
 std::cout<<"CENTER_COUNTS "<<qc->size()<<" "<<lc->size()<<std::endl;
 if(qc->size()!=4 || lc->size()!=4)return 3;
 auto qs=pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
 auto ls=pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
 sortPatternCenters(qc,qs,"camera");sortPatternCenters(lc,ls,"lidar");
 saveTargetHoleCenters(ls,qs,p);
 Eigen::Matrix4f t;
 pcl::registration::TransformationEstimationSVD<pcl::PointXYZ,pcl::PointXYZ> svd;
 svd.estimateRigidTransformation(*ls,*qs,t);
 std::ofstream f(p.output_path+"/matrix.txt");f<<std::setprecision(12)<<t<<std::endl;
 cv::imwrite(p.output_path+"/markers.png",qr.imageCopy_);
}
