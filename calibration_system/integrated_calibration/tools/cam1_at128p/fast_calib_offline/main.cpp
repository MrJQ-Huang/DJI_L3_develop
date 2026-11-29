#include "qr_detect.hpp"
#include "lidar_detect.hpp"

// Sort an upright target as viewed from a 360-degree LiDAR. Only permutes
// centers: the raw sensor frame and the estimated extrinsic stay unchanged.
bool sortRadialCenters(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                      pcl::PointCloud<pcl::PointXYZ>::Ptr sorted) {
 Eigen::Vector4f center; pcl::compute3DCentroid(*cloud,center);
 const double radius=std::hypot(center[0],center[1]);
 if(radius<0.1)return false;
 const Eigen::Vector3d right(center[1]/radius,-center[0]/radius,0);
 std::vector<std::pair<double,int>> angles;
 for(size_t i=0;i<cloud->size();++i) {
  const auto& p=cloud->at(i);
  const Eigen::Vector3d delta(p.x-center[0],p.y-center[1],p.z-center[2]);
  angles.emplace_back(std::atan2(-delta.z(),right.dot(delta)),i);
 }
 std::sort(angles.begin(),angles.end());
 // Match sortPatternCenters' image convention: TL, BL, BR, TR.
 const int indices[]={0,3,2,1};
 sorted->clear();
 for(int i:indices) sorted->push_back(cloud->at(angles[i].second));
 return true;
}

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
 for(const auto& candidate : *lidar.getCenterZ0Cloud())
  std::cout<<"LIDAR_CIRCLE_CANDIDATE_ALIGNED "<<candidate.x<<" "<<candidate.y<<" "<<candidate.z<<std::endl;
 std::cout<<"CENTER_COUNTS "<<qc->size()<<" "<<lc->size()<<std::endl;
 if(qc->size()!=4 || lc->size()!=4)return 3;
 auto qs=pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
 auto ls=pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
 sortPatternCenters(qc,qs,"camera");
 std::string sort_mode;nh.param("lidar_sort_mode",sort_mode,std::string());
 if(sort_mode=="radial_upright") {
  if(!sortRadialCenters(lc,ls))return 4;
  std::cout<<"LIDAR_SORT radial_upright"<<std::endl;
 } else sortPatternCenters(lc,ls,"lidar");
 saveTargetHoleCenters(ls,qs,p);
 Eigen::Matrix4f t;
 pcl::registration::TransformationEstimationSVD<pcl::PointXYZ,pcl::PointXYZ> svd;
 svd.estimateRigidTransformation(*ls,*qs,t);
 std::ofstream f(p.output_path+"/matrix.txt");f<<std::setprecision(12)<<t<<std::endl;
 cv::imwrite(p.output_path+"/markers.png",qr.imageCopy_);
}
