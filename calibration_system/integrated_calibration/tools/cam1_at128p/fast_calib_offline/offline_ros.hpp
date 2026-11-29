#pragma once
#define PCL_NO_PRECOMPILE
#include <flann/flann.hpp>
#include <opencv2/opencv.hpp>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <unordered_map>
#include <pcl/filters/passthrough.h>
#define ROS_INFO(...) do { std::printf(__VA_ARGS__);std::printf("\n"); } while(0)
#define ROS_WARN(...) ROS_INFO(__VA_ARGS__)
#define ROS_ERROR(...) ROS_INFO(__VA_ARGS__)
namespace sensor_msgs { struct PointCloud2 {}; }
namespace ros {
inline std::string config;
inline void init(int argc,char**argv,const char*) {if(argc>1) config=argv[1];}
struct Publisher {};
struct NodeHandle {
 cv::FileStorage fs;
 NodeHandle():fs(config,cv::FileStorage::READ) {}
 template<class T> void param(const std::string& k,T&v,const T&d) {v=d;if(!fs[k].empty())fs[k]>>v;}
 template<class T> Publisher advertise(const char*,int) {return {};}
};
}
