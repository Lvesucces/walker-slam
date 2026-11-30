#pragma once
#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <string>
#include <functional>
namespace walker {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
struct Result {
  bool valid=false, ambiguous=false;
  std::string reason="no_candidate";
  Eigen::Matrix4f transform=Eigen::Matrix4f::Identity();
  double overlap=0,rmse=0,gap=0,seconds=0;
  int candidates=0;
};
Result register_clouds(const Cloud::ConstPtr& target,const Cloud::ConstPtr& source,
    const Eigen::Matrix4f* guess=nullptr,unsigned seed=42,const std::string& cache="",
    const std::function<double()>& elapsed_clock={});
std::string result_json(const Result& result);
}
