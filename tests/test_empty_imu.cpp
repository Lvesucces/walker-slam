#include <rclcpp/rclcpp.hpp>
#include "../src/FAST_LIO/src/IMU_Processing.hpp"
#include <iostream>

int main() {
  ImuProcess process;
  esekfom::esekf<state_ikfom, 12, input_ikfom> filter;
  MeasureGroup missing_imu;
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  cloud->push_back(PointType());
  process.Process(missing_imu, filter, cloud);
  if (!cloud->empty()) {
    std::cerr << "FAIL: a scan without IMU retained the previous deskewed cloud\n";
    return 1;
  }
  std::cout << "Missing IMU cannot republish a previous cloud PASS\n";
}
