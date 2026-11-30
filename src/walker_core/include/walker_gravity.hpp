#pragma once
#include <Eigen/Geometry>
#include <stdexcept>
namespace walker {
inline Eigen::Matrix3d gravity_rotation(const Eigen::Vector3d& acceleration) {
  if(!acceleration.allFinite() || acceleration.norm()<.1) throw std::runtime_error("invalid stationary IMU mean");
  return Eigen::Quaterniond::FromTwoVectors(acceleration.normalized(),Eigen::Vector3d::UnitZ()).toRotationMatrix();
}
}
