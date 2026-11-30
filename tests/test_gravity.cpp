#include <Eigen/Geometry>
#include <cassert>
#include <iostream>
#if __has_include("walker_gravity.hpp")
#include "walker_gravity.hpp"
int main(){
  auto r=walker::gravity_rotation(Eigen::Vector3d(0,0,-.998));
  assert((r*Eigen::Vector3d(0,0,-1)-Eigen::Vector3d::UnitZ()).norm()<1e-9);
  auto tilted=Eigen::Vector3d(.2,.1,-.9).normalized();
  assert((walker::gravity_rotation(tilted)*tilted-Eigen::Vector3d::UnitZ()).norm()<1e-9);
  bool failed=false;try{walker::gravity_rotation(Eigen::Vector3d::Zero());}catch(...){failed=true;}assert(failed);
  std::cout<<"gravity alignment upside-down/tilted IMU PASS\n";
}
#else
int main(){std::cerr<<"FAIL gravity alignment missing\n";return 1;}
#endif
