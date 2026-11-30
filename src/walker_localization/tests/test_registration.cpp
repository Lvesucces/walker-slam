#include "registration.hpp"
#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <iostream>
#include <random>
#include <stdexcept>

void check(bool b,const char* text){if(!b)throw std::runtime_error(text);}
walker::Cloud::Ptr room(){
  auto c=walker::Cloud::Ptr(new walker::Cloud);
  std::mt19937 rng(17);std::uniform_real_distribution<float> noise(-.008,.008);
  auto add=[&](float x,float y,float z){c->push_back(pcl::PointXYZ(x+noise(rng),y+noise(rng),z+noise(rng)));};
  for(float x=0;x<6;x+=.09)for(float y=0;y<4;y+=.09)add(x,y,-1.5);
  for(float z=-1.5;z<1.3;z+=.09){
    for(float x=0;x<6;x+=.09){add(x,0,z);add(x,4,z);}
    for(float y=0;y<4;y+=.09){add(0,y,z);add(6,y,z);}
  }
  for(int box=0;box<3;box++)for(float u=0;u<.7+box*.17;u+=.07)for(float v=-1.5;v<-.1+box*.35;v+=.07){
    add(1.1+box*1.6+u,.8+box*.8,v);add(1.1+box*1.6,.8+box*.8+u,v);
  }
  // An asymmetric diagonal divider makes this a positive global-localization
  // fixture; an almost empty rectangular room legitimately has competing poses.
  for(float u=0;u<2.2;u+=.055)for(float z=-1.5;z<1.1;z+=.055)add(1.7+.4*u,1.2+.65*u,z);
  return c;
}
int main(){try{
  auto target=room();auto visible=walker::Cloud::Ptr(new walker::Cloud);
  for(auto p:*target)if(p.x<4.8)visible->push_back(p);
  Eigen::Matrix4f truth=Eigen::Matrix4f::Identity();
  truth.block<3,3>(0,0)=Eigen::AngleAxisf(2.1f,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  truth.block<3,1>(0,3)=Eigen::Vector3f(2.3,-1.4,.2);
  auto source=walker::Cloud::Ptr(new walker::Cloud);pcl::transformPointCloud(*visible,*source,truth.inverse());
  auto r=walker::register_clouds(target,source,nullptr,42);
  std::cout<<"global "<<walker::result_json(r)<<std::endl;
  check(r.valid,"automatic yaw/position not recovered");
  check((r.transform.block<3,1>(0,3)-truth.block<3,1>(0,3)).norm()<.18,"wrong translation");
  check(Eigen::AngleAxisf(r.transform.block<3,3>(0,0)*truth.block<3,3>(0,0).transpose()).angle()<.08,"wrong heading");
  // A monotonic deadline advances past the budget after the first refinement.
  // A good first fit cannot settle whether the unevaluated alternatives compete.
  int clock_reads=0;
  auto exhausted=walker::register_clouds(target,source,nullptr,42,"",[&](){return clock_reads++==0?0.:17.;});
  std::cout<<"exhausted "<<walker::result_json(exhausted)<<std::endl;
  check(exhausted.overlap>.9,"deadline fixture must first produce a good fit");
  check(!exhausted.valid,"deadline after one fit must not imply a unique anchor");
  auto guess=truth;guess(0,3)+=.12;auto tracked=walker::register_clouds(target,source,&guess);
  check(tracked.valid,"tracking failed");
  // Unmatched walls must not make matched floor geometry look observable.
  auto floor=walker::Cloud::Ptr(new walker::Cloud);
  for(float x=-5;x<5;x+=.18)for(float y=-5;y<5;y+=.18)floor->push_back(pcl::PointXYZ(x,y,0));
  auto floor_clutter=walker::Cloud::Ptr(new walker::Cloud(*floor));
  for(float u=0;u<4;u+=.18)for(float z=2;z<6;z+=.18){
    floor_clutter->push_back(pcl::PointXYZ(15,u,z));
    floor_clutter->push_back(pcl::PointXYZ(u,15,z));
  }
  auto identity=Eigen::Matrix4f::Identity().eval();
  auto degenerate=walker::register_clouds(floor,floor_clutter,&identity);
  std::cout<<"matched floor "<<walker::result_json(degenerate)<<std::endl;
  check(!degenerate.valid,"unmatched 3D clutter must not validate floor-only tracking");
  auto twin=walker::Cloud::Ptr(new walker::Cloud(*target));
  for(auto p:*target){p.x+=20;twin->push_back(p);}
  auto ambiguous=walker::register_clouds(twin,visible,nullptr,11);
  std::cout<<"twins "<<walker::result_json(ambiguous)<<std::endl;
  check(!ambiguous.valid&&ambiguous.ambiguous,"identical rooms must be ambiguous");
  auto plane=walker::Cloud::Ptr(new walker::Cloud);
  for(float x=0;x<4;x+=.1)for(float y=0;y<3;y+=.1)plane->push_back(pcl::PointXYZ(x,y,0));
  check(!walker::register_clouds(target,plane).valid,"plane must not anchor");
  auto absent=walker::Cloud::Ptr(new walker::Cloud);
  std::mt19937 gen(3);std::uniform_real_distribution<float> d(-10,10);
  for(int i=0;i<600;i++)absent->push_back(pcl::PointXYZ(d(gen),d(gen),d(gen)));
  check(!walker::register_clouds(target,absent).valid,"unrelated input must not anchor");
  std::cout<<"registration checks passed"<<std::endl;return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}}
