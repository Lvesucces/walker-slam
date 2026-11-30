#include "registration.hpp"
#include <pcl/common/centroid.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <numeric>
#include <random>
#include <sstream>

namespace walker {
using Clock=std::chrono::steady_clock;
using Normals=pcl::PointCloud<pcl::Normal>;
using Features=pcl::PointCloud<pcl::FPFHSignature33>;
struct Prepared {Cloud::Ptr cloud;Normals::Ptr normals;Features::Ptr features;};
struct Candidate {Eigen::Matrix4f t;double overlap=0,rmse=0,score=0;};
static Cloud::Ptr voxel(const Cloud::ConstPtr& input,float leaf){
  auto out=Cloud::Ptr(new Cloud);pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(input);filter.setLeafSize(leaf,leaf,leaf);filter.filter(*out);return out;
}
static bool finite_cloud(const Cloud::ConstPtr& c){
  if(!c||c->size()<200||c->size()>200000)return false;
  for(auto& p:*c)if(!p.getVector3fMap().allFinite()||p.getVector3fMap().cwiseAbs().maxCoeff()>1e5)return false;
  return true;
}
static Prepared prepare(const Cloud::ConstPtr& input,const std::string& cache){
  Prepared p{voxel(input,.25f),Normals::Ptr(new Normals),Features::Ptr(new Features)};
  if(p.cloud->size()>40000)throw std::runtime_error("coarse_map_point_limit");
  bool cached=false;
  if(!cache.empty()&&std::filesystem::exists(cache+".features.pcd")&&std::filesystem::exists(cache+".normals.pcd")){
    cached=pcl::io::loadPCDFile(cache+".features.pcd",*p.features)==0 && pcl::io::loadPCDFile(cache+".normals.pcd",*p.normals)==0 && p.features->size()==p.cloud->size() && p.normals->size()==p.cloud->size();
  }
  if(!cached){
    Eigen::Vector4f centroid;pcl::compute3DCentroid(*p.cloud,centroid);
    pcl::NormalEstimationOMP<pcl::PointXYZ,pcl::Normal> normals(2);
    normals.setInputCloud(p.cloud);normals.setRadiusSearch(.65);
    normals.setViewPoint(centroid.x(),centroid.y(),centroid.z()+.3f);normals.compute(*p.normals);
    pcl::FPFHEstimationOMP<pcl::PointXYZ,pcl::Normal,pcl::FPFHSignature33> features(2);
    features.setInputCloud(p.cloud);features.setInputNormals(p.normals);features.setRadiusSearch(1.0);features.compute(*p.features);
    // Fold angular sign bins: surface-normal sign depends on viewing side.
    // Candidate geometry and GICP, not descriptor distance, decide acceptance.
    for(auto& f:*p.features)for(int block=0;block<3;block++)for(int j=0;j<5;j++){
      float avg=.5f*(f.histogram[11*block+j]+f.histogram[11*block+10-j]);
      f.histogram[11*block+j]=f.histogram[11*block+10-j]=avg;
    }
    if(!cache.empty()){
      pcl::io::savePCDFileBinary(cache+".normals.pcd.tmp",*p.normals);
      pcl::io::savePCDFileBinary(cache+".features.pcd.tmp",*p.features);
      std::filesystem::rename(cache+".normals.pcd.tmp",cache+".normals.pcd");
      std::filesystem::rename(cache+".features.pcd.tmp",cache+".features.pcd");
    }
  }
  return p;
}
static bool observable(const Prepared& p){
  Eigen::Matrix3f m=Eigen::Matrix3f::Zero();int n=0;
  for(auto& normal:*p.normals){auto v=normal.getNormalVector3fMap();if(v.allFinite()&&v.norm()>.5f){m+=v*v.transpose();n++;}}
  if(n<100)return false;
  return Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f>(m/float(n)).eigenvalues().minCoeff()>.025f;
}
static bool matched_observable(const Cloud::ConstPtr& source,const Cloud::ConstPtr& target,
    const Normals& normals,pcl::KdTreeFLANN<pcl::PointXYZ>& tree,const Eigen::Matrix4f& t){
  std::vector<bool> used(target->size(),false);std::vector<int> id(1);std::vector<float> d(1);
  Eigen::Matrix3d normal_sum=Eigen::Matrix3d::Zero(),position_sum=Eigen::Matrix3d::Zero();
  Eigen::Vector3d mean=Eigen::Vector3d::Zero();int count=0;
  for(auto& point:*source){
    Eigen::Vector3f p=t.block<3,3>(0,0)*point.getVector3fMap()+t.block<3,1>(0,3);
    if(tree.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()),1,id,d)==0||d[0]>=.28f*.28f||used[id[0]])continue;
    used[id[0]]=true;Eigen::Vector3d n=normals[id[0]].getNormalVector3fMap().cast<double>();
    if(!n.allFinite()||n.norm()<.5)continue;
    Eigen::Vector3d q=(*target)[id[0]].getVector3fMap().cast<double>();
    normal_sum+=n*n.transpose();position_sum+=q*q.transpose();mean+=q;count++;
  }
  if(count<100)return false;
  mean/=count;
  auto spatial=Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(position_sum/count-mean*mean.transpose()).eigenvalues().eval();
  return Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(normal_sum/count).eigenvalues().minCoeff()>.025
    &&spatial(1)>.04&&spatial(2)>.25;
}
static bool distinct(const Eigen::Matrix4f& a,const Eigen::Matrix4f& b,float distance=.6f,float angle=.2f){
  return (a.block<3,1>(0,3)-b.block<3,1>(0,3)).norm()>distance || Eigen::AngleAxisf(a.block<3,3>(0,0)*b.block<3,3>(0,0).transpose()).angle()>angle;
}
static Candidate score(const Cloud::ConstPtr& source,pcl::KdTreeFLANN<pcl::PointXYZ>& tree,const Eigen::Matrix4f& t,float threshold,int stride=1){
  Candidate c;c.t=t;double squared=0;int hit=0,count=0;
  std::vector<int> id(1);std::vector<float> d(1);
  for(size_t i=0;i<source->size();i+=stride){
    Eigen::Vector3f v=t.block<3,3>(0,0)*(*source)[i].getVector3fMap()+t.block<3,1>(0,3);
    pcl::PointXYZ q(v.x(),v.y(),v.z());count++;
    if(tree.nearestKSearch(q,1,id,d)>0&&d[0]<threshold*threshold){hit++;squared+=d[0];}
  }
  c.overlap=count?double(hit)/count:0;c.rmse=hit?std::sqrt(squared/hit):threshold;
  c.score=c.overlap-.25*c.rmse/threshold;return c;
}
static std::vector<Candidate> global_candidates(const Prepared& target,const Prepared& source,unsigned seed,bool& exhausted,double& discarded_score){
  auto good=Features::Ptr(new Features);std::vector<int> target_ids;
  for(size_t i=0;i<target.features->size();i++){
    bool finite=true;for(float v:(*target.features)[i].histogram)finite=finite&&std::isfinite(v);
    if(finite){good->push_back((*target.features)[i]);target_ids.push_back(i);}
  }
  if(good->size()<100)return {};
  pcl::KdTreeFLANN<pcl::FPFHSignature33> feature_tree;feature_tree.setInputCloud(good);
  std::vector<std::vector<int>> matches(source.cloud->size());std::vector<int> valid;
  for(size_t i=0;i<source.features->size();i++){
    bool finite=true;for(float v:(*source.features)[i].histogram)finite=finite&&std::isfinite(v);
    if(!finite)continue;
    std::vector<int> indices(12);std::vector<float> distances(12);
    int k=feature_tree.nearestKSearch((*source.features)[i],12,indices,distances);
    for(int j=0;j<k;j++)matches[i].push_back(target_ids[indices[j]]);
    if(k)valid.push_back(i);
  }
  if(valid.size()<100)return {};
  std::mt19937 rng(seed);pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(target.cloud);
  std::vector<Candidate> pool;auto begin=Clock::now();
  for(int it=0;it<80000;it++){
    if(it%256==0&&std::chrono::duration<double>(Clock::now()-begin).count()>7.){exhausted=true;break;}
    int a=valid[rng()%valid.size()],b=valid[rng()%valid.size()];if(a==b)continue;
    auto s1=(*source.cloud)[a].getVector3fMap(),s2=(*source.cloud)[b].getVector3fMap();
    Eigen::Vector3f ds=s2-s1;float length=ds.head<2>().norm();if(length<1.f)continue;
    auto t1=(*target.cloud)[matches[a][rng()%matches[a].size()]].getVector3fMap();
    auto t2=(*target.cloud)[matches[b][rng()%matches[b].size()]].getVector3fMap();
    Eigen::Vector3f dt=t2-t1;
    if(std::abs(dt.head<2>().norm()-length)>.22f||std::abs(dt.z()-ds.z())>.25f)continue;
    float yaw=std::atan2(dt.y(),dt.x())-std::atan2(ds.y(),ds.x());
    Eigen::Matrix4f t=Eigen::Matrix4f::Identity();t.block<3,3>(0,0)=Eigen::AngleAxisf(yaw,Eigen::Vector3f::UnitZ()).toRotationMatrix();
    t.block<3,1>(0,3)=(t1+t2)*.5f-t.block<3,3>(0,0)*((s1+s2)*.5f);
    auto c=score(source.cloud,tree,t,.45f,std::max(1,int(source.cloud->size()/100)));
    if(c.overlap<.4)continue;
    auto same=std::find_if(pool.begin(),pool.end(),[&](const Candidate& old){return !distinct(old.t,t);});
    if(same!=pool.end()){if(c.score>same->score)*same=c;}
    else pool.push_back(c);
    std::sort(pool.begin(),pool.end(),[](auto& a,auto& b){return a.score>b.score;});
    if(pool.size()>16){discarded_score=std::max(discarded_score,pool.back().score);pool.resize(16);}
  }
  return pool;
}
Result register_clouds(const Cloud::ConstPtr& target,const Cloud::ConstPtr& source,const Eigen::Matrix4f* guess,unsigned seed,const std::string& cache,const std::function<double()>& elapsed_clock){
  Result r;auto begin=Clock::now();
  auto elapsed=[&](){return elapsed_clock?elapsed_clock():std::chrono::duration<double>(Clock::now()-begin).count();};
  auto finish=[&](){r.seconds=std::chrono::duration<double>(Clock::now()-begin).count();return r;};
  if(!finite_cloud(target)||!finite_cloud(source)){r.reason="invalid_point_cloud";return finish();}
  try{
    auto s=prepare(source,"");
    if(!observable(s)){r.reason="insufficient_3d_structure";return finish();}
    std::vector<Candidate> candidates;bool exhausted=false;double discarded_score=-1.;
    if(guess){
      if(!guess->allFinite()||std::abs(guess->block<3,3>(0,0).determinant()-1.f)>.01f){r.reason="invalid_guess";return finish();}
      candidates.push_back({*guess});
    }else candidates=global_candidates(prepare(target,cache),s,seed,exhausted,discarded_score);
    r.candidates=candidates.size();
    if(exhausted){r.reason="search_budget_exhausted";return finish();}
    if(candidates.empty())return finish();
    if(!guess&&discarded_score>=candidates.front().score-.09){r.ambiguous=true;r.reason="candidate_limit_ambiguity";return finish();}
    auto fine_source=voxel(source,.16f),fine_target=voxel(target,.16f);
    if(fine_source->size()>25000||fine_target->size()>100000){r.reason="fine_point_limit";return finish();}
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(fine_target);
    Normals target_normals;pcl::NormalEstimationOMP<pcl::PointXYZ,pcl::Normal> normal_estimator(2);
    normal_estimator.setInputCloud(fine_target);normal_estimator.setRadiusSearch(.45);normal_estimator.compute(target_normals);
    std::vector<Candidate> refined;
    for(size_t i=0;i<candidates.size();i++){
      if(elapsed()>16.){exhausted=true;break;}
      pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> gicp;
      gicp.setInputSource(fine_source);gicp.setInputTarget(fine_target);
      gicp.setMaxCorrespondenceDistance(.8);gicp.setMaximumIterations(25);
      gicp.setMaximumOptimizerIterations(12);gicp.setTransformationEpsilon(1e-5);
      Cloud aligned;gicp.align(aligned,candidates[i].t);
      Eigen::Matrix4f t=gicp.getFinalTransformation();
      if(!t.allFinite()||t(2,2)<std::cos(.15f))continue;
      auto c=score(fine_source,tree,t,.28f);
      if(c.overlap<.62||c.rmse>.16)continue;
      if(!matched_observable(fine_source,fine_target,target_normals,tree,t))continue;
      auto same=std::find_if(refined.begin(),refined.end(),[&](const Candidate& old){return !distinct(old.t,t,.4f,.12f);});
      if(same==refined.end())refined.push_back(c);else if(c.score>same->score)*same=c;
    }
    exhausted=exhausted||elapsed()>16.;
    if(refined.empty()){r.reason=exhausted?"search_budget_exhausted":"low_overlap_residual_or_geometry";return finish();}
    std::sort(refined.begin(),refined.end(),[](auto& a,auto& b){return a.score>b.score;});
    auto best=refined.front();r.transform=best.t;r.overlap=best.overlap;r.rmse=best.rmse;
    if(exhausted){r.reason="search_budget_exhausted";return finish();}
    r.gap=refined.size()>1?best.score-refined[1].score:1.;
    if(!guess&&refined.size()>1&&r.gap<.09){r.ambiguous=true;r.reason="ambiguous_candidates";return finish();}
    r.valid=true;r.reason="accepted";return finish();
  }catch(const std::exception&){r.reason="registration_error";return finish();}
}
std::string result_json(const Result& r){
  std::ostringstream o;o<<std::setprecision(9)<<"{\"valid\":"<<(r.valid?"true":"false")<<",\"ambiguous\":"<<(r.ambiguous?"true":"false")
    <<",\"reason\":\""<<r.reason<<"\",\"overlap\":"<<r.overlap<<",\"rmse\":"<<r.rmse<<",\"gap\":"<<r.gap<<",\"seconds\":"<<r.seconds<<",\"candidates\":"<<r.candidates<<",\"transform\":[";
  for(int i=0;i<16;i++){if(i)o<<',';o<<r.transform(i/4,i%4);}o<<"]}";return o.str();
}
}
