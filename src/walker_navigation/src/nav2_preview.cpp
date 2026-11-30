// Computational plugins only. This process has no command publisher or motion SDK.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_costmap_2d/inflation_layer.hpp>
#include <nav2_smac_planner/smac_planner_hybrid.hpp>
#include <nav2_mppi_controller/optimizer.hpp>
#include <nav2_mppi_controller/tools/utils.hpp>
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/DubinsStateSpace.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "nav2_dubins.hpp"
using namespace walker_mppi;
using Clock = std::chrono::steady_clock;
static constexpr const char * NS = "/walker_slam/navigation/internal";
static Pose pose(const J & j) {
  if (!j.is_array() || j.size()!=3) throw std::runtime_error("invalid_pose");
  return {number(j[0]), number(j[1]), angle(number(j[2]))};
}
static geometry_msgs::msg::PoseStamped rosPose(const Pose & p, const std::string & frame) {
  geometry_msgs::msg::PoseStamped out;out.header.frame_id=frame;
  out.pose.position.x=p[0];out.pose.position.y=p[1];
  out.pose.orientation.z=std::sin(p[2]/2);out.pose.orientation.w=std::cos(p[2]/2);return out;
}
static std::vector<Pose> connectMeasuredStart(const Pose & start,const std::vector<Pose> & path,const Motion & m,const Grid & g,const std::vector<XY> & polygon){
  if(std::abs(angle(path.front()[2]-start[2]))<1e-6)return path;
  double along=0.;
  for(size_t i=1;i<path.size();++i){
    along+=std::hypot(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1]);
    if(along>1.5)break;
    if(along<.35)continue;
    auto prefix=directDubins(start,path[i],m,g,polygon,along+.15);
    if(prefix.empty())continue;
    prefix.insert(prefix.end(),path.begin()+i+1,path.end());return prefix;
  }
  throw std::runtime_error("measured_start_connector_unavailable");
}
// Humble's analytic search tail stores positions on a continuous Dubins curve,
// but rounds each heading to a bin. Reconstruct that tail with the same bounded
// forward-only geometry instead of treating the rounded headings as a motion.
static std::vector<Pose> continuousSearchTail(const std::vector<Pose> & path,const Motion & m,const Grid & g,const std::vector<XY> & polygon){
  size_t valid=0;
  for(size_t i=1;i<path.size();++i){
    auto a=path[i-1],b=path[i];double dx=b[0]-a[0],dy=b[1]-a[1],d=std::hypot(dx,dy),turn=angle(b[2]-a[2]),h=a[2]+turn/2;
    if((d<1e-5&&std::abs(turn)>1e-4)||dx*std::cos(h)+dy*std::sin(h)<-1e-6||
       std::abs(-dx*std::sin(h)+dy*std::cos(h))>std::max(.002,d*.1)||
       (std::abs(turn)>1e-6&&d/(2*std::sin(std::abs(turn)/2))<m.radius*.98))break;
    valid=i;
  }
  if(valid+1==path.size())return path;
  double remaining=0.;
  for(size_t i=valid+1;i<path.size();++i)remaining+=std::hypot(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1]);
  // Bound retries as well as connector length; a failure remains a rejected plan.
  for(size_t tries=0;tries<64;++tries){
    auto tail=directDubins(path[valid],path.back(),m,g,polygon,remaining+.15);
    if(!tail.empty()){std::vector<Pose> out(path.begin(),path.begin()+valid);out.insert(out.end(),tail.begin(),tail.end());return out;}
    if(valid==0)break;
    remaining+=std::hypot(path[valid][0]-path[valid-1][0],path[valid][1]-path[valid-1][1]);--valid;
  }
  throw RetryablePlanError("continuous_search_tail_unavailable");
}
// When a searched route bends around one or more obstacles, a single direct
// Dubins tail from the first quantized heading step to the goal cuts across
// obstacles. Stitch C1-continuous, forward-only, sweep-verified Dubins arcs
// along Smac's obstacle-free corridor instead.
static std::vector<Pose> stitchContinuousPath(const Pose & start,const std::vector<Pose> & path,const Pose & goal,const Motion & m,const Grid & g,const std::vector<XY> & polygon){
  if(path.size()<2)throw RetryablePlanError("continuous_search_tail_unavailable");
  std::vector<double> cum(path.size(),0.);
  for(size_t i=1;i<path.size();++i)cum[i]=cum[i-1]+std::hypot(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1]);
  double total=cum.back();
  auto chordHeading=[&](size_t idx)->double{
    size_t lo=idx,hi=idx;
    while(lo>0&&cum[idx]-cum[lo]<.20)--lo;
    while(hi+1<path.size()&&cum[hi]-cum[idx]<.20)++hi;
    double dx=path[hi][0]-path[lo][0],dy=path[hi][1]-path[lo][1];
    if(std::hypot(dx,dy)<1e-4)return path[idx][2];
    double h=std::atan2(dy,dx);
    return std::abs(angle(h-path[idx][2]))<.62?h:path[idx][2];
  };
  auto solveWithMode=[&](bool use_chord)->std::vector<Pose>{
    std::vector<Pose> nodes{start};
    std::vector<double> node_arc{0.};
    double spacing=std::max(.25,total/36.);
    double last_arc=0.;
    for(size_t i=1;i+1<path.size();++i){
      if(cum[i]<.25||total-cum[i]<.25)continue;
      if(cum[i]-last_arc<spacing)continue;
      nodes.push_back({path[i][0],path[i][1],use_chord?chordHeading(i):path[i][2]});
      node_arc.push_back(cum[i]);
      last_arc=cum[i];
    }
    size_t end_idx=nodes.size();
    nodes.push_back(goal);
    node_arc.push_back(total);
    std::vector<bool> dead(nodes.size(),false);
    std::vector<std::vector<Pose>> chain;
    size_t budget=0;
    auto dfs=[&](auto && self,size_t u)->bool{
      if(u==end_idx)return true;
      for(size_t v=end_idx;v>u;--v){
        if(dead[v])continue;
        double seg_arc=std::max(0.,node_arc[v]-node_arc[u]);
        double max_len=seg_arc+std::min(.60,std::max(.20,.25*seg_arc));
        if(++budget>400)return false;
        auto seg=directDubins(nodes[u],nodes[v],m,g,polygon,max_len);
        if(seg.empty()&&v==end_idx&&std::hypot(path.back()[0]-goal[0],path.back()[1]-goal[1])+std::abs(angle(path.back()[2]-goal[2]))>1e-4){
          if(++budget>400)return false;
          seg=directDubins(nodes[u],path.back(),m,g,polygon,max_len);
        }
        if(seg.empty())continue;
        chain.push_back(std::move(seg));
        if(self(self,v))return true;
        chain.pop_back();
      }
      dead[u]=true;
      return false;
    };
    if(!dfs(dfs,0))return {};
    std::vector<Pose> out;
    for(const auto & seg:chain){
      if(out.empty())out.insert(out.end(),seg.begin(),seg.end());
      else out.insert(out.end(),seg.begin()+1,seg.end());
    }
    return out;
  };
  auto out=solveWithMode(true);
  if(out.empty())out=solveWithMode(false);
  if(out.empty())throw RetryablePlanError("continuous_search_tail_unavailable");
  return out;
}
class GoalChecker:public nav2_core::GoalChecker {
 public:
  double p=.1,y=.1;
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr &,const std::string &,const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(const geometry_msgs::msg::Pose &,const geometry_msgs::msg::Pose &,const geometry_msgs::msg::Twist &) override {return false;}
  bool getTolerances(geometry_msgs::msg::Pose & pt,geometry_msgs::msg::Twist & vt) override {
    pt.position.x=p;pt.position.y=p;pt.orientation.z=std::sin(y/2);pt.orientation.w=std::cos(y/2);vt.linear.x=.01;vt.angular.z=.01;return true;
  }
};
class Host {
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> parent;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> global,local;
  std::unique_ptr<nav2_smac_planner::SmacPlannerHybrid> planner;
  std::unique_ptr<mppi::ParametersHandler> params;
  std::unique_ptr<PreviewOptimizer> optimizer;
  std::string active;
  template<class T>void param(const std::string & key,const T & value){
    if(!parent->has_parameter(key))parent->declare_parameter<T>(key,value);else parent->set_parameter(rclcpp::Parameter(key,value));
  }
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap(const std::string & name,const std::string & frame){
    auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>(name,NS,name);
    cm->set_parameters({rclcpp::Parameter("global_frame",frame),rclcpp::Parameter("robot_base_frame","walker_nav_base"),
      rclcpp::Parameter("plugins",std::vector<std::string>{"inflation"}),rclcpp::Parameter("footprint",std::string("[[0.1,0.1],[-0.1,0], [0.1,-0.1]]")),
      rclcpp::Parameter("footprint_padding",0.0),rclcpp::Parameter("track_unknown_space",true),rclcpp::Parameter("rolling_window",false)});
    cm->declare_parameter("inflation.plugin",std::string("nav2_costmap_2d::InflationLayer"));
    cm->declare_parameter("inflation.inflation_radius",3.0);cm->declare_parameter("inflation.cost_scaling_factor",3.0);
    if(cm->on_configure(rclcpp_lifecycle::State())!=nav2_util::CallbackReturn::SUCCESS)throw std::runtime_error("costmap_configuration_failed");
    return cm;
  }
  void load(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> cm,const Grid & g,const std::vector<XY> & polygon){
    cm->getLayeredCostmap()->resizeMap(g.w,g.h,g.res,g.ox,g.oy,true);
    std::vector<geometry_msgs::msg::Point> footprint;for(auto p:polygon){geometry_msgs::msg::Point v;v.x=p[0];v.y=p[1];footprint.push_back(v);}cm->setRobotFootprint(footprint);
    auto map=cm->getCostmap();for(unsigned y=0;y<g.h;++y)for(unsigned x=0;x<g.w;++x){auto c=g.cells[y*g.w+x];map->setCost(x,y,c==100?254:c);}
    for(auto & layer:*cm->getLayeredCostmap()->getPlugins())if(auto inf=std::dynamic_pointer_cast<nav2_costmap_2d::InflationLayer>(layer))inf->updateCosts(*map,0,0,g.w,g.h);
  }
  void configure(const J & job,const Motion & m,const Grid & grid){
    std::string key=job.at("primitive_key");if(!std::regex_match(key,std::regex("[a-f0-9]{64}")))throw std::runtime_error("invalid_primitive_key");
    std::string identity=key+job.at("motion").dump();if(identity==active)return;
    std::string file="/mnt/walker-slam/data/navigation_primitives/"+key+".json";
    std::ifstream stream(file);J primitive;stream>>primitive;auto meta=primitive.at("lattice_metadata");
    if(meta.at("motion_model")!="ackermann"||std::abs(number(meta.at("grid_resolution"))-grid.res)>1e-8||number(meta.at("turning_radius"))+1e-8<m.radius)throw std::runtime_error("primitive_profile_mismatch");
    if(planner){planner->deactivate();planner->cleanup();planner.reset();}optimizer.reset();params.reset();
    param("GridBased.motion_model_for_search",std::string("DUBIN"));param("GridBased.minimum_turning_radius",m.radius);param("GridBased.angle_quantization_bins",72);param("GridBased.allow_unknown",false);param("GridBased.allow_reverse_expansion",false);
    param("GridBased.lookup_table_size",5.0);param("GridBased.smooth_path",false);param("GridBased.max_planning_time",1.8);param("GridBased.max_iterations",100000);param("GridBased.tolerance",m.pos_tol);
    param("GridBased.cost_penalty",3.5);param("GridBased.change_penalty",0.35);param("GridBased.non_straight_penalty",1.35);param("GridBased.analytic_expansion_max_cost",150.0);
    planner=std::make_unique<nav2_smac_planner::SmacPlannerHybrid>();planner->configure(parent,"GridBased",global->getTfBuffer(),global);planner->activate();
    param("controller_frequency",10.0);param("FollowPath.model_dt",.1);param("FollowPath.time_steps",30);param("FollowPath.batch_size",256);param("FollowPath.iteration_count",2);
    param("FollowPath.retry_attempt_limit",0);param("FollowPath.motion_model",std::string("Ackermann"));param("FollowPath.vx_min",0.0);param("FollowPath.vx_max",m.v);param("FollowPath.vy_max",0.0);param("FollowPath.wz_max",m.w);
    param("FollowPath.AckermannConstraints.min_turning_r",m.radius);
    param("FollowPath.critics",std::vector<std::string>{"ConstraintCritic","CostCritic","GoalCritic","GoalAngleCritic","PathFollowCritic","PathAlignCritic","PathAngleCritic","PreferForwardCritic"});
    param("FollowPath.CostCritic.consider_footprint",true);
    // At 0.15 m/s the default 20-point alignment threshold is never reached
    // by a short forecast. Activate alignment on nearby path points and bound
    // sampling to the acceleration step, preventing systematic clipping bias.
    param("FollowPath.gamma",.00001);param("FollowPath.vx_std",std::min(m.v*.4,m.a*.1));param("FollowPath.wz_std",std::min({m.w*.5,m.v/m.radius*.5,m.alpha*.1,m.a/m.radius*.1}));
    param("FollowPath.PathAlignCritic.offset_from_furthest",2);param("FollowPath.PathAlignCritic.use_path_orientations",false);
    param("FollowPath.PathAlignCritic.threshold_to_consider",.25);
    param("FollowPath.PathFollowCritic.offset_from_furthest",3);param("FollowPath.PathFollowCritic.threshold_to_consider",.35);
    param("FollowPath.PathAngleCritic.max_angle_to_furthest",.1);param("FollowPath.PathAngleCritic.threshold_to_consider",.25);
    param("FollowPath.GoalCritic.threshold_to_consider",.35);

    params=std::make_unique<mppi::ParametersHandler>(parent);optimizer=std::make_unique<PreviewOptimizer>();optimizer->initialize(parent,"FollowPath",local,params.get());optimizer->boundModel(m);active=identity;
  }
 public:
  Host(){parent=std::make_shared<rclcpp_lifecycle::LifecycleNode>("nav2_preview",NS);global=costmap("global","walker_prior_map");local=costmap("local","walker_prior_map");}
  ~Host(){if(planner){planner->deactivate();planner->cleanup();}optimizer.reset();params.reset();global->on_cleanup(rclcpp_lifecycle::State());local->on_cleanup(rclcpp_lifecycle::State());}
  J run(const J & job){
    Grid g(job.at("grid"));Motion m(job.at("motion"));auto start=pose(job.at("start")),goal=pose(job.at("goal"));
    std::vector<XY> polygon;if(job.at("footprint").size()<3||job.at("footprint").size()>32)throw std::runtime_error("invalid_footprint");
    for(auto p:job.at("footprint")){XY v{number(p[0]),number(p[1])};if(std::hypot(v[0],v[1])>10)throw std::runtime_error("invalid_footprint");polygon.push_back(v);}
    sweep({start},polygon,g,"start");bool isplan=job.at("kind")=="plan";if(!isplan&&job.at("kind")!="local")throw std::runtime_error("invalid_kind");
    load(global,g,polygon);load(local,g,polygon);configure(job,m,g);J result{{"ok",true}};
    if(isplan){sweep({goal},polygon,g,"goal");
      auto comfort_poly=expandPolygon(polygon,.15);
      bool comfort_endpoints=true;
      try{sweep({start},comfort_poly,g,"start");sweep({goal},comfort_poly,g,"goal");}
      catch(const RejectedSweep &){comfort_endpoints=false;}
      auto planWith=[&](const std::vector<XY> & active_poly){
        auto path=planner->createPlan(rosPose(start,"walker_prior_map"),rosPose(goal,"walker_prior_map"));std::vector<Pose> poses;
        for(auto p:path.poses)poses.push_back({p.pose.position.x,p.pose.position.y,tf2::getYaw(p.pose.orientation)});
        if(poses.empty())throw std::runtime_error("no_route");
        // Smac returns grid-centered positions. A curvature-limit route cannot
        // be followed from a parallel, shifted starting pose without reserve
        // steering. Anchor it at the measured start, then recheck the original
        // map and goal tolerance; no map or collision boundary is translated.
        double dx=start[0]-poses.front()[0],dy=start[1]-poses.front()[1];
        for(auto & p:poses){p[0]+=dx;p[1]+=dy;}
        auto end=poses.back();
        if(std::hypot(end[0]-goal[0],end[1]-goal[1])>m.pos_tol||std::abs(angle(end[2]-goal[2]))>m.yaw_tol)throw std::runtime_error("goal_tolerance_unsatisfied");
        // Prefer smooth C1-continuous Dubins arcs; fall back to discrete prefix if tight.
        try{return stitchContinuousPath(start,poses,goal,m,g,active_poly);}
        catch(const std::runtime_error &){return connectMeasuredStart(start,continuousSearchTail(poses,m,g,active_poly),m,g,active_poly);}};
      auto poses=comfort_endpoints?directDubins(start,goal,m,g,comfort_poly):std::vector<Pose>{};
      result["exact_connector"]=!poses.empty();
      if(poses.empty()&&comfort_endpoints){
        // First search with +15 cm comfort clearance so detours stay centered
        // in wide corridors and never hug obstacle corners. Narrow passages
        // automatically fall back to the exact polygon below.
        try{
          load(global,g,comfort_poly);
          poses=planWith(comfort_poly);
          sweep(poses,comfort_poly,g);
          sweep(poses,polygon,g);
        }catch(const std::runtime_error &){
          poses.clear();
          load(global,g,polygon);
        }
      }
      auto retryGuarded=[&](){
        // Raster footprint tests can admit a corner clip between states.
        // Retry once with a one-cell search guard, then check the unchanged
        // original grid and full swept polygon. Never relax the final check.
        Grid guarded=g;
        for(unsigned y=0;y<g.h;++y)for(unsigned x=0;x<g.w;++x)if(g.cells[y*g.w+x]==100)
          for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){int xx=int(x)+dx,yy=int(y)+dy;
            if(xx>=0&&yy>=0&&xx<int(g.w)&&yy<int(g.h))guarded.cells[yy*g.w+xx]=100;}
        load(global,guarded,polygon);poses=planWith(polygon);sweep(poses,polygon,g);result["raster_guard_retry"]=true;
      };
      if(poses.empty()){
        try{
          try{poses=planWith(polygon);sweep(poses,polygon,g);}
          catch(const RejectedSweep &){retryGuarded();}
          catch(const RetryablePlanError &){retryGuarded();}
        }catch(const std::runtime_error &){
          poses=directDubins(start,goal,m,g,polygon);
          if(poses.empty())throw;
          result["exact_connector"]=true;
        }
      }
      result["path"]=poses;
    }else{
      nav_msgs::msg::Path path;path.header.frame_id="walker_prior_map";
      if(job.at("path").size()<2||job.at("path").size()>20000)throw std::runtime_error("invalid_reference_path");
      std::vector<Pose> reference;
      for(auto p:job.at("path")){auto s=pose(p);reference.push_back(s);path.poses.push_back(rosPose(s,"walker_prior_map"));}
      // Anticipate a blocked reference before the short MPPI horizon reaches it.
      // This requests a wider global detour; it does not invalidate a collision-
      // checked short forecast or change the user's final goal.
      result["reference_blocked"]=false;
      try{sweep(reference,polygon,g,"reference");}
      catch(const RejectedSweep &){result["reference_blocked"]=true;}
      geometry_msgs::msg::Twist speed;speed.linear.x=number(job.at("velocity")[0]);speed.angular.z=number(job.at("velocity")[1]);
      GoalChecker checker;checker.p=m.pos_tol;checker.y=m.yaw_tol;auto prediction=optimizer->compute(rosPose(start,"walker_prior_map"),speed,path,checker,m,goal);sweep(prediction.first,polygon,g);
      result["trajectory"]=prediction.first;result["controls"]=prediction.second;
    }
    J pubs=J::array(),subs=J::array();
    for(auto node:std::vector<rclcpp_lifecycle::LifecycleNode::SharedPtr>{parent,global,local}){
      for(auto item:node->get_node_graph_interface()->get_publisher_names_and_types_by_node(node->get_name(),node->get_namespace()))pubs.push_back(item.first);
      for(auto item:node->get_node_graph_interface()->get_subscriber_names_and_types_by_node(node->get_name(),node->get_namespace()))subs.push_back(item.first);}
    result["publisher_topics"]=pubs;result["subscriber_topics"]=subs;return result;
  }
};
int main(int argc,char ** argv){
  rclcpp::init(argc,argv);int code=0;
  try{Host host;std::string line;
    while(std::getline(std::cin,line)){
      auto began=Clock::now();J response,job;
      try{if(line.size()>2*1024*1024)throw std::runtime_error("job_too_large");job=J::parse(line);response=host.run(job);}
      catch(const RejectedSweep & e){response={{"ok",false},{"reason",e.what()},{"diagnostic",e.detail}};}
      catch(const std::exception & e){response={{"ok",false},{"reason",e.what()}};}
      response["id"]=job.value("id",std::string());response["execution_available"]=false;
      response["elapsed_ms"]=std::chrono::duration<double,std::milli>(Clock::now()-began).count();
      std::cout<<"WALKER_NAV2_JSON="<<response.dump()<<std::endl;
    }
  }catch(const std::exception & e){std::cerr<<e.what()<<std::endl;code=1;}rclcpp::shutdown();return code;
}
