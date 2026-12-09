#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_mppi_controller/optimizer.hpp>
#include <nav2_mppi_controller/tools/utils.hpp>
#include <nlohmann/json.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace walker_mppi {
using J = nlohmann::json;
using Pose = std::array<double, 3>;
using XY = std::array<double, 2>;
static double angle(double a) {return std::atan2(std::sin(a), std::cos(a));}
static double number(const J & j) {
  if (!j.is_number() || !std::isfinite(j.get<double>())) throw std::runtime_error("nonfinite_number");
  return j.get<double>();
}
static std::vector<unsigned char> decode(const std::string & s) {
  static const std::string chars="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::vector<unsigned char> out; unsigned value=0;int bits=-8;bool ended=false;
  for (char c:s) {if(c=='='){ended=true;continue;}size_t n=chars.find(c);
    if(ended || n==std::string::npos)throw std::runtime_error("invalid_base64");
    value=(value<<6)|n;bits+=6;if(bits>=0){out.push_back((value>>bits)&255);bits-=8;}}
  return out;
}
struct Grid {
  unsigned w,h;double res,ox,oy;std::vector<unsigned char> cells;
  Grid(nav2_costmap_2d::Costmap2D & cm, const std::vector<unsigned char> & costs)
  : w(cm.getSizeInCellsX()), h(cm.getSizeInCellsY()), res(cm.getResolution()),
    ox(cm.getOriginX()), oy(cm.getOriginY()), cells(w*h) {
    if (costs.size()!=cells.size()) throw std::runtime_error("unapplied_collision_grid");
    for(size_t i=0;i<cells.size();++i) cells[i]=costs[i]==255 ? 255 : costs[i]==254 ? 100 : 0;
  }
  explicit Grid(const J & j) {
    int wi=j.at("width"),hi=j.at("height");res=number(j.at("resolution"));
    if(wi<1||hi<1||wi>800||hi>800||res<.02||res>.5)throw std::runtime_error("invalid_grid");
    w=wi;h=hi;ox=number(j.at("origin")[0]);oy=number(j.at("origin")[1]);cells=decode(j.at("cells_b64"));
    if(cells.size()!=w*h)throw std::runtime_error("invalid_grid_size");
    for(auto c:cells)if(c!=0&&c!=100&&c!=255)throw std::runtime_error("invalid_cell");
  }
};
// Closed polygon/cell SAT includes interior obstacles; costmap edge-only footprint checks do not.
static bool intersects(const std::vector<XY> & p,double x,double y,double r) {
  std::vector<XY> axes{{1,0},{0,1}};
  for(size_t i=0;i<p.size();++i){auto a=p[i],b=p[(i+1)%p.size()];axes.push_back({a[1]-b[1],b[0]-a[0]});}
  for(auto axis:axes){double lo=1e100,hi=-1e100;
    for(auto v:p){double d=v[0]*axis[0]+v[1]*axis[1];lo=std::min(lo,d);hi=std::max(hi,d);}
    double mid=(x+r/2)*axis[0]+(y+r/2)*axis[1],half=r/2*(std::abs(axis[0])+std::abs(axis[1]));
    if(hi<mid-half||lo>mid+half)return false;}
  return true;
}
struct RejectedSweep:std::runtime_error {
  J detail;
  RejectedSweep(const std::string & reason,J value):std::runtime_error(reason),detail(std::move(value)){}
};
struct RetryablePlanError:std::runtime_error {
  using std::runtime_error::runtime_error;
};
static void sweep(const std::vector<Pose> & path,const std::vector<XY> & polygon,const Grid & g,const std::string & stage="sweep") {
  if(path.empty()||path.size()>20000)throw std::runtime_error("invalid_path");
  double radius=0;for(auto p:polygon)radius=std::max(radius,std::hypot(p[0],p[1]));
  size_t budget=0;
  auto test=[&](Pose s){std::vector<XY> poly;double minx=1e100,maxx=-1e100,miny=1e100,maxy=-1e100;
    for(auto p:polygon){XY v{s[0]+std::cos(s[2])*p[0]-std::sin(s[2])*p[1],s[1]+std::sin(s[2])*p[0]+std::cos(s[2])*p[1]};
      poly.push_back(v);minx=std::min(minx,v[0]);maxx=std::max(maxx,v[0]);miny=std::min(miny,v[1]);maxy=std::max(maxy,v[1]);}
    J detail{{"stage",stage},{"pose",s},{"polygon",poly},{"resolution",g.res},{"cells",J::array()},{"cell_count",0},{"truncated",false}};
    if(minx<g.ox||miny<g.oy||maxx>=g.ox+g.w*g.res||maxy>=g.oy+g.h*g.res){detail["kind"]="outside_map";throw RejectedSweep("outside_map",detail);}
    size_t hits=0;bool occupied=false,unknown=false;
    for(int y=std::floor((miny-g.oy)/g.res);y<=std::floor((maxy-g.oy)/g.res);++y)
      for(int x=std::floor((minx-g.ox)/g.res);x<=std::floor((maxx-g.ox)/g.res);++x){
        if(++budget>2000000)throw std::runtime_error("sweep_budget_exceeded");
        auto value=g.cells[y*g.w+x];
        if(value!=0&&intersects(poly,g.ox+x*g.res,g.oy+y*g.res,g.res)){
          ++hits;occupied|=value==100;unknown|=value==255;
          if(detail["cells"].size()<128)detail["cells"].push_back({{"index",{x,y}},{"center",{g.ox+(x+.5)*g.res,g.oy+(y+.5)*g.res}},{"value",value}});
        }}
    if(hits){detail["cell_count"]=hits;detail["truncated"]=hits>128;detail["kind"]=occupied&&unknown?"mixed":occupied?"occupied":"unknown";throw RejectedSweep("collision_or_unknown",detail);}};
  test(path.front());
  for(size_t i=1;i<path.size();++i){auto a=path[i-1],b=path[i];double d=std::hypot(b[0]-a[0],b[1]-a[1]),yaw=angle(b[2]-a[2]);
    int steps=std::max(1,int(std::ceil((d+radius*std::abs(yaw))/(g.res/2))));
    if(steps>10000)throw std::runtime_error("sweep_budget_exceeded");
    for(int k=1;k<=steps;++k){double f=double(k)/steps;test({a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]),a[2]+f*yaw});}}
}
struct Motion {
  double radius,v,w,a,alpha,pos_tol,yaw_tol;
  bool allow_in_place{false};
  explicit Motion(const J & j):radius(number(j.at("min_turning_radius"))),v(number(j.at("max_speed"))),w(number(j.at("max_yaw_rate"))),a(number(j.at("max_acceleration"))),alpha(number(j.at("max_yaw_acceleration"))),pos_tol(number(j.at("goal_position_tolerance"))),yaw_tol(number(j.at("goal_yaw_tolerance"))) {
    for(double n:{radius,v,w,a,alpha,pos_tol,yaw_tol})if(n<=0||n>20)throw std::runtime_error("invalid_motion");
    if(j.contains("model")&&j.at("model").is_string())allow_in_place=(j.at("model").get<std::string>()=="diff_drive");
    else if(j.contains("allow_in_place")&&j.at("allow_in_place").is_boolean())allow_in_place=j.at("allow_in_place").get<bool>();
  }
};
// Outward Minkowski offset of a convex polygon for preferred obstacle clearance.
// Used only to prefer centered, comfortable detours; narrow passages fall back
// to the exact polygon and every output still passes sweep(poses, polygon, g).
static std::vector<XY> expandPolygon(const std::vector<XY> & poly,double extra){
  if(poly.size()<3||extra<=0.)return poly;
  double area=0.;
  for(size_t i=0;i<poly.size();++i){const auto & a=poly[i],& b=poly[(i+1)%poly.size()];area+=a[0]*b[1]-a[1]*b[0];}
  std::vector<XY> pts=poly;
  if(area<0.)std::reverse(pts.begin(),pts.end());
  std::vector<std::pair<XY,XY>> lines;
  lines.reserve(pts.size());
  for(size_t i=0;i<pts.size();++i){
    const auto & a=pts[i],& b=pts[(i+1)%pts.size()];
    double dx=b[0]-a[0],dy=b[1]-a[1],len=std::hypot(dx,dy);
    if(len<1e-9)return poly;
    lines.push_back({{a[0]+extra*dy/len,a[1]-extra*dx/len},{dx,dy}});
  }
  std::vector<XY> out;
  out.reserve(pts.size());
  for(size_t i=0;i<lines.size();++i){
    const auto & [p,d]=lines[i];
    const auto & [q,e]=lines[(i+lines.size()-1)%lines.size()];
    double cross=d[0]*e[1]-d[1]*e[0];
    if(std::abs(cross)<1e-9)return poly;
    double t=((q[0]-p[0])*e[1]-(q[1]-p[1])*e[0])/cross;
    out.push_back({p[0]+t*d[0],p[1]+t*d[1]});
  }
  return out;
}
// Humble's MPPI model bounds the final control sequence but predicts noisy
// samples without acceleration/curvature limits. Score feasible samples too.
class BoundedMotionModel:public mppi::MotionModel {
  Motion motion;double dt,v0=0,w0=0;
  std::pair<double,double> bound(double requested_v,double requested_w,double v,double w) const {
    if(motion.allow_in_place){
      // Forward-only DiffDrive: allow crisp braking (1.0 m/s^2) into goal circle and
      // independent in-place rotation (vx=0, |wz|<=w) while keeping acceleration smooth.
      const double decel=std::max(motion.a,1.0);
      double next_v=std::clamp(requested_v,std::max(0.,v-decel*dt),std::min(motion.v,v+motion.a*dt));
      double next_w=std::clamp(requested_w,std::max(-motion.w,w-motion.alpha*dt),std::min(motion.w,w+motion.alpha*dt));
      return {next_v,next_w};
    }
    double lower=std::max({0.,v-motion.a*dt,(std::abs(w)-motion.alpha*dt)*motion.radius});
    v=std::clamp(requested_v,lower,std::min(motion.v,v+motion.a*dt));
    double lo=std::max({-motion.w,-v/motion.radius,w-motion.alpha*dt});
    double hi=std::min({motion.w,v/motion.radius,w+motion.alpha*dt});
    return {v,std::clamp(requested_w,lo,hi)};
  }
 public:
  BoundedMotionModel(const Motion & m,double step):motion(m),dt(step){}
  bool isHolonomic() override {return false;}
  void limits(const Motion & active){motion=active;}
  void measured(const geometry_msgs::msg::Twist & speed){v0=speed.linear.x;w0=speed.angular.z;}
  std::pair<double,double> feasible(double v,double w,double previous_v,double previous_w) const {return bound(v,w,previous_v,previous_w);}
  void predict(mppi::models::State & state) override {
    for(size_t k=0;k<state.cvx.shape()[0];++k){double v=state.speed.linear.x,w=state.speed.angular.z;
      for(size_t i=0;i<state.cvx.shape()[1];++i){auto next=bound(state.cvx(k,i),state.cwz(k,i),v,w);v=next.first;w=next.second;
        state.cvx(k,i)=state.vx(k,i)=v;state.cwz(k,i)=state.wz(k,i)=w;}}
  }
  void applyConstraints(mppi::models::ControlSequence & sequence) override {
    double v=v0,w=w0;
    for(size_t i=0;i<sequence.vx.size();++i){auto next=bound(sequence.vx(i),sequence.wz(i),v,w);v=next.first;w=next.second;
      sequence.vx(i)=v;sequence.vy(i)=0;sequence.wz(i)=w;}
  }
};
class PreviewOptimizer:public mppi::Optimizer {
  std::shared_ptr<BoundedMotionModel> bounded;
  void guide(const geometry_msgs::msg::PoseStamped & start,const geometry_msgs::msg::Twist & speed,const nav_msgs::msg::Path & path,const Motion & m,const Pose & goal){
    Pose p{start.pose.position.x,start.pose.position.y,tf2::getYaw(start.pose.orientation)};double v=speed.linear.x,w=speed.angular.z,dt=settings_.model_dt;
    size_t nearest=0;
    for(size_t step=0;step<control_sequence_.vx.size();++step){
      double best=1e100;
      for(size_t i=nearest;i<path.poses.size();++i){const auto & q=path.poses[i].pose.position;double d=std::hypot(q.x-p[0],q.y-p[1]);if(d<best){best=d;nearest=i;}}
      size_t target=nearest;double along=0.;
      while(target+1<path.poses.size()&&along<.55){const auto & a=path.poses[target].pose.position;const auto & b=path.poses[target+1].pose.position;along+=std::hypot(b.x-a.x,b.y-a.y);++target;}
      const auto & q=path.poses[target].pose.position;double dx=q.x-p[0],dy=q.y-p[1],distance=std::hypot(dx,dy);
      double dist_to_end=std::hypot(goal[0]-p[0],goal[1]-p[1]);
      if(m.allow_in_place&&dist_to_end<=m.pos_tol){
        double yaw_err=angle(goal[2]-p[2]);
        double wanted_w=std::abs(yaw_err)<=m.yaw_tol*0.4?0.:std::clamp(1.6*yaw_err,-m.w,m.w);
        auto next=bounded->feasible(0.,wanted_w,v,w);v=next.first;w=next.second;
      }else{
        double target_heading=distance>0.08?std::atan2(dy,dx):tf2::getYaw(path.poses[nearest].pose.orientation);
        double align_err=angle(target_heading-p[2]);
        if(m.allow_in_place&&std::abs(align_err)>0.70){
          double wanted_w=std::clamp(1.6*align_err,-m.w,m.w);
          auto next=bounded->feasible(0.,wanted_w,v,w);v=next.first;w=next.second;
        }else{
          double pp_curv=distance>1e-5?2*(-std::sin(p[2])*dx+std::cos(p[2])*dy)/(distance*distance):0.;
          double heading_err=angle(tf2::getYaw(path.poses[nearest].pose.orientation)-p[2]);
          double curvature=pp_curv+0.6*heading_err;
          double cruise_v=(std::abs(curvature)>.55&&m.v>.20)?.20:m.v;
          double wanted_v=dist_to_end>m.pos_tol?cruise_v:0.;
          double wanted_w=std::clamp(wanted_v*curvature,-m.w,m.w);
          auto next=bounded->feasible(wanted_v,wanted_w,v,w);v=next.first;w=next.second;
        }
      }
      control_sequence_.vx(step)=v;control_sequence_.vy(step)=0;control_sequence_.wz(step)=w;
      p[0]+=v*dt*std::cos(p[2]+w*dt/2);p[1]+=v*dt*std::sin(p[2]+w*dt/2);p[2]=angle(p[2]+w*dt);
    }
  }
 public:
  void boundModel(const Motion & motion){bounded=std::make_shared<BoundedMotionModel>(motion,settings_.model_dt);motion_model_=bounded;}
  std::pair<std::vector<Pose>,J> compute(const geometry_msgs::msg::PoseStamped & start,const geometry_msgs::msg::Twist & speed,const nav_msgs::msg::Path & path,nav2_core::GoalChecker & checker,const Motion & m,const Pose & goal, bool check_terminal_yaw=false) {
    if(speed.linear.x<0||speed.linear.x>m.v||std::abs(speed.angular.z)>m.w||(!m.allow_in_place&&std::abs(speed.angular.z)>speed.linear.x/m.radius+1e-5))throw std::runtime_error("observed_motion_outside_model");
    // A feasible path-following seed avoids the stationary local minimum of
    // forward-only, low-speed sampling. MPPI still scores nearby controls on
    // the live costmap; the full output sweep is checked independently.
    bounded->limits(m);bounded->measured(speed);prepare(start,speed,path,&checker);guide(start,speed,path,m,goal);
    do{optimize();}while(fallback(critics_data_.fail_flag));
    mppi::utils::savitskyGolayFilter(control_sequence_,control_history_,settings_);
    bounded->applyConstraints(control_sequence_);
    Pose p{start.pose.position.x,start.pose.position.y,tf2::getYaw(start.pose.orientation)};
    std::vector<Pose> out{p};J controls=J::array();double dt=settings_.model_dt;
    // Anchor the forecast at goal arrival: real execution stops immediately
    // upon entering pos_tol, so never project a phantom coast past the goal
    // into a wall or unknown space behind the goal.
    for(size_t i=0;i<control_sequence_.vx.size();++i){double v=control_sequence_.vx(i),w=control_sequence_.wz(i);
      controls.push_back({v,w});p[0]+=v*dt*std::cos(p[2]+w*dt/2);p[1]+=v*dt*std::sin(p[2]+w*dt/2);p[2]=angle(p[2]+w*dt);out.push_back(p);
      if(std::hypot(p[0]-goal[0],p[1]-goal[1])<=m.pos_tol &&
         (!check_terminal_yaw || std::abs(angle(p[2]-goal[2]))<=m.yaw_tol))break;}
    if(settings_.shift_control_sequence)shiftControlSequence();
    return {out,controls};
  }
};
}
