#pragma once
#include "nav2_forward_mppi.hpp"
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/DubinsStateSpace.h>

namespace walker_mppi {
static std::vector<Pose> directDubins(const Pose & start,const Pose & goal,const Motion & m,const Grid & g,const std::vector<XY> & polygon,double max_length=1e100) {
  auto space=std::make_shared<ompl::base::DubinsStateSpace>(m.radius,false);
  ompl::base::ScopedState<ompl::base::SE2StateSpace> from(space),to(space),sample(space);
  from->setXY(start[0],start[1]);from->setYaw(start[2]);to->setXY(goal[0],goal[1]);to->setYaw(goal[2]);
  double length=space->distance(from.get(),to.get());
  if(!std::isfinite(length)||length>max_length||length/(g.res/2)>19999)return {};
  size_t steps=std::max(size_t(1),size_t(std::ceil(length/(g.res/2))));
  std::vector<Pose> out;out.reserve(steps+1);
  for(size_t i=0;i<=steps;++i){space->interpolate(from.get(),to.get(),double(i)/steps,sample.get());out.push_back({sample->getX(),sample->getY(),angle(sample->getYaw())});}
  try{sweep(out,polygon,g);}catch(const RejectedSweep &){return {};}
  return out;
}
}
