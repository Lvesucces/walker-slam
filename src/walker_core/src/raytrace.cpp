#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

// A cell is visited only when the ray spends a positive-length interval in it.
// Thus exact corner touches do not clear cells, but arbitrarily thin crossings do.
extern "C" int walker_trace_free(int8_t* cells,int size,double resolution,double lower,
    double ox,double oy,const double* ends,size_t count) {
  if(!cells || (!ends && count) || size<1 || size>2000 || !(resolution>0) ||
     !std::isfinite(resolution) || !std::isfinite(lower) ||
     !std::isfinite(ox) || !std::isfinite(oy)) return -1;
  for(size_t i=0;i<2*count;i++) if(!std::isfinite(ends[i])) return -1;
  // Decimal grid boundaries otherwise differ by a few ulps after conversion.
  const auto snap=[](double v) {
    const double nearest=std::round(v);
    return std::abs(v-nearest)<=1e-10?nearest:v;
  };
  const double gx=snap((ox-lower)/resolution),gy=snap((oy-lower)/resolution);
  const double inf=std::numeric_limits<double>::infinity();
  for(size_t i=0;i<count;i++) {
    const double dx=snap((ends[2*i]-lower)/resolution)-gx,dy=snap((ends[2*i+1]-lower)/resolution)-gy;
    if(dx==0 && dy==0) continue;
    double enter=0,leave=1;
    bool intersects=true;
    const double starts[2]={gx,gy},directions[2]={dx,dy};
    for(int a=0;a<2;a++) {
      if(directions[a]==0) {
        if(starts[a]<0 || starts[a]>=size) {intersects=false;break;}
      } else {
        const double t0=-starts[a]/directions[a],t1=(size-starts[a])/directions[a];
        enter=std::max(enter,std::min(t0,t1));
        leave=std::min(leave,std::max(t0,t1));
      }
    }
    if(!intersects || !(enter<leave)) continue;
    const double sx=snap(gx+dx*enter),sy=snap(gy+dy*enter);
    int x=int(std::max(-1.,std::min(double(size),std::floor(sx))));
    int y=int(std::max(-1.,std::min(double(size),std::floor(sy))));
    const int stepx=(dx>0)-(dx<0),stepy=(dy>0)-(dy<0);
    auto next_x=[&](){return dx==0?inf:((dx>0?x+1:x)-gx)/dx;};
    auto next_y=[&](){return dy==0?inf:((dy>0?y+1:y)-gy)/dy;};
    double tx=next_x(),ty=next_y(),t=enter;
    // A clipped segment crosses at most 2*size boundaries, plus entry rounding.
    for(int step=0;step<2*size+4 && t<leave;step++) {
      const double next=std::min(leave,std::min(tx,ty));
      if(next>t && x>=0 && y>=0 && x<size && y<size) {
        auto& value=cells[size_t(y)*size+x];
        if(value==100) break;
        value=0;
      }
      if(next>=leave) break;
      // Treat numerically equal crossings as one corner (sub-nanometre scale).
      const bool corner=std::isfinite(tx)&&std::isfinite(ty)&&std::abs(tx-ty)<=1e-12;
      const bool cross_x=corner||tx<=ty,cross_y=corner||ty<=tx;
      if(cross_x){x+=stepx;tx=next_x();}
      if(cross_y){y+=stepy;ty=next_y();}
      t=next;
    }
  }
  return 0;
}
