#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace walker {
struct Point {float x,y,z,intensity; uint8_t tag,line; float time_ms;};
enum class StampAction {Accept, Drop, Restart};
inline StampAction stamp_action(double previous, double current) {
  if(previous>0 && (current < previous-.5 || current>previous+1.0)) return StampAction::Restart;
  return current <= previous ? StampAction::Drop : StampAction::Accept;
}
template<class Cloud> std::vector<Point> decode(const Cloud& m, int64_t header_ns, double blind) {
  if(m.is_bigendian || m.point_step!=26 || m.width>200000 || m.height>128 ||
     uint64_t(m.width)*m.height>200000 || uint64_t(m.row_step)<uint64_t(m.width)*26 ||
     m.data.size()<uint64_t(m.row_step)*m.height) throw std::runtime_error("invalid packed Livox layout/size/endian");
  const char* names[]={"x","y","z","intensity","tag","line","timestamp"};
  const unsigned offsets[]={0,4,8,12,16,17,18},types[]={7,7,7,7,2,2,8};
  for(unsigned i=0;i<7;++i) {
    unsigned found=0;
    for(const auto& f:m.fields) if(f.name==names[i]) {++found;if(f.offset!=offsets[i]||f.datatype!=types[i]||f.count!=1) throw std::runtime_error("invalid field "+f.name);}
    if(found!=1) throw std::runtime_error("missing/duplicate field");
  }
  std::vector<Point> out;out.reserve(uint64_t(m.width)*m.height);
  for(unsigned row=0;row<m.height;++row) for(unsigned col=0;col<m.width;++col) {
    const auto* data=m.data.data()+uint64_t(row)*m.row_step+col*26;
    Point p;std::memcpy(&p.x,data,4);std::memcpy(&p.y,data+4,4);std::memcpy(&p.z,data+8,4);std::memcpy(&p.intensity,data+12,4);
    p.tag=data[16];p.line=data[17];double absolute;std::memcpy(&absolute,data+18,8);
    if(!std::isfinite(absolute) || absolute<1e17 || absolute>9e18) throw std::runtime_error("timestamp is not absolute nanoseconds");
    // Round the already quantized FLOAT64 epoch before subtracting the integer ROS stamp.
    // This avoids introducing a second large-epoch floating-point subtraction error.
    const int64_t relative=static_cast<int64_t>(absolute)-header_ns;
    if(relative < -512 || relative>200000000) throw std::runtime_error("point time outside scan window");
    p.time_ms=static_cast<float>(std::max<int64_t>(0,relative)*1e-6);
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||!std::isfinite(p.intensity)) continue;
    if(p.x*p.x+p.y*p.y+p.z*p.z < blind*blind) continue;
    // Keep tag/line; do not invent an angle-derived time or discard every Nth point.
    out.push_back(p);
  }
  std::stable_sort(out.begin(),out.end(),[](const Point& a,const Point& b){return a.time_ms<b.time_ms;});
  return out;
}
}
