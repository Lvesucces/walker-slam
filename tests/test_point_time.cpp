#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>
#if __has_include("walker_pointcloud.hpp")
#include "walker_pointcloud.hpp"
struct Field {std::string name; uint32_t offset; uint8_t datatype; uint32_t count=1;};
struct Cloud {
  bool is_bigendian=false; uint32_t point_step=26,width=3,height=1,row_step=78;
  std::vector<Field> fields={{"x",0,7},{"y",4,7},{"z",8,7},{"intensity",12,7},{"tag",16,2},{"line",17,2},{"timestamp",18,8}};
  std::vector<uint8_t> data=std::vector<uint8_t>(78);
};
int main() {
  Cloud c;
  const int64_t base=1793860045870658914LL;
  const double times[]={double(base+100000000),double(base),double(base+50000000)};
  for(int i=0;i<3;++i){float xyz[]={1,2,3,42};std::memcpy(c.data.data()+i*26,xyz,16);c.data[i*26+16]=16;c.data[i*26+17]=2;std::memcpy(c.data.data()+i*26+18,&times[i],8);}
  auto p=walker::decode(c,base,.1);
  assert(p.size()==3 && p[0].time_ms==0);
  assert(std::abs(p[1].time_ms-50.000030)<.0003);
  assert(std::abs(p[2].time_ms-100.000030)<.0003);
  assert(p[0].tag==16 && p[0].line==2 && p[0].intensity==42);
  c.fields.back().datatype=7;
  bool rejected=false;try {walker::decode(c,base,.1);}catch(const std::exception&){rejected=true;}assert(rejected);
  c.fields.back().datatype=8;c.data.resize(77);
  rejected=false;try {walker::decode(c,base,.1);}catch(const std::exception&){rejected=true;}assert(rejected);
  assert(walker::stamp_action(10.0,10.0)==walker::StampAction::Drop);
  assert(walker::stamp_action(10.0,9.9)==walker::StampAction::Drop);
  assert(walker::stamp_action(10.0,8.0)==walker::StampAction::Restart);
  assert(walker::stamp_action(10.0,10.1)==walker::StampAction::Accept);
  assert(walker::stamp_action(10.0,15.0)==walker::StampAction::Restart);
  std::cout<<"point layout, epoch subtraction, sorted real timing, malformed input, clock policy PASS\n";
}
#else
int main(){std::cerr<<"FAIL: real timestamp adapter missing\n";return 1;}
#endif
