#include <cassert>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>
#include "walker_compact.hpp"
int main() {
  const std::vector<walker::FieldSpan> spans={{0,4},{4,4},{8,4},{32,4},{16,4},{20,4},{24,4},{36,4}};
  const uint32_t values[2][8]={{0x3f800000,0xc0200000,0,0x42c80000,0x41000000,0x40000000,0x3e800000,0x42c60000},
                             {0x80000000,0x7fc00001,0x00000001,0x3f000000,0x40800000,0x40400000,0x3fc00000,0x42c70000}};
  std::vector<uint8_t> data(96,0xa5);
  for(size_t p=0;p<2;p++)for(size_t f=0;f<8;f++)std::memcpy(data.data()+48*p+spans[f].offset,&values[p][f],4);
  auto packed=walker::compact_records(data,2,48,spans);
  assert(packed.size()==64);
  assert(std::memcmp(packed.data(),values,sizeof(values))==0); // Every field, including NaN bits and metadata.
  assert(data[12]==0xa5 && data.size()==96); // Input remains intact.
  assert(walker::compact_records({},0,48,spans).empty());
  bool rejected=false;try{walker::compact_records(data,3,48,spans);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  rejected=false;try{walker::compact_records(data,2,48,{{47,4}});}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  rejected=false;try{walker::compact_records(data,std::numeric_limits<size_t>::max(),48,spans);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  std::cout<<"compact point records: all field bits and bounds PASS\n";
}
