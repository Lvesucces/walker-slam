#pragma once
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>
namespace walker {
struct FieldSpan { size_t offset; size_t size; };
// Copy only declared field bytes. No conversion, point selection or float rounding.
inline std::vector<uint8_t> compact_records(const std::vector<uint8_t>& input,
    size_t count,size_t stride,const std::vector<FieldSpan>& fields) {
  if(!stride || fields.empty() || count>std::numeric_limits<size_t>::max()/stride ||
     count*stride!=input.size()) throw std::invalid_argument("invalid point record extent");
  size_t packed_stride=0;
  for(const auto& f:fields) {
    if(!f.size || f.offset>stride || f.size>stride-f.offset ||
       f.size>std::numeric_limits<size_t>::max()-packed_stride)
      throw std::invalid_argument("point field outside record");
    packed_stride+=f.size;
  }
  if(count>std::numeric_limits<size_t>::max()/packed_stride)
    throw std::invalid_argument("packed point extent overflows");
  std::vector<uint8_t> output(count*packed_stride);
  for(size_t p=0;p<count;p++) {
    size_t offset=0;
    for(const auto& f:fields) {
      std::memcpy(output.data()+p*packed_stride+offset,input.data()+p*stride+f.offset,f.size);
      offset+=f.size;
    }
  }
  return output;
}
}
