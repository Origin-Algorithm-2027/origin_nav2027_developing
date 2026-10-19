#pragma once
#include <cstdint>
#include <map>
#include <utility>

namespace livox_ros {
class DeviceClockMapper {
public:
  uint64_t ToHostTime(uint32_t handle, uint64_t device_ns, uint64_t host_ns) {
    const auto origin = origins_.emplace(handle, std::make_pair(device_ns, host_ns)).first->second;
    return device_ns >= origin.first
      ? origin.second + (device_ns - origin.first)
      : origin.second - (origin.first - device_ns);
  }
private:
  std::map<uint32_t, std::pair<uint64_t, uint64_t>> origins_;
};
}
