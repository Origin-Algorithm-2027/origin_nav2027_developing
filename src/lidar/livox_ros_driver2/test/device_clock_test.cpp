#include "comm/device_clock.h"
#include <iostream>
#include <stdexcept>

void require(bool valid, const char* message) {
  if (!valid) throw std::runtime_error(message);
}

int main() {
  livox_ros::DeviceClockMapper clock;
  const uint64_t device = 1000000000;
  const uint64_t host = 1792200000000000000;
  require(clock.ToHostTime(173, device, host) == host, "initial host alignment");
  require(clock.ToHostTime(173, device+5000000, host+200000000) == host+5000000,
    "callback scheduling changed sample interval");
  require(clock.ToHostTime(173, device+10000000, host-100000000) == host+10000000,
    "host clock step changed sample interval");
  require(clock.ToHostTime(173, device+7000000, host+300000000) == host+7000000,
    "reordered packet lost sensor timestamp");
  require(clock.ToHostTime(160, device+20000000, host+25000000) == host+25000000,
    "independent device origin");
  require(clock.ToHostTime(173, device+15000000, host+500000000) == host+15000000,
    "LiDAR and IMU lost shared device origin");
  require(clock.ToHostTime(173, device+70000000, host+600000000) == host+70000000,
    "real sensor gap was hidden");
  require(clock.ToHostTime(173, device-1000000, host+700000000) == host-1000000,
    "device clock reset was hidden");
  std::cout << "PASS scheduling jitter, host clock changes, device isolation, shared sensor clock, gaps and resets\n";
}
