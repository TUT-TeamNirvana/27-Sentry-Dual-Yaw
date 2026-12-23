#pragma once

#include <libusb-1.0/libusb.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace sp_camera {

inline std::string usb_port_chain(libusb_device * dev) {
  uint8_t ports[8]{};
  const int depth = libusb_get_port_numbers(dev, ports, 8);
  if (depth <= 0) return {};
  std::string chain;
  for (int i = 0; i < depth; ++i) {
    if (i > 0) chain += '.';
    chain += std::to_string(ports[i]);
  }
  return chain;
}

inline std::string usb_sysfs_dir(libusb_device * dev) {
  const auto chain = usb_port_chain(dev);
  if (chain.empty()) return {};
  return "/sys/bus/usb/devices/" + std::to_string(libusb_get_bus_number(dev)) + "-" + chain;
}

inline bool matches_usb_port(libusb_device * dev, const std::string & requested) {
  const auto chain = usb_port_chain(dev);
  if (chain.empty()) return false;
  const std::string bus = std::to_string(libusb_get_bus_number(dev));
  if (requested == bus + "-" + chain) return true;
  std::error_code ec;
  const auto canonical_bus = std::filesystem::canonical("/sys/bus/usb/devices/usb" + bus, ec);
  if (!ec) {
    const auto controller = canonical_bus.parent_path().filename().string();
    if (!controller.empty() && requested == controller + "-" + chain) return true;
  }
  return false;
}

inline bool matches_usb_serial(libusb_device * dev, const std::string & requested_serial) {
  if (requested_serial.empty()) return false;
  const auto dir = usb_sysfs_dir(dev);
  if (dir.empty()) return false;
  std::ifstream ifs(dir + "/serial");
  if (!ifs.is_open()) return false;
  std::string serial;
  std::getline(ifs, serial);
  while (!serial.empty() &&
         (serial.back() == '\r' || serial.back() == '\n' || serial.back() == ' ')) {
    serial.pop_back();
  }
  return !serial.empty() && serial == requested_serial;
}

inline bool matches_usb_target(
  libusb_device * dev, const std::string & serial, const std::string & usb_port) {
  if (serial.empty() && usb_port.empty()) return false;
  if (!serial.empty() && !matches_usb_serial(dev, serial)) return false;
  if (!usb_port.empty() && !matches_usb_port(dev, usb_port)) return false;
  return true;
}

inline std::string usb_target_label(const std::string & serial, const std::string & usb_port) {
  if (!serial.empty() && !usb_port.empty()) return serial + "@" + usb_port;
  return !serial.empty() ? serial : usb_port;
}

}  // namespace sp_camera
