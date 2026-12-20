// SPDX-License-Identifier: GPL-2.0-only
#include "device_scan.h"

#include <libusb.h>
#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>

#include "mt_chip.h"
#include "receiver.h"

namespace studio {

namespace fs = std::filesystem;

namespace {
std::string read_line(const fs::path &p) {
  std::ifstream f(p);
  std::string s;
  std::getline(f, s);
  return s;
}
} // namespace

std::vector<DeviceInfo> scan_devices() {
  std::vector<DeviceInfo> out;
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) != 0)
    return out;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (ssize_t i = 0; i < n; i++) {
    libusb_device_descriptor d{};
    if (libusb_get_device_descriptor(list[i], &d) != 0)
      continue;
    // An OEM-branded dongle (wifi-sdr's kUsbAliases, e.g. the T3U Plus 2357:0138) lists as its Realtek pid
    const uint16_t pid = wsdr::realtek_pid(d.idVendor, d.idProduct);
    if (pid != wsdr::kPid8812bu && !wsdr::jaguar3_pid(pid))
      continue;
    DeviceInfo info;
    info.pid = pid;
    // Jaguar3 (8812CU, 8812EU): USB 2, 5 MS/s continuous, 40 MS/s gapped, the 8822C code throughout
    const bool cu = wsdr::jaguar3_pid(pid);
    const bool eu = pid == wsdr::kPid8812eu;
    info.model = eu ? "RTL8812EU" : cu ? "RTL8812CU" : "RTL8812BU";
    info.chip = eu ? "RTL8822E" : cu ? "RTL8822C" : "RTL8822B";
    info.five_ghz_only = eu; // measured: at 2.4 GHz it streams the ADC floor (wifi-sdr notes/cu-custom-code.md)
    info.bus = libusb_get_bus_number(list[i]);
    uint8_t ports[8];
    const int np = libusb_get_port_numbers(list[i], ports, sizeof ports);
    for (int k = 0; k < np; k++)
      info.port += (k ? "." : "") + std::to_string(ports[k]);
    info.sysfs = std::to_string(info.bus) + "-" + info.port;
    const fs::path dev = fs::path("/sys/bus/usb/devices") / info.sysfs;
    info.speed_mbps = std::atoi(read_line(dev / "speed").c_str());
    info.devnum = std::atoi(read_line(dev / "devnum").c_str());
    std::error_code ec;
    // /sys/bus/usb/devices/6-1 -> .../0000:67:00.3/usb6/6-1: the PCI device above the root hub.
    for (fs::path p = fs::canonical(dev, ec); !ec && p.has_parent_path() && p != p.root_path();
         p = p.parent_path()) {
      const std::string name = p.filename().string();
      if (name.size() == 12 && name[4] == ':' && name[7] == ':' && name[10] == '.') {
        info.controller = name;
        break;
      }
    }
    const fs::path drv = dev / (info.sysfs + ":1.0") / "driver";
    if (fs::exists(drv, ec))
      info.driver = fs::read_symlink(drv, ec).filename().string();
    char node[64];
    std::snprintf(node, sizeof node, "/dev/bus/usb/%03d/%03d", info.bus, libusb_get_device_address(list[i]));
    info.can_open = access(node, R_OK | W_OK) == 0;
    info.max_msps = !cu && info.speed_mbps >= 5000 ? 40 : 5;
    // gapped spans wider than the link carries: up to 40 MS/s on the 8812CU / 8812EU, 80 MS/s on an 8812BU on
    // either link (wifi-sdr evidence/gapped-80msps.txt)
    info.gapped_msps = cu ? 40 : 80;
    out.push_back(info);
  }
  if (list)
    libusb_free_device_list(list, 1);
  libusb_exit(ctx);
  // A MediaTek card (MT7922, MT7921) in SDR mode: the mt-wifi-sdr module's device node is there only while the card is
  // switched to it (its tools/sdr-up.sh, which takes the host's Wi-Fi and Bluetooth); studio never switches it.
  if (const uint16_t pid = wsdr::mt_card_pid()) {
    DeviceInfo info;
    info.pid = pid;
    info.model = info.chip = wsdr::mt_chip(pid).name;
    info.port = "pci"; // (one card: its claim key "0-pci")
    info.driver = "mt7921_sdr";
    info.can_open = access(wsdr::kMt7922Dev, R_OK) == 0;
    info.max_msps = 80;   // 40 MS/s both chains, 80 MS/s chain 0 (wifi-sdr src/receiver_mt7922.cpp)
    info.min_msps = 40;   // nothing slower
    info.gapped_msps = pid == wsdr::kPidMt7922 ? 160 : 0; // chain 0; PCIe carries a little over half of it
    out.push_back(info);
  }
  return out;
}

} // namespace studio
