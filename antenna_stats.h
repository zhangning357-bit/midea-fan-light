#pragma once
// ==================================================================
// 天线测试用的共享统计状态
// 必须放在头文件里：ESPHome 的两个 lambda(广播回调 / 定时汇总)是两个独立
// 函数，各自写 static 变量互不相通，统计会恒为 0。
// ==================================================================
#include <set>
#include <string>
#include <cstdint>
#include <cmath>

struct AntSlot {
  const char *key;
  int32_t sum;
  uint32_t cnt;
  int16_t mn;
  int16_t mx;
};

// 五颗灯的窗口统计（函数内静态，跨 lambda 共享）
inline AntSlot *ant_slots() {
  static AntSlot s[5] = {
      {"DINING", 0, 0, 0, -999},
      {"LIVING", 0, 0, 0, -999},
      {"CIWO", 0, 0, 0, -999},
      {"ZHUWO", 0, 0, 0, -999},
      {"JINMEN", 0, 0, 0, -999},
  };
  return s;
}

// 本窗口内出现过的所有 BLE 设备（判断干扰密度）
inline std::set<std::string> &ant_seen() {
  static std::set<std::string> s;
  return s;
}

// MAC -> 灯位序号，非目标设备返回 -1
inline int ant_index_for(const std::string &mac) {
  if (mac == "00:00:70:2A:95:31") return 0;  // 餐厅
  if (mac == "00:00:70:31:40:84") return 1;  // 客厅
  if (mac == "00:00:70:22:05:51") return 2;  // 次卧
  if (mac == "00:00:70:29:F4:A2") return 3;  // 主卧
  if (mac == "00:00:70:2C:A3:6C") return 4;  // 进门次卧
  return -1;
}

// 结束一个统计窗口，清零
inline void ant_reset_window() {
  AntSlot *s = ant_slots();
  for (int i = 0; i < 5; i++) {
    s[i].sum = 0;
    s[i].cnt = 0;
    s[i].mn = 0;
    s[i].mx = -999;
  }
  ant_seen().clear();
}
