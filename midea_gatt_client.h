#pragma once

// ==================================================================
// 美的风扇灯 GATT 连接模式客户端 (2026-11-29 反编译美的照明小程序得出)
// 协议见 mp_reverse/GATT_PROTOCOL_FINDINGS.md
//   服务 UUID 前缀 0000AAAA, 写特征=properties.write, 通知特征=properties.notify
//   发送帧: [len-2, (rand4bit<<4)|opcode(0x0B), XOR(values)]
//   XOR 表与广播 build_and_broadcast 完全同源 (MAC 反序派生, 起始索引=rand4bit)
//   载荷 = 官方 generalCmdString: [01,01,channel,...cmd,0填充至idx14/13,校验含channel]
//   加密索引每次随机(与官方一致), 灯端无索引状态机 —— 少 channel 字节是旧版失效根因
// ==================================================================
// 架构 (2026-11-30 最终版): 单 GATTC app + 多连接。
//   已废弃的做法: 每客户端注册独立 gattc_if —— 实测在多 app 下, BTA 的连接/断开
//   事件会串台(两个 app 收到同一 bda 的 CONNECT/DISCONNECT, conn_id 还相同),
//   一条链路掉线两个客户端同时清状态, 表现为"一块板子只能控一个灯"。
//   现在所有灯共用一个 gattc_if, 连接类事件按 bda 认领, 连接内事件按 conn_id 认领;
//   单 app 下 conn_id 由全局 conn_track 槽位分配, 天然唯一。
// ==================================================================
// 双灯修复 (2026-11-30): 一块板子控两个灯时只有一个服务生效。根因两条, 均实测:
//   D1 闸门在 CONNECT_EVT 就释放 -> 两条链路 50ms 内并发做服务发现, 后发起那条
//      的 SEARCH_RES/SEARCH_CMPL 被吞, 卡到 15s 超时。闸门改为 READY 才释放,
//      即"open -> 发现 -> 订阅"整段独占, 两灯串行上线。
//   D2 发现超时后未等 DISCONNECT_EVT 就复位并重开 -> ESP_GATT_ALREADY_OPEN(0x91)
//      -> 该客户端永久连不上。新增 MG_CLOSING 状态, 等链路真正断开后再重试。
//   注: 两个灯都 READY 后各自用 (gattc_if, conn_id) 寻址, 互不干扰;
//      CONFIG_BT_ACL_CONNECTIONS=4, 底层可同时承载两条 ACL。
// ==================================================================

#include "esphome.h"
#include <vector>
#include <functional>
#include <string>
#include <algorithm>
#include <cstring>
#include <cstdio>
#include "esp_gattc_api.h"
#include "esp_gatt_common_api.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_bt.h"
#include "esp_random.h"

#define MG_OPCODE_DEFAULT 0x0B

enum MideaGState : uint8_t {
  MG_IDLE = 0,         // 未连接
  MG_CONNECTING = 1,   // 正在建立连接
  MG_DISCOVERING = 2,  // 服务/特征发现中
  MG_READY = 3,        // 可用 (已订阅通知)
  MG_CLOSING = 4       // 正在关闭链路 (等 DISCONNECT_EVT, 不开新连接)
};

class MideaGattClient;

static std::vector<MideaGattClient *> g_mg_clients;
static int g_mg_next_label = 0;   // 仅作日志标签, 不参与 GATTC 注册

// ---- 单 GATTC app 架构 (2026-11-30 实测确立) ----
// 所有灯共用同一个 gattc_if, 靠 conn_id 区分连接。
// 反例(已实测): 注册多个 GATTC app 时, BTA 的连接/断开事件会在 app 之间串台 ——
//   两个 app 收到同一个 bda 的 CONNECT/DISCONNECT, conn_id 也相同
//   (日志: app1 对 客厅 发 open, 收到的 CONNECT 却是 餐厅 的 bda)。
//   一条链路掉线时两个客户端状态机同时被清零, 结果永远只有一个灯可用。
// 单 app 下 conn_id 由全局 conn_track 槽位分配, 天然唯一, 不再串台。
static const uint8_t MG_APP_ID = 0;
static esp_gatt_if_t g_mg_if = ESP_GATT_IF_NONE;
static bool g_mg_app_registered = false;
static bool g_mg_app_reg_pending = false;
static bool g_mg_cb_registered = false;
static bool g_mg_mtu_set = false;
// 全局串行化: Bluedroid 同一时刻只允许一个 create-connection 在途,
// 两盏灯同时 open 会互相把对方顶掉 (实测 reason=256, 2026-11-30)
static bool g_mg_open_inflight = false;

// 调试用: BDA 转字符串 (定位 conn_id / bda 归属)
static std::string midea_bda_str(const uint8_t *b) {
  char t[20];
  sprintf(t, "%02X:%02X:%02X:%02X:%02X:%02X", b[0], b[1], b[2], b[3], b[4], b[5]);
  return std::string(t);
}

static void midea_gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                      esp_ble_gattc_cb_param_t *param);

class MideaGattClient {
 public:
  MideaGattClient(const std::string &mac_clean, const std::string &tag) : mac_(mac_clean), tag_(tag) {
    // 大端 MAC (用于连接与 bda 比较)
    for (size_t i = 0; i + 1 < mac_clean.size(); i += 2)
      mac_be_.push_back((uint8_t)strtol(mac_clean.substr(i, 2).c_str(), nullptr, 16));
    // XOR 表: 与广播 build_and_broadcast 相同 —— 基于反序 MAC
    // 注意: 成员初始化顺序由类内声明顺序决定, 调用方必须保证 mac_clean_ 先于 gatt_ 构造
    std::vector<uint8_t> mac_le(mac_be_.rbegin(), mac_be_.rend());
    if (mac_le.size() != 6) {
      ESP_LOGE(tag_.c_str(), "MAC 无效: %s", mac_clean.c_str());
      return;
    }
    encode_table_.clear();
    int left = 0, right = 1;
    while (left < 5) {
      encode_table_.push_back((mac_le[left] + mac_le[right]) % 256);
      right++;
      if (right == 6) { left++; right = left + 1; }
    }
    int sum = 0;
    for (auto b : mac_le) sum += b;
    encode_table_.push_back(sum % 256);
    app_id_ = g_mg_next_label++;   // 仅日志标签
    g_mg_clients.push_back(this);
  }

  MideaGState state() const { return state_; }
  bool ready() const { return state_ == MG_READY; }
  uint32_t notify_age_ms() const { return last_notify_ms_ ? millis() - last_notify_ms_ : 0xFFFFFFFF; }
  uint8_t app_id() const { return app_id_; }
  bool has_if(esp_gatt_if_t gif) const { return g_mg_if != 0xFF && g_mg_if == gif; }
  // 按 bda 认领连接事件 (多灯共用同一 gattc_if, 只能靠 bda 区分)
  bool owns_bda(const uint8_t *bda) const {
    return bda != nullptr && mac_be_.size() == 6 && memcmp(bda, mac_be_.data(), 6) == 0;
  }
  // 按 conn_id 认领连接内事件 (发现/通知/写入)
  bool owns_conn(uint16_t cid) const { return conn_id_ != 0xFFFF && conn_id_ == cid; }
  // REG_FOR_NOTIFY 事件不带 conn_id/bda, 只能用"唯一处于发现中的客户端 + handle"认领
  // (闸门保证同一时刻只有一个客户端在发现阶段)
  bool awaiting_notify(uint16_t handle) const {
    return state_ == MG_DISCOVERING && notify_handle_ != 0 && notify_handle_ == handle;
  }
  uint8_t data_mode() const { return data_mode_; }
  uint8_t opcode() const { return opcode_; }
  // 最近一次 notify 状态帧布局: 7=13字节(0x07) 8=11字节(0x08/8153) 0=未知
  uint8_t frame_layout() const { return frame_layout_; }
  void set_data_mode(uint8_t m) { data_mode_ = m; }
  void set_opcode(uint8_t o) { opcode_ = o; }
  // 状态帧回调: (light_byte, fan_byte, speed_raw, bright_raw, temp_raw, timer_min)
  void set_status_cb(std::function<void(int, int, int, int, int, int)> cb) { status_cb_ = cb; }
  void set_want_connected(bool v) { want_conn_ = v; }
  // 显式断开 (给手机小程序让路: 灯只允许一个 GATT 连接)
  void disconnect() {
    want_conn_ = false;
    if (state_ != MG_IDLE && g_mg_if != 0xFF) esp_ble_gattc_close(g_mg_if, conn_id_);
    state_ = MG_IDLE;
  }
  bool want_connected() const { return want_conn_; }

  // 主循环轮询: 延迟注册 GATTC (等 bluedroid 就绪) + 自动连接/重连
  void tick() {
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) return;
    if (!g_mg_cb_registered) {
      esp_err_t err = esp_ble_gattc_register_callback(midea_gattc_event_handler);
      if (err != ESP_OK) { ESP_LOGW(tag_.c_str(), "GATTC cb注册失败 err=%d", err); return; }
      g_mg_cb_registered = true;
    }
    if (!g_mg_mtu_set) {
      esp_ble_gatt_set_local_mtu(120);
      g_mg_mtu_set = true;
    }
    if (!g_mg_app_registered) {
      if (!g_mg_app_reg_pending) {
        g_mg_app_reg_pending = true;
        ESP_LOGI(tag_.c_str(), "GATTC 共享 app%u 注册中", (unsigned)MG_APP_ID);
        esp_err_t err = esp_ble_gattc_app_register(MG_APP_ID);
        if (err != ESP_OK) {
          g_mg_app_reg_pending = false;
          ESP_LOGW(tag_.c_str(), "GATTC app 注册失败 err=%d", err);
        }
      }
      return;
    }
    // 连接/发现阶段超时: 必须先把链路真正关掉 (等 DISCONNECT_EVT) 再重开。
    // 直接复位状态机重开会得到 ESP_GATT_ALREADY_OPEN(0x91) —— 链路其实还在,
    // 从此该客户端永久连不上 (2026-11-30 双灯实测)
    if ((state_ == MG_CONNECTING || state_ == MG_DISCOVERING) && millis() - last_open_ms_ > 15000) {
      ESP_LOGW(tag_.c_str(), "连接阶段超时(状态%d), 关闭链路后重试", (int)state_);
      begin_close();
    }
    // CLOSING 兜底: 等不到 DISCONNECT_EVT 也要强制复位, 否则闸门被永久占死
    if (state_ == MG_CLOSING && millis() - last_open_ms_ > 3000) {
      ESP_LOGW(tag_.c_str(), "关闭超时, 强制复位状态机");
      reset_to_idle();
    }
    // ---- 链路僵死自愈 ----
    // READY 状态下指令已下发, 但 2.5s 内一条 notify 都没有:
    // 此时连接句柄还挂在协议栈里, 写指令有日志却不生效、状态也回不来,
    // 表现为"点开关灯不动 / HA 不更新", 只有断开重连才能恢复。
    // 2026-12-02 进门次卧实测: GATT TX 有记录、RX 全空, 重连后立刻正常;
    // 正常链路实测 1.1s 内必有回传, 故 2.5s 阈值不会误判。
    if (state_ == MG_READY && awaiting_notify_ && millis() - last_tx_ms_ > 2500) {
      ESP_LOGW(tag_.c_str(), "指令发出 %lums 无回传, 判定链路僵死, 断开重连",
               (unsigned long)(millis() - last_tx_ms_));
      awaiting_notify_ = false;
      begin_close();
    }
    // IDLE 且需要连接: 15s 退避重连
    if (state_ == MG_IDLE && want_conn_ && g_mg_if != 0xFF && millis() - last_open_ms_ > reconnect_delay_)
      try_open();
  }

  // 尝试立即连接 (gatt_test 用)
  void wake() {
    if (state_ == MG_IDLE && g_mg_app_registered && g_mg_if != 0xFF) {
      last_open_ms_ = millis();
      try_open();
    }
  }

  // GATT 发送; 返回 false 表示未就绪 (调用方回退广播)
  bool send(const std::vector<uint8_t> &values) {
    if (state_ != MG_READY || write_handle_ == 0) return false;
    uint8_t o = esp_random() & 0x0F;
    return send_idx(values, o);
  }

  // 指定加密索引发送 (官方兜底: 灯端有会话索引状态, 需遍历 0-15)
  bool send_idx(const std::vector<uint8_t> &values, uint8_t idx) {
    if (state_ != MG_READY || write_handle_ == 0) return false;
    std::vector<uint8_t> data;
    if (data_mode_ == 1 || data_mode_ == 2) {
      // 官方 generalCmdString 布局 (逐字节照抄 2026-11-30 逆向):
      //   [ver=01, cmdType=01, channel, ...cmd, 0填充至 idx14(非V2)/idx13(V2), 校验=sum%256]
      //   channel = isV2 ? 0 : (cmd 字节数 > 1 ? 1 : 0)
      //   校验和包含 channel: sum = 1 + 1 + channel + sum(cmd)
      uint8_t channel = (data_mode_ == 2) ? 0x00 : (values.size() > 1 ? 0x01 : 0x00);
      size_t last_idx = (data_mode_ == 2) ? 13 : 14;
      data = {0x01, 0x01, channel};
      data.insert(data.end(), values.begin(), values.end());
      while (data.size() < last_idx + 1) data.push_back(0x00);
      int sum = 1 + 1 + channel;
      for (auto b : values) sum += b;
      data.push_back((uint8_t)(sum % 256));
    } else {
      data = values;  // 裸 values
    }
    uint8_t o = idx & 0x0F;
    std::vector<uint8_t> frame;
    frame.push_back(0);                      // E[0] 占位
    frame.push_back((o << 4) | opcode_);     // E[1] 加密索引+opcode
    size_t ei = o;
    for (auto b : data) {
      frame.push_back(b ^ encode_table_[ei % encode_table_.size()]);
      ei++;
    }
    frame[0] = frame.size() - 2;
    char hb[4];
    std::string hexs;
    for (auto b : frame) { sprintf(hb, "%02X", b); hexs += hb; }
    ESP_LOGI(tag_.c_str(), "GATT TX [%s] mode=%d opcode=0x%02X", hexs.c_str(), data_mode_, opcode_);
    esp_err_t err = esp_ble_gattc_write_char(g_mg_if, conn_id_, write_handle_,
                                             frame.size(), frame.data(),
                                             ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
    if (err != ESP_OK) {
      ESP_LOGW(tag_.c_str(), "write_char err=%d", err);
      return false;
    }
    // 记下"已下发待回传": 若 2.5s 内一条 notify 都没有, 判定链路僵死 (见 tick)
    last_tx_ms_ = millis();
    awaiting_notify_ = true;
    return true;
  }

  // ---------- 事件回调 (GATTC 任务线程, 单 app 架构, 按 bda/conn_id 路由) ----------
  void on_app_reg(esp_gatt_status_t status, esp_gatt_if_t gif) {
    if (status == ESP_GATT_OK) {
      g_mg_if = gif;
      g_mg_app_registered = true;
      g_mg_app_reg_pending = false;
      ESP_LOGI(tag_.c_str(), "GATTC 共享 app 注册成功 gattc_if=%d (标签%d)", (int)gif, app_id_);
    } else {
      g_mg_app_reg_pending = false;   // 下轮 tick 重试
      ESP_LOGW(tag_.c_str(), "GATTC 共享 app 注册失败 status=%d", (int)status);
    }
  }

  void on_connect(uint16_t conn_id, const uint8_t *bda) {
    conn_id_ = conn_id;
    last_open_ms_ = millis();     // 给服务发现阶段重新计时 (超时保护用)
    // 注意: 闸门在这里【不】释放。open 成功不代表可用, 服务发现还没做。
    // 若此刻放行, 第二个客户端会在 50ms 内跟进 open, 两条链路并发服务发现,
    // 后发起的那条收不到 SEARCH_RES/SEARCH_CMPL (2026-11-30 双灯实测),
    // 于是"一块板子只能控制一个灯"。闸门改到 become_ready() 释放。
    reconnect_delay_ = 3000;   // 连接成功 -> 退避复位
    state_ = MG_DISCOVERING;
    found_ = false;
    write_handle_ = 0;
    notify_handle_ = 0;
    ESP_LOGI(tag_.c_str(), "GATT 已连接 conn_id=%u (app%d) bda=%s, 开始服务发现", conn_id, app_id_,
             bda ? midea_bda_str(bda).c_str() : "?");
    esp_ble_gattc_search_service(g_mg_if, conn_id, NULL);
  }

  void on_open_fail(esp_gatt_status_t status, uint16_t conn_id) {
    // ALREADY_OPEN(0x91): 链路其实还开着, 直接重试会永远失败。
    // 必须先把残留链路关掉, 等 DISCONNECT_EVT 之后才能重新 open。
    if (status == ESP_GATT_ALREADY_OPEN && g_mg_if != 0xFF) {
      ESP_LOGW(tag_.c_str(), "open 返回 ALREADY_OPEN(0x91), 关闭残留链路 conn=%u", conn_id);
      conn_id_ = conn_id;
      last_open_ms_ = millis();
      state_ = MG_CLOSING;
      esp_ble_gattc_close(g_mg_if, conn_id_);
      return;
    }
    release_gate();
    reconnect_delay_ = std::min<uint32_t>(reconnect_delay_ * 2, 15000);
    ESP_LOGW(tag_.c_str(), "GATT open 失败/超时 status=%d, %u ms 后重试", (int)status, reconnect_delay_);
    state_ = MG_IDLE;
    last_open_ms_ = millis();
  }

  void on_search_res(const esp_ble_gattc_cb_param_t::gattc_search_res_evt_param &res) {
    const esp_bt_uuid_t &u = res.srvc_id.uuid;
    char ub[64] = {0};
    if (u.len == ESP_UUID_LEN_16) sprintf(ub, "%04X", u.uuid.uuid16);
    else if (u.len == ESP_UUID_LEN_128) {
      // uuid128 为小端存储, 反转后打印
      for (int i = 15; i >= 0; i--) sprintf(ub + strlen(ub), "%02X", u.uuid.uuid128[i]);
    } else sprintf(ub, "len%d", u.len);
    ESP_LOGI(tag_.c_str(), "服务发现: uuid=%s handle %d-%d", ub, res.start_handle, res.end_handle);
    bool hit = false;
    if (u.len == ESP_UUID_LEN_16 && u.uuid.uuid16 == 0xAAAA) hit = true;
    if (u.len == ESP_UUID_LEN_128 && u.uuid.uuid128[0] == 0x00 && u.uuid.uuid128[1] == 0x00 &&
        u.uuid.uuid128[2] == 0xAA && u.uuid.uuid128[3] == 0xAA) hit = true;
    if (hit) {
      srv_start_ = res.start_handle;
      srv_end_ = res.end_handle;
      found_ = true;
    }
  }

  void on_search_cmpl() {
    if (!found_) {
      ESP_LOGW(tag_.c_str(), "未找到 0000AAAA 服务, 断开重试");
      close_conn();
      return;
    }
    uint16_t count = 16;
    esp_gattc_char_elem_t elems[16];
    esp_gatt_status_t st = esp_ble_gattc_get_all_char(g_mg_if, conn_id_, srv_start_, srv_end_,
                                                      elems, &count, 0);
    if (st != ESP_GATT_OK || count == 0) {
      ESP_LOGW(tag_.c_str(), "get_all_char 失败 st=%d, 断开重试", st);
      close_conn();
      return;
    }
    for (int i = 0; i < count; i++) {
      uint8_t pr = elems[i].properties;
      uint16_t ch = elems[i].char_handle;
      esp_bt_uuid_t cu = elems[i].uuid;
      char ub[40] = {0};
      if (cu.len == ESP_UUID_LEN_16) sprintf(ub, "%04X", cu.uuid.uuid16);
      else if (cu.len == ESP_UUID_LEN_128)
        for (int k = 15; k >= 0; k--) sprintf(ub + strlen(ub), "%02X", cu.uuid.uuid128[k]);
      else sprintf(ub, "len%d", cu.len);
      ESP_LOGI(tag_.c_str(), "  特征[%d] handle=%d prop=0x%02X uuid=%s", i, ch, pr, ub);
      if (pr & ESP_GATT_CHAR_PROP_BIT_WRITE) write_handle_ = ch;
      if (pr & ESP_GATT_CHAR_PROP_BIT_NOTIFY) notify_handle_ = ch;
    }
    if (write_handle_ == 0) {
      ESP_LOGW(tag_.c_str(), "无可用写特征, 断开重试");
      close_conn();
      return;
    }
    ESP_LOGI(tag_.c_str(), "特征: write_handle=%d notify_handle=%d", write_handle_, notify_handle_);
    if (notify_handle_ != 0) {
      esp_bd_addr_t bda;
      memcpy(bda, mac_be_.data(), 6);
      esp_err_t err = esp_ble_gattc_register_for_notify(g_mg_if, bda, notify_handle_);
      if (err != ESP_OK) become_ready();  // 订阅失败也照常可用
      // CCCD 写入在 REG_FOR_NOTIFY_EVT 里完成
    } else {
      become_ready();
    }
  }

  void on_reg_for_notify(uint16_t handle, esp_gatt_status_t status) {
    if (status != ESP_GATT_OK || handle != notify_handle_) { become_ready(); return; }
    esp_bt_uuid_t descr_uuid;
    descr_uuid.len = ESP_UUID_LEN_16;
    descr_uuid.uuid.uuid16 = 0x2902;
    uint16_t count = 4;
    esp_gattc_descr_elem_t descr[4];
    esp_gatt_status_t st = esp_ble_gattc_get_descr_by_char_handle(g_mg_if, conn_id_, notify_handle_,
                                                                  descr_uuid, descr, &count);
    if (st != ESP_GATT_OK || count == 0) { become_ready(); return; }
    uint8_t cccd[2] = {0x01, 0x00};
    esp_err_t err = esp_ble_gattc_write_char_descr(g_mg_if, conn_id_, descr[0].handle, 2, cccd,
                                                   ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
    if (err != ESP_OK) become_ready();
    // WRITE_DESCR_EVT 成功后 become_ready()
  }

  void on_write_descr(uint16_t handle, esp_gatt_status_t status) {
    ESP_LOGI(tag_.c_str(), "CCCD 写入 handle=%d status=%d", handle, status);
    become_ready();
  }

  void on_disconnect(const uint8_t *bda, uint16_t conn_id) {
    // CLOSING 路径等到的就是这里: 链路已真正断开, 才允许重开
    bool was_closing = (state_ == MG_CLOSING);
    release_gate();
    if (!want_conn_) { ESP_LOGI(tag_.c_str(), "GATT 已断开(手动禁用), 不重连"); }
    else {
      reconnect_delay_ = was_closing ? 3000 : std::min<uint32_t>(reconnect_delay_ * 2, 15000);
      ESP_LOGW(tag_.c_str(), "GATT 断线 conn_id=%u bda=%s, %u ms 后重连 (本端持有 conn_id=%u)",
               conn_id, bda ? midea_bda_str(bda).c_str() : "?", reconnect_delay_, conn_id_);
      last_open_ms_ = millis();   // 退避从这里开始计时
    }
    state_ = MG_IDLE;
    conn_id_ = 0xFFFF;
    write_handle_ = 0;
    notify_handle_ = 0;
    found_ = false;
  }

  void on_notify(uint16_t handle, uint8_t *value, uint16_t len) {
    if (handle != notify_handle_) return;
    char hb[4];
    std::string hexs;
    for (uint16_t i = 0; i < len; i++) { sprintf(hb, "%02X", value[i]); hexs += hb; }
    ESP_LOGI(tag_.c_str(), "GATT RX [%s]", hexs.c_str());
    last_notify_ms_ = millis();
    awaiting_notify_ = false;   // 回传到了, 链路是活的
    // 帧: [len, (idx<<4)|0x0B, XOR(status...)] -> 13字节状态, 与广播帧 byte8-20 同构
    if (len < 4 || !status_cb_) return;
    uint8_t idx = value[1] >> 4;
    std::vector<uint8_t> st;
    for (uint16_t i = 2; i < len; i++)
      st.push_back(value[i] ^ encode_table_[(idx + (i - 2)) % encode_table_.size()]);
    // 布局A (13 字节, st0=0x07): [1]=灯 [6]=亮度 [7]=色温 [8..9]=定时 [10]=扇 [11]=档位
    if (st.size() == 13 && st[0] == 0x07) {
      if (st[10] == 0x01) return;  // 瞬态确认帧
      frame_layout_ = 7;
      status_cb_(st[1], st[10], st[11], st[6], st[7], (st[8] << 8) | st[9]);
      return;
    }
    // 布局B (11 字节, st0=0x08, 客厅 8153 型号实测 2026-11-30):
    //   [2]&0x01 = 灯 (实测 0x11=开 / 0x10=关), [5]=亮度(0-255), [6]=色温(0-255)
    //   [7..8]=定时(未验证, 恒 0), 风扇字段未定位 → 传 0, 避免误报风扇开
    if (st.size() == 11 && st[0] == 0x08) {
      frame_layout_ = 8;
      status_cb_(st[2] & 0x01, 0x00, 0x00, st[5], st[6], (st[7] << 8) | st[8]);
      return;
    }
    ESP_LOGW(tag_.c_str(), "非状态帧: len=%d st0=%02X, 忽略", (int)st.size(), st.empty() ? 0 : st[0]);
  }

 protected:
  void become_ready() {
    state_ = MG_READY;
    last_notify_ms_ = millis();
    awaiting_notify_ = false;   // 新链路, 没有未决指令
    // 服务发现 + 订阅已全部完成, 这条链路才算真正可用 -> 此时才放行下一个客户端
    release_gate();
    ESP_LOGI(tag_.c_str(), "GATT 就绪, 可用连接模式发送");
  }

  // ---------- 连接闸门 (同一时刻只允许一条链路处于 open/发现 阶段) ----------
  // 只释放自己持有的闸门, 避免 A 的迟到事件误放行 B 正在进行的发现
  void release_gate() {
    if (holds_gate_) {
      holds_gate_ = false;
      g_mg_open_inflight = false;
    }
  }

  // 超时/失败统一收尾: 复位状态机并释放闸门
  void reset_to_idle() {
    release_gate();
    awaiting_notify_ = false;
    state_ = MG_IDLE;
    conn_id_ = 0xFFFF;
    write_handle_ = 0;
    notify_handle_ = 0;
    found_ = false;
    reconnect_delay_ = std::min<uint32_t>(reconnect_delay_ * 2, 15000);
    last_open_ms_ = millis();
  }

  // 已建立链路但发现阶段卡死: 必须等 DISCONNECT_EVT 落地才能重开
  // (直接重开会返回 ESP_GATT_ALREADY_OPEN 0x91)
  void begin_close() {
    // READY 也必须走"真正关链路"这条路: 该状态下连接是活的,
    // 只复位状态机会留下一条幽灵连接, 下次 open 直接吃 0x91
    if ((state_ == MG_DISCOVERING || state_ == MG_READY) && g_mg_if != 0xFF && conn_id_ != 0xFFFF) {
      last_open_ms_ = millis();
      state_ = MG_CLOSING;
      awaiting_notify_ = false;
      esp_ble_gattc_close(g_mg_if, conn_id_);
      return;
    }
    reset_to_idle();
  }

  void close_conn() {
    if (g_mg_if != 0xFF && state_ != MG_IDLE) esp_ble_gattc_close(g_mg_if, conn_id_);
    release_gate();
    awaiting_notify_ = false;
    // 失败路径: 退避翻倍, 避免服务发现失败时每 3s 重连一次打爆灯端
    reconnect_delay_ = std::min<uint32_t>(reconnect_delay_ * 2, 15000);
    state_ = MG_IDLE;
    conn_id_ = 0xFFFF;
    write_handle_ = 0;
    notify_handle_ = 0;
    found_ = false;
    last_open_ms_ = millis();
  }

  void try_open() {
    last_open_ms_ = millis();
    // 串行化: 已有连接在建立中就先等着 (第二个 open 会让第一个失败)
    if (g_mg_open_inflight) { state_ = MG_IDLE; return; }
    state_ = MG_CONNECTING;
    esp_bd_addr_t bda;
    memcpy(bda, mac_be_.data(), 6);
    // 地址类型: 厂商违反规范, static random MAC 实际用 public 连接 (2026-11-29 实测)
    g_mg_open_inflight = true;
    holds_gate_ = true;
    esp_err_t err = esp_ble_gattc_open(g_mg_if, bda, BLE_ADDR_TYPE_PUBLIC, true);
    ESP_LOGI(tag_.c_str(), "gattc_open app%d if=%d bda=%s addr_type=PUBLIC", app_id_, (int)g_mg_if,
             midea_bda_str(mac_be_.data()).c_str());
    if (err != ESP_OK) {
      ESP_LOGW(tag_.c_str(), "gattc_open err=%d", err);
      release_gate();
      state_ = MG_IDLE;
      last_open_ms_ = millis();
    }
  }

  std::string mac_;
  std::vector<uint8_t> mac_be_;
  std::vector<uint8_t> encode_table_;
  std::string tag_;
  uint8_t app_id_ = 0;        // 仅日志标签 (0/1), 不参与注册
  bool holds_gate_ = false;   // 本客户端当前是否持有全局连接闸门
  uint32_t attempt_ = 0;
  MideaGState state_ = MG_IDLE;
  uint16_t conn_id_ = 0xFFFF;
  uint16_t srv_start_ = 0, srv_end_ = 0;
  uint16_t write_handle_ = 0, notify_handle_ = 0;
  bool found_ = false;
  bool want_conn_ = true;
  uint32_t last_open_ms_ = 0;
  uint32_t reconnect_delay_ = 3000;   // 退避: 3s 起, 失败翻倍到 15s 上限
  std::function<void(int, int, int, int, int, int)> status_cb_;
  uint32_t last_notify_ms_ = 0;  // 最近一次notify心跳
  uint32_t last_tx_ms_ = 0;      // 最近一次下发指令的时刻 (僵死判定用)
  bool awaiting_notify_ = false; // 已下发指令, 正在等 notify 回传
  uint8_t frame_layout_ = 0;     // 最近一次状态帧布局 (7/8/0)
  uint8_t data_mode_ = 1;            // 1=完整广播载荷(已实测灯执行) 0=裸values
  uint8_t opcode_ = MG_OPCODE_DEFAULT;
};

// ---------- GATTC 事件分发 ----------
// 单 app 架构: 连接类事件按 bda 认领, 连接内事件按 conn_id 认领。
// (旧实现按 gattc_if 认领, 在多 app 下会串台 —— 见文件头 D3 说明)
static MideaGattClient *mg_find_by_bda(const uint8_t *bda) {
  for (auto *c : g_mg_clients)
    if (c->owns_bda(bda)) return c;
  return nullptr;
}
static MideaGattClient *mg_find_by_conn(uint16_t conn_id) {
  for (auto *c : g_mg_clients)
    if (c->owns_conn(conn_id)) return c;
  return nullptr;
}

static void midea_gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                      esp_ble_gattc_cb_param_t *param) {
  if (event == ESP_GATTC_REG_EVT) {
    if (param->reg.app_id != MG_APP_ID) {
      ESP_LOGW("midea_gatt", "REG_EVT 非本模块 app_id=%d, 忽略", param->reg.app_id);
      return;
    }
    if (!g_mg_clients.empty()) g_mg_clients.front()->on_app_reg(param->reg.status, gattc_if);
    return;
  }

  switch (event) {
    case ESP_GATTC_CONNECT_EVT: {
      auto *c = mg_find_by_bda(param->connect.remote_bda);
      if (!c) return;
      ESP_LOGI("midea_gatt", "CONNECT 事件 [%d] conn_id=%d bda=%s", c->app_id(), param->connect.conn_id,
               midea_bda_str(param->connect.remote_bda).c_str());
      c->on_connect(param->connect.conn_id, param->connect.remote_bda);
      break;
    }
    case ESP_GATTC_OPEN_EVT: {
      auto *c = mg_find_by_bda(param->open.remote_bda);
      if (c && param->open.status != ESP_GATT_OK) c->on_open_fail(param->open.status, param->open.conn_id);
      break;
    }
    case ESP_GATTC_DISCONNECT_EVT: {
      auto *c = mg_find_by_bda(param->disconnect.remote_bda);
      if (!c) return;
      ESP_LOGW("midea_gatt", "DISCONNECT [%d] conn_id=%d bda=%s reason=%d", c->app_id(),
               param->disconnect.conn_id, midea_bda_str(param->disconnect.remote_bda).c_str(),
               param->disconnect.reason);
      c->on_disconnect(param->disconnect.remote_bda, param->disconnect.conn_id);
      break;
    }
    case ESP_GATTC_SEARCH_RES_EVT: {
      auto *c = mg_find_by_conn(param->search_res.conn_id);
      if (c) c->on_search_res(param->search_res);
      break;
    }
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      auto *c = mg_find_by_conn(param->search_cmpl.conn_id);
      if (c) c->on_search_cmpl();
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
      for (auto *c : g_mg_clients)
        if (c->awaiting_notify(param->reg_for_notify.handle)) {
          c->on_reg_for_notify(param->reg_for_notify.handle, param->reg_for_notify.status);
          break;
        }
      break;
    }
    case ESP_GATTC_WRITE_DESCR_EVT: {
      auto *c = mg_find_by_conn(param->write.conn_id);
      if (c) c->on_write_descr(param->write.handle, param->write.status);
      break;
    }
    case ESP_GATTC_WRITE_CHAR_EVT: {
      if (param->write.status != ESP_GATT_OK)
        ESP_LOGW("midea_gatt", "WRITE_CHAR 失败 handle=%d status=%d", param->write.handle, param->write.status);
      break;
    }
    case ESP_GATTC_NOTIFY_EVT: {
      auto *c = mg_find_by_conn(param->notify.conn_id);
      if (c) c->on_notify(param->notify.handle, param->notify.value, param->notify.value_len);
      break;
    }
    default:
      break;
  }
}
