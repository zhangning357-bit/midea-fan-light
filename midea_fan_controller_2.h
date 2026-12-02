#pragma once

#include "esphome.h"
#include "midea_gatt_client.h"
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <esp_gap_ble_api.h>
#include <esp_bt.h>
#include <esp_random.h>

// ==================================================================
// 美的风扇灯（美的照明小程序）蓝牙广播协议控制器 —— 本机实测校准版
// 目标设备 MAC: 00:00:70:2A:95:31(餐厅) / 00:00:70:31:40:84(客厅), 广播头 2100（21字节广播帧）
//
// 本机实测校准的字段映射（与论坛教程 8153 头不同）:
//   字节0-1   帧头 21 00
//   字节2-7   MAC 逆序
//   字节8-10  固定 07 00/01 0a
//   字节9     bit0 = 灯开关 (1=亮)
//   字节14    亮度 0-255
//   字节15    色温 0-255
//   字节16-17 定时分钟（未验证）
//   字节18    bit0 = 风扇开关 (1=转); 0x01 为指令接收瞬态帧(约1.2s)
//   字节19    风扇档位原始值 (00=1档, 01=2档 ...)
//   字节20    固定 01
//
// 已实测验证的控制指令（values 字节序列）:
//   0601/0600 = 灯开关(切换语义! 2026-11-29 板1实测同样为切换, 非"绝对")
//               -> 必须状态门禁防误翻, 广播确认后停重试
//   09   = 风扇开关(切换!)  -> 需带状态确认+重试
//   19/1A/81/88/85/86 = 风扇1~6档(绝对)
//   51xx = 亮度(绝对)   55xx = 色温(绝对)
// ==================================================================

class MideaFanController : public esphome::Component {
 public:
  static std::string clean_mac(const std::string &a) {
    std::string m = a;
    m.erase(std::remove(m.begin(), m.end(), ':'), m.end());
    m.erase(std::remove(m.begin(), m.end(), '-'), m.end());
    for (auto &c : m) c = toupper(c);
    return m;
  }

  MideaFanController(std::string address, const char *gatt_tag)
      : address_(address), mac_clean_(clean_mac(address)), gatt_(mac_clean_, gatt_tag) {}

  void setup() override {
    ESP_LOGD("midea_fan", "Midea Fan Controller initialized for MAC: %s", address_.c_str());
  }

  // GATT 客户端轮询 (自动连接/重连)
  void loop() override { gatt_.tick(); }

  void set_entities(esphome::fan::Fan *fan_entity,
                    esphome::switch_::Switch *light_entity,
                    esphome::switch_::Switch *nature_switch_entity,
                    esphome::sensor::Sensor *timer_sensor,
                    esphome::select::Select *timer_select,
                    esphome::select::Select *speed_select = nullptr,
                    esphome::number::Number *bright_number = nullptr,
                    esphome::number::Number *temp_number = nullptr) {
    fan_entity_ = fan_entity;
    light_entity_ = light_entity;
    nature_switch_entity_ = nature_switch_entity;
    timer_sensor_ = timer_sensor;
    timer_select_ = timer_select;
    speed_select_ = speed_select;
    bright_number_ = bright_number;
    temp_number_ = temp_number;
    // GATT notify 状态帧 -> 旧型号字段布局回写 (GATT 在线时广播被抑制, notify 是唯一实时源)
    gatt_.set_status_cb([this](int lb, int fb, int sp, int br, int tp, int tm) {
      if (gatt_.frame_layout() == 8) adv_state_ok_ = false;  // 8153: 广播帧布局不可信, 只用 notify
      bool light_on = (lb & 0x01) != 0;
      bool fan_on   = (fb & 0x01) != 0;
      int  speed    = fan_on ? (sp + 1) : 0;
      if (speed > 6) speed = 6;
      apply_parsed_state(light_on, fan_on, speed,
                         (int)(br / 255.0 * 100.0), (int)(tp / 255.0 * 100.0), tm);
    });
  }

  // 小夜灯: 开灯 + 20%亮度 + 50%色温 (用户偏好固定参数)
  void request_night_light() {
    light_target_ = true;
    attempt_light();
    send_values({0x51, 0x33});
    send_values({0x55, 0x7F});
  }

  bool is_syncing() const {
    return is_syncing_from_device_;
  }

  // MAC 匹配（address_str() 返回大写 "XX:XX:..." 格式）
  bool matches(const std::string &mac) const {
    std::string m = mac;
    std::transform(m.begin(), m.end(), m.begin(), ::toupper);
    return m == address_;
  }

  // ---------- 开关请求 (单发, 无补发) ----------
  // 开灯只发 060x, 亮度/色温由独立 number 实体控制 (51xx/55xx 绝对指令)
  // GATT 有链路层 ACK 不丢包; 0601 是切换语义, 补发会把灯再翻一次 -> 只发一次
  void request_light(bool on) {
    light_target_ = on;
    attempt_light();
  }

  void request_fan(bool on) {
    fan_target_ = on;
    attempt_fan();
  }

  // 设定风扇档位(1-6): 若扇关先开机再发档位(档位指令为绝对值)
  void request_speed(int sp) {
    if (sp < 1 || sp > 6) return;
    if (fan_state_valid_ && !fan_state_) request_fan(true);
    static const uint8_t cmds[6] = {0x19, 0x1A, 0x81, 0x88, 0x85, 0x86};
    send_values({cmds[sp - 1]});
  }

  // 自然风: 本型号 0x1B 为切换语义, 必须状态门禁防止误翻转
  void request_nature(bool on) {
    if (nature_state_valid_ && nature_state_ == on) return;
    nature_target_ = on;
    attempt_nature();
  }

  // 调试/实验接口: 直接发送任意 values 帧序列 (如 {0x06,0x01})
  // 控制只走 GATT 长连接 (链路层 ACK, 无丢包)。广播兜底已停用 (2026-11-30 用户要求)
  bool send_values(std::vector<uint8_t> values) {
    if (gatt_.send(values)) {
      ESP_LOGI("midea_fan", ">>> 已通过 GATT 连接发送 (%d 字节)", (int)values.size());
      return true;
    }
    ESP_LOGW("midea_fan", ">!! GATT 未就绪, 丢弃指令 (%d 字节) —— 广播兜底已停用", (int)values.size());
    return false;
  }

  // 广播兜底已停用 (原实现见 backup-simplified-20261129/); 需要回退时再恢复调用链

  // 公开入口: 供 esp32_ble_tracker 的 lambda 调用
  void handle_advertisement(std::string address, const std::vector<uint8_t> &raw_data) {
    if (matches(address)) last_adv_ms_ = millis();
    parse_adv(address, raw_data);
  }

  // GATT 轮询 + "没看到广播就别连" 闸门 (同板1):
  // 盲连断电的灯会把邻居连接一起顶掉 (reason=256), 只连 30s 内广播过的灯
  void gatt_tick() {
    if (!gatt_.ready()) {
      bool fresh = last_adv_ms_ != 0 && (millis() - last_adv_ms_ < 30000);
      if (!fresh) {
        if (millis() - last_absent_log_ms_ > 300000) {
          last_absent_log_ms_ = millis();
          ESP_LOGI("midea_fan", "%s 30s 内无广播(断电/被手机占用), 暂不连接", address_.c_str());
        }
        return;
      }
    }
    gatt_.tick();
  }

 protected:
  // 状态门禁: 目标与已知状态一致就不再发, 防止 0601/09/1B 这类切换语义的指令误翻
  void attempt_light() {
    if (light_state_valid_ && light_state_ == light_target_) return;
    send_values(light_target_ ? std::vector<uint8_t>{0x06, 0x01}
                              : std::vector<uint8_t>{0x06, 0x00});
  }

  void attempt_fan() {
    if (fan_state_valid_ && fan_state_ == fan_target_) return;
    send_values({0x09});
  }

  // 自然风: 本型号 0x1B 为切换语义, 必须状态门禁防止误翻转
  void attempt_nature() {
    if (nature_state_valid_ && nature_state_ == nature_target_) return;
    send_values({0x1B});
  }

  // ---------- 解析设备广播（状态同步实现） ----------
  void parse_adv(std::string address, const std::vector<uint8_t> &raw_data) {
    // 自己刚发完指令的静默期(1200ms, 覆盖瞬态帧窗口; 瞬态帧另有 byte18=0x01 专门过滤)
    if (is_self_broadcasting_ && (millis() - last_send_time_ < 1200)) {
      return;
    }
    is_self_broadcasting_ = false;

    if (address != address_) return;
    if (raw_data.size() < 9) return;

    // GATT 在线时 notify 是唯一可信状态源: 广播帧(尤其 8153 型号)常为旧值/布局不同,
    // 会覆盖正确状态, 进而让状态门禁判断反向 (2026-11-30 客厅"关灯自己又亮"的根因)
    if (!adv_state_ok_ || gatt_.ready()) return;

    // 新型号(客厅灯) 20字节帧: 帧头 81 53
    if (raw_data.size() == 20 && raw_data[0] == 0x81 && raw_data[1] == 0x53) {
      parse_adv_new(raw_data);
      return;
    }

    std::string he = "";
    for (auto b : raw_data) {
      char buf[4];
      sprintf(buf, "%02X", b);
      he += buf;
    }
    std::transform(he.begin(), he.end(), he.begin(), ::tolower);
    size_t pos = he.find("8153");
    if (pos != std::string::npos) he = he.substr(pos);

    // 本机广播帧为 21 字节 (42 hex 字符)
    if (he.length() < 42) return;

    int light_byte = (int)strtol(he.substr(18, 2).c_str(), NULL, 16);  // 字节9
    int fan_byte   = (int)strtol(he.substr(36, 2).c_str(), NULL, 16);  // 字节18
    int speed_raw  = (int)strtol(he.substr(38, 2).c_str(), NULL, 16);  // 字节19
    int bright_raw = (int)strtol(he.substr(28, 2).c_str(), NULL, 16);  // 字节14
    int temp_raw   = (int)strtol(he.substr(30, 2).c_str(), NULL, 16);  // 字节15
    int timer_min  = (int)strtol(he.substr(32, 4).c_str(), NULL, 16);  // 字节16-17

    // 瞬态确认帧 (byte18=0x01): 指令已被接收, 不含状态, 跳过
    if (fan_byte == 0x01) {
      ESP_LOGD("midea_fan", "瞬态确认帧, 跳过: %s", he.c_str());
      return;
    }

    bool is_light_on = (light_byte & 0x01) != 0;
    bool is_fan_on   = (fan_byte & 0x01) != 0;
    int  speed_val   = (fan_byte & 0x01) ? (speed_raw + 1) : 0;
    if (speed_val > 6) speed_val = 6;
    int light_bright = (int)((bright_raw / 255.0) * 100.0);
    int light_temp   = (int)((temp_raw / 255.0) * 100.0);

    ESP_LOGI("midea_fan", "Parsed BLE -> %s | Light: %s | Brightness: %d%% | Temp: %d%% | Fan: %s | Speed: %d | Timer: %d min",
             he.c_str(), is_light_on ? "ON" : "OFF", light_bright, light_temp,
             is_fan_on ? "ON" : "OFF", speed_val, timer_min);

    // 语义状态键: GATT 在线时广播帧多为旧值, 只在语义变化(手动/手机操作)时采纳
    std::string st = he.substr(18, 2) + "|" + he.substr(28, 8) + "|" + he.substr(36, 6);
    if (gatt_.ready()) {
      if (st == last_adv_status_) return;
      last_adv_status_ = st;
      ESP_LOGI("midea_fan", "GATT 在线, 广播状态变化, 采纳");
    } else {
      last_adv_status_ = st;
    }
    apply_parsed_state(is_light_on, is_fan_on, speed_val, light_bright, light_temp, timer_min);
  }

  // ---------- 新型号广播解析 (客厅灯, 20字节, 帧头 8153) ----------
  // 已实锤字段: [11]bit0=灯开关(1=开) bit1=扇开关(1=开)
  //             [12]=风型模式(01=正常 02=自然风)  [14]=亮度原始值  [15]=色温(疑似)
  //             [18]=档位索引(0基: 0=1档...5=6档), 09开扇默认2档(索引1)
  // 注意: 本型号 0601/0600/09/1B 均为"切换"语义, 指令发送靠状态门禁防误翻
  void parse_adv_new(const std::vector<uint8_t> &raw_data) {
    bool is_light_on = (raw_data[11] & 0x01) != 0;
    bool is_fan_on   = (raw_data[11] & 0x02) != 0;
    int  speed_val   = is_fan_on ? (raw_data[18] + 1) : 0;
    if (speed_val > 6) speed_val = 6;
    bool nature_on   = is_fan_on && raw_data[12] == 0x02;
    int light_bright = (int)((raw_data[14] / 255.0) * 100.0);
    int light_temp   = (int)((raw_data[15] / 255.0) * 100.0);
    int timer_min    = raw_data[16] | (raw_data[17] << 8);

    ESP_LOGI("midea_fan", "Parsed NEW BLE -> 8153 | Light: %s | Brightness: %d%% | Temp: %d%% | Fan: %s | Speed: %d | Nature: %s | Timer: %d min | raw: 11=%02X 12=%02X 13=%02X 18=%02X 19=%02X",
             is_light_on ? "ON" : "OFF", light_bright, light_temp,
             is_fan_on ? "ON" : "OFF", speed_val, nature_on ? "ON" : "OFF", timer_min,
             raw_data[11], raw_data[12], raw_data[13], raw_data[18], raw_data[19]);

    apply_parsed_state_new(is_light_on, is_fan_on, speed_val, nature_on,
                           light_bright, light_temp, timer_min);
  }

  // ---------- 新格式解析结果 → 实体发布 ----------
  void apply_parsed_state_new(bool is_light_on, bool is_fan_on, int speed_val, bool nature_on,
                              int light_bright, int light_temp, int timer_min) {
    // 记录状态供重试判断
    light_state_ = is_light_on;
    fan_state_ = is_fan_on;
    nature_state_ = nature_on;
    light_state_valid_ = true;
    fan_state_valid_ = true;
    nature_state_valid_ = true;

    bool force = !status_published_ || (millis() - last_publish_ms_ > 60000);
    is_syncing_from_device_ = true;

    if (light_entity_ && (force || light_entity_->state != is_light_on)) {
      light_entity_->publish_state(is_light_on);
    }
    // 亮度/色温回传到 number 实体 (0-100)
    if (bright_number_ && (force || !bright_number_->has_state() || (int)bright_number_->state != light_bright)) {
      bright_number_->publish_state((float)light_bright);
    }
    if (temp_number_ && (force || !temp_number_->has_state() || (int)temp_number_->state != light_temp)) {
      temp_number_->publish_state((float)light_temp);
    }
    if (timer_sensor_) {
      if (force || !timer_sensor_->has_state() || (int)timer_sensor_->state != timer_min) {
        timer_sensor_->publish_state(timer_min);
      }
    }
    if (fan_entity_) {
      bool cur_on = fan_entity_->state;
      int cur_speed = fan_entity_->speed;
      if (force || cur_on != is_fan_on || (is_fan_on && cur_speed != speed_val)) {
        fan_entity_->state = is_fan_on;
        fan_entity_->speed = is_fan_on ? speed_val : 0;
        fan_entity_->publish_state();
      }
    }
    if (speed_select_) {
      std::string opt = is_fan_on ? (std::to_string(speed_val) + "档") : "Off";
      if (force || opt != speed_opt_published_) {
        speed_select_->publish_state(opt);
        speed_opt_published_ = opt;
      }
    }
    if (nature_switch_entity_ && (force || nature_switch_entity_->state != nature_on)) {
      nature_switch_entity_->publish_state(nature_on);
    }

    if (force) { status_published_ = true; last_publish_ms_ = millis(); }
    is_syncing_from_device_ = false;
  }

  // ---------- 解析结果 → 实体发布 (新旧格式共用) ----------
  void apply_parsed_state(bool is_light_on, bool is_fan_on, int speed_val,
                          int light_bright, int light_temp, int timer_min) {
    // 记录状态供状态门禁判断
    light_state_ = is_light_on;
    fan_state_ = is_fan_on;
    light_state_valid_ = true;
    fan_state_valid_ = true;

    bool force = !status_published_ || (millis() - last_publish_ms_ > 60000);
    is_syncing_from_device_ = true;

    if (light_entity_ && (force || light_entity_->state != is_light_on)) {
      light_entity_->publish_state(is_light_on);
    }
    // 亮度/色温回传到 number 实体 (0-100)
    if (bright_number_ && (force || !bright_number_->has_state() || (int)bright_number_->state != light_bright)) {
      bright_number_->publish_state((float)light_bright);
    }
    if (temp_number_ && (force || !temp_number_->has_state() || (int)temp_number_->state != light_temp)) {
      temp_number_->publish_state((float)light_temp);
    }
    if (timer_sensor_) {
      if (force || !timer_sensor_->has_state() || (int)timer_sensor_->state != timer_min) {
        timer_sensor_->publish_state(timer_min);
      }
    }
    if (fan_entity_) {
      bool cur_on = fan_entity_->state;
      int cur_speed = fan_entity_->speed;
      if (force || cur_on != is_fan_on || (is_fan_on && cur_speed != speed_val)) {
        fan_entity_->state = is_fan_on;
        fan_entity_->speed = is_fan_on ? speed_val : 0;
        fan_entity_->publish_state();
      }
    }
    if (speed_select_) {
      std::string opt = is_fan_on ? (std::to_string(speed_val) + "档") : "Off";
      if (force || opt != speed_opt_published_) {
        speed_select_->publish_state(opt);
        speed_opt_published_ = opt;
      }
    }

    if (force) { status_published_ = true; last_publish_ms_ = millis(); }
    is_syncing_from_device_ = false;
  }

 public:
  // 指令发送（亮度/色温/定时等绝对指令仍由 YAML 调用）
  void send_command(std::string cmd, int arg1 = 0, int arg2 = -1) {
    std::vector<uint8_t> values;
    if (cmd == "LIGHT_BRIGHT") {
      int pct = std::max(0, std::min(100, arg1));
      values = {0x51, (uint8_t)round(pct * 2.55)};
    } else if (cmd == "LIGHT_COLOR_TEMP") {
      int pct = std::max(0, std::min(100, arg1));
      values = {0x55, (uint8_t)round(pct * 2.55)};
    } else if (cmd == "FAN_SPEED_1") values = {0x19};
    else if (cmd == "FAN_SPEED_2") values = {0x1A};
    else if (cmd == "FAN_SPEED_3") values = {0x81};
    else if (cmd == "FAN_SPEED_4") values = {0x88};
    else if (cmd == "FAN_SPEED_5") values = {0x85};
    else if (cmd == "FAN_SPEED_6") values = {0x86};
    else if (cmd == "FAN_NATURE") values = {0x1B};
    else if (cmd == "FAN_NEGATIVE") values = {0x1C};
    else if (cmd == "FAN_DELAY_OFF_CANCEL") values = {0x50};
    else if (cmd == "FAN_DELAY_OFF_1") values = {0x52};
    else if (cmd == "FAN_DELAY_OFF_2") values = {0x53};
    else if (cmd == "FAN_DELAY_OFF_3") values = {0x54};
    else if (cmd == "FAN_DELAY_OFF_4") values = {0x55};
    else if (cmd == "FAN_DELAY_OFF_5") values = {0x57};
    else if (cmd == "FAN_DELAY_OFF_6") values = {0x58};
    else return;
    send_values(values);
  }

 protected:
  std::string address_;
  std::string mac_clean_;
  bool is_self_broadcasting_ = false;
  bool adv_state_ok_ = true;          // 广播帧布局是否可信 (8153 置 false)
  bool is_syncing_from_device_ = false;
  unsigned long last_send_time_ = 0;
  uint32_t last_adv_ms_ = 0;          // 最近一次收到该灯广播的时间
  uint32_t last_absent_log_ms_ = 0;   // 暂停连接日志限流

  // 设备状态缓存（来自广播）
  bool light_state_ = false;
  bool fan_state_ = false;
  bool light_state_valid_ = false;
  bool fan_state_valid_ = false;
  // 目标状态 (状态门禁用, 无补发)
  bool light_target_ = false;
  bool fan_target_ = false;
  bool nature_state_ = false;
  bool nature_state_valid_ = false;
  bool nature_target_ = false;

  esphome::fan::Fan *fan_entity_ = nullptr;
  esphome::switch_::Switch *light_entity_ = nullptr;
  esphome::switch_::Switch *nature_switch_entity_ = nullptr;
  esphome::sensor::Sensor *timer_sensor_ = nullptr;
  esphome::select::Select *timer_select_ = nullptr;
  esphome::select::Select *speed_select_ = nullptr;
  esphome::number::Number *bright_number_ = nullptr;
  esphome::number::Number *temp_number_ = nullptr;
  std::string speed_opt_published_;
  std::string last_adv_status_;             // 最近广播语义状态(变化检测)
  bool status_published_ = false;           // 是否已上报过状态(首帧强制上报)
  uint32_t last_publish_ms_ = 0;            // 最近强制上报时间(60s兜底, 防HA漂移)

  void build_and_broadcast(const std::vector<uint8_t> &values) {
    std::vector<uint8_t> mac_bytes_big;
    for (size_t i = 0; i < 12; i += 2) {
      std::string byteString = mac_clean_.substr(i, 2);
      mac_bytes_big.push_back((uint8_t)strtol(byteString.c_str(), NULL, 16));
    }
    std::vector<uint8_t> mac_bytes(mac_bytes_big.rbegin(), mac_bytes_big.rend());

    std::vector<uint8_t> encode_table;
    int left = 0, right = 1;
    while (left < 5) {
      encode_table.push_back((mac_bytes[left] + mac_bytes[right]) % 256);
      right++;
      if (right == 6) { left++; right = left + 1; }
    }
    int sum_mac = 0;
    for (auto b : mac_bytes) sum_mac += b;
    encode_table.push_back(sum_mac % 256);

    uint8_t channel = 0x01;
    uint8_t version = 0x01;
    uint8_t cmd_type = 0x01;

    int sum_vals = 0;
    for (auto v : values) sum_vals += v;
    uint8_t sum_val = (channel + version + cmd_type + sum_vals) % 256;

    std::vector<uint8_t> raw_payload = {channel, version, cmd_type};
    raw_payload.insert(raw_payload.end(), values.begin(), values.end());
    while (raw_payload.size() <= 14) {
      raw_payload.push_back(0x00);
    }
    raw_payload.push_back(sum_val);

    int idx = esp_random() % 16;
    std::vector<uint8_t> encrypted_data;
    int ptr = idx & 0x0F;

    for (size_t i = 1; i < raw_payload.size(); i++) {
      uint8_t key = encode_table[ptr % encode_table.size()];
      encrypted_data.push_back(raw_payload[i] ^ key);
      ptr++;
    }

    uint8_t encrypt_flag = (0x01 << 4) | (idx & 0x0F);
    std::vector<uint8_t> packet = {0x02, 0x01, 0x02, 0x1B, 0xFF, 0x11, 0x4D, 0x19, encrypt_flag};
    packet.insert(packet.end(), mac_bytes.begin(), mac_bytes.end());
    packet.push_back(channel);
    packet.insert(packet.end(), encrypted_data.begin(), encrypted_data.end());

    send_raw_advertisement(packet);
  }

  void send_raw_advertisement(const std::vector<uint8_t> &packet) {
    if (packet.size() <= 31) {
      esp_ble_gap_config_adv_data_raw((uint8_t*)packet.data(), packet.size());

      esp_ble_adv_params_t adv_params = {
        .adv_int_min       = 0x20,
        .adv_int_max       = 0x40,
        .adv_type          = ADV_TYPE_NONCONN_IND,
        .own_addr_type     = BLE_ADDR_TYPE_PUBLIC,
        .peer_addr         = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
        .peer_addr_type    = BLE_ADDR_TYPE_PUBLIC,
        .channel_map       = ADV_CHNL_ALL,
        .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
      };
      esp_ble_gap_start_advertising(&adv_params);
      delay(50);
      esp_ble_gap_stop_advertising();
    }
  }
 public:
  // GATT 客户端: 声明必须在 mac_clean_ 之后 (C++ 成员初始化顺序)
  MideaGattClient gatt_;
};


// ==================================================================
// 风扇灯 1：卧室（原主机）—— 小程序显示序 510522700000
// ==================================================================
inline MideaFanController midea_controller_1("00:00:70:2A:95:31", "midea_gatt_3");  // 餐厅
// ==================================================================
// 风扇灯 2：截图设备 —— 小程序显示序 a2f429700000（逆序还原）
// ==================================================================
inline MideaFanController midea_controller_2("00:00:70:31:40:84", "midea_gatt_4");  // 客厅

// 统一分发入口：esp32_ble_tracker lambda 调用，按 MAC 路由到对应控制器
inline void dispatch_advertisement(const std::string &mac, const std::vector<uint8_t> &payload) {
  if (midea_controller_1.matches(mac)) {
    midea_controller_1.handle_advertisement(mac, payload);
  } else if (midea_controller_2.matches(mac)) {
    midea_controller_2.handle_advertisement(mac, payload);
  }
}
