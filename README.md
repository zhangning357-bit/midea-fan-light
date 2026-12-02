# 把米家风扇灯接进 Home Assistant：ESP32 + ESPHome + GATT 逆向实录

> 5 盏美的风扇灯 · 3 块 ESP32-C3 · 全本地控制 · 零云依赖

米家 App 里的风扇灯，官方没有开放 API，第三方集成又依赖云端 token 随时会失效。
但这盏灯本身就带 BLE，官方小程序就是靠 GATT 直连控制的——那就自己接。

项目最终形态：一块十几块的 ESP32-C3，跑一份 ESPHome 固件，冒充手机跟灯握手，
把灯的开关、亮度、色温、风扇全部暴露成 HA 实体。

---

## 成果速览

| 灯具 | 所在 | 控制板 | 链路 |
|---|---|---|---|
| 餐厅灯 | 餐厅 | 板2 | BLE GATT |
| 客厅灯 | 客厅 | 板2 | BLE GATT + 广播兜底 |
| 主卧灯 | 主卧 | 板1 | BLE GATT |
| 次卧灯 | 次卧 | 板3 | BLE GATT |
| 进门次卧灯 | 玄关侧 | 板3 | BLE GATT |

- **控制延迟**：点击到灯响应基本在 1 秒内（正常链路 notify 回传实测 1.1s 内必到）
- **断网可用**：只要局域网通，外网断了照样控
- **零云端**：不需要米家账号、不需要任何 token

---

## 为什么不用现成方案

| 方案 | 问题 |
|---|---|
| 米家官方集成 | 只覆盖部分设备，风扇灯不在列表 |
| 第三方 miio 集成 | 依赖云端登录态，掉 token 就全废 |
| 换灯 | ……预算不允许 |

灯的 BLE 一直开着，官方小程序能连，说明协议是通的。剩下的只是把它逆出来。

---

## 硬件

| 部件 | 型号 | 说明 |
|---|---|---|
| 主控 | ESP32-C3（SuperMini / C3 Pro） | 单核 RISC-V，带 BLE 5.0，够用 |
| 固件 | ESPHome 2026.11.0 + ESP-IDF 5.5.6 | 只用 `esp32_ble_tracker` + 自写 GATTC 组件 |
| 供电 | 5V USB | 就近插座 |

一颗 ESP32-C3 可以同时维持 **2 条** BLE 连接（`CONFIG_BT_ACL_CONNECTIONS=4`，实际稳定在 2 条）。

---

## 协议逆向

### 1. 广播帧

灯持续广播厂商自定义数据，扫描侧只做两件事：识别 MAC、取 RSSI。
MAC 是设备身份，也是后面解密表的种子。

### 2. 状态帧

灯回传的状态是 13 字节（老型号），客厅那颗 8153 新灯是 20 字节：

```
布局 A（13 字节）
st[0]  = 0x07          帧标识
st[1]  = 灯状态
st[6]  = 亮度
st[7]  = 色温
st[10] = 风扇档位
```

字节是加密的，解法和广播同源：

```cpp
// MAC 反序派生 16 字节表，取 [left]+[right] 组合 15 组 + MAC 字节和
table[i] = (le[left] + le[right]) % 256;

// 解密：起始索引由帧头随机决定
uint8_t idx = value[1] >> 4;
st[i - 2] = value[i] ^ table[(idx + i - 2) % 16];
```

关键点：**加密索引是每次随机的**，灯端没有索引状态机。早期版本漏了载荷里的 channel 字节，
导致新灯全部失效——这是踩得最久的一个坑。

### 3. 命令帧

```
[len-2, (rand4bit << 4) | 0x0B, XOR(values)]
```

- 服务 UUID 前缀 `0000AAAA`
- 写特征：`properties.write`
- 通知特征：`properties.notify`
- 载荷沿用官方 `generalCmdString` 结构：`[01,01,channel,...cmd,0填充,校验]`

**一个必须记住的语义坑**：`0601` / `0600` 在这类灯上是**切换**（toggle），不是开/关。
想"定向关灯"，必须用 `switch.turn_off` 走控制器状态门禁（幂等），否则会出现
"以为在关灯，实际又打开了"。

---

## ESPHome 组件设计

自己写了一个 GATTC 客户端（`midea_gatt_client.h`），核心是状态机 + 多连接管理。

### 状态机

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CONNECTING: try_open
    CONNECTING --> DISCOVERING: CONNECT_EVT
    DISCOVERING --> READY: 发现+订阅完成
    CONNECTING --> CLOSING: 15s 超时
    DISCOVERING --> CLOSING: 15s 超时
    READY --> CLOSING: 2.5s 无回传
    CLOSING --> IDLE: DISCONNECT_EVT / 3s 兜底
    IDLE --> CONNECTING: 15s 退避重连
```

### 坑 1：多 GATTC app 会串台

最初的做法是每个灯注册一个独立的 `gattc_if`，结果：

> A 板对客厅灯发起连接，却收到了餐厅灯 bda 的 CONNECT 事件，
> 而且两个 app 的 `conn_id` 还都是 1。

根因在 Bluedroid 的 `bta_gattc_find_int_disconn_clcb()`——它**只按 `conn_id` 查找**，
不区分 app。多 app 下事件必然错配。

**解法：所有灯共用一个 `gattc_if`。**
连接类事件按 `bda` 认领，连接内事件按 `conn_id` 认领。
单 app 下 `conn_id` 由全局槽位分配，天然唯一。

### 坑 2：一块板控两个灯，只有一个生效

两条独立根因，都是实测出来的：

- **闸门放太早**：在 `CONNECT_EVT` 就放行，两条链路 50ms 内并发做服务发现，
  后发起那条的 `SEARCH_RES` / `SEARCH_CMPL` 被吞，卡到 15 秒超时。
  → 闸门改到 `READY` 才释放，"连接 → 发现 → 订阅"整段独占，两灯串行上线。
- **没等断开就重开**：发现超时后直接复位状态机重连，拿到 `ESP_GATT_ALREADY_OPEN (0x91)`，
  从此该客户端**永久连不上**。
  → 新增 `MG_CLOSING` 状态，等 `DISCONNECT_EVT` 真正到达再重试。

### 坑 3：幽灵连接

`0x91` 这个错误码本身不可怕，可怕的是它不可恢复。
一旦状态机认为"超时了"但链路其实还挂在协议栈里，后续每次 open 都返回 145，
表现为"灯明明通电、板子明明在线，就是控不了"。

所以 `begin_close()` 必须支持在 `READY` 状态下真正执行 close，
而不是只改标志位。另外加了 3 秒兜底：等不到 `DISCONNECT_EVT` 就强制复位。

### 坑 4：链路僵死（TX 有、RX 全空）

这是最难查的一个。现象：

> 点开关，日志显示指令发出去了，灯不动，HA 状态也不更新。
> 重启板子立刻恢复正常。

抓包对比后发现：正常链路 1.1 秒内必有 notify 回传，僵死时**一条都没有**。
连接句柄还挂在协议栈里，但这条链路已经死了。

**自愈逻辑**：下发指令时打时间戳并置 `awaiting_notify_`，收到回传就清除；
tick 里发现 `READY` 且超过 **2.5 秒**没有回传，判定僵死，主动断开重连。

```cpp
if (state_ == MG_READY && awaiting_notify_ && millis() - last_tx_ms_ > 2500) {
  ESP_LOGW(tag_.c_str(), "指令发出 %lums 无回传, 判定链路僵死, 断开重连",
           (unsigned long)(millis() - last_tx_ms_));
  awaiting_notify_ = false;
  begin_close();
}
```

阈值取 2.5s 是因为正常回传 1.1s 内必到，留了一倍余量，实测不会误判。

---

## 部署拓扑

```
            ┌──────────────┐
            │ Home Assistant│
            └──────┬───────┘
        ┌──────────┼──────────┐
   ┌────┴───┐ ┌────┴───┐ ┌───┴────┐
   │ 板1    │ │ 板2    │ │ 板3    │   ESP32-C3
   │ 主卧   │ │餐厅+客厅│ │次卧+玄关│
   └────┬───┘ └───┬────┘ └───┬────┘
        │ BLE     │ BLE      │ BLE
     主卧灯    餐厅灯/客厅灯   次卧灯/进门次卧灯
```

为什么一板不能控四灯？

> **一盏灯同时只允许一条 GATT 连接。** 这是灯的固件限制，不是 ESP32 的限制。
> 而且板子离灯越远，RSSI 越差，多灯共板会拉长链路建立时间。
> 最后按"物理就近"拆成 1 板控 1~2 灯。

---

## Home Assistant 自动化

全部走 `switch.turn_on` / `switch.turn_off`，不用 toggle。

| 自动化 | 触发 | 说明 |
|---|---|---|
| 餐厅灯开关 | 墙开关按键 | 状态门禁，幂等 |
| 次卧灯开关 | 墙开关按键 | 同上 |
| 客厅灯开关 | 墙开关右键 | 参照已有自动化 |
| 主卧灯开关 | 墙开关按键 | — |
| 进门次卧灯开关 | 墙开关按键 | — |
| 客厅无人关灯 | 客厅 10 分钟无人 | 联动关客厅+餐厅灯，带厨房/干区人体条件 |
| 回家开餐厅灯 | 门磁开 → 玄关有人 | 照度 <20lx 且餐厅灯关着 |

最后一条的时序写法值得说一句。HA 原生自动化表达不了"A 先发生、B 后发生"，
常见写法是用时间戳距离近似：

```yaml
# 不推荐：last_changed 开关门都会刷新，"先开后有人"是隐式的
condition:
  - "{{ (now() - states('binary_sensor.door').last_changed).seconds < 60 }}"
```

改成结构显式更干净——开门本身作触发，用 `wait_for_trigger` 等人体：

```yaml
triggers:
  - trigger: state
    entity_id: binary_sensor.door
    from: "off"
    to: "on"
actions:
  - if:
      - condition: state
        entity_id: binary_sensor.hall_presence
        state: "off"
    then:
      - wait_for_trigger:
          - trigger: state
            entity_id: binary_sensor.hall_presence
            from: "off"
            to: "on"
        timeout: { seconds: 120 }
        continue_on_timeout: false
  - action: switch.turn_on
    target: { entity_id: switch.dining_light }
mode: restart
```

`continue_on_timeout: false` 让超时真正中止——开门后没人进来，就不会误开灯。

---

## 实测数据

BLE 链路质量（RSSI，越接近 0 越好）：

| 点位 | 主卧灯 | 判定 |
|---|---|---|
| 板1 现位置（70 秒采样） | **-60.9 dBm** | 良好 |
| 早期多点位 | -77 ~ -93 dBm | 勉强 ~ 不稳 |

同一个板子，位置从"隔着墙"挪到"就近"，RSSI 直接从 -85 级别的"勉强"跳到 -60 的"良好"。
**BLE 控灯，位置比天线重要。**

判定参考：≥ -60 优秀 / -70 良好 / -80 可用 / -85 勉强 / 更差就别指望稳定了。

> 提示：灯被某块板 GATT 连接后就不再广播，所以板子只能测到"空闲"的灯。
> 想测某盏灯，得先把占着它的板子断开。

---

## 复现思路

1. 用 nRF Connect 连上灯，记录服务 UUID、写/通知特征
2. 抓官方小程序的 BLE 通信（Android HCI log 或 iOS PacketLogger）
3. 对比"开灯"和"关灯"两次载荷，定位 cmd 字节和校验位
4. 先用 `ble_client` 打通一次开关，再上自定义 GATTC 组件做多灯
5. 多灯务必走**单 app 多连接**，别每灯一个 `gattc_if`

---

## 已知限制

- **一盏灯只能一条 GATT 连接**：想多板冗余做不到，得先断再连
- **首次写指令偶发丢失**：灯侧会忽略连接后的第一条写请求，目前靠用户再点一次
- **主卧信号最弱**：早期点位 -85 以下，已靠挪位置解决，但仍是全屋最脆弱的一环
- **客厅 8153 是 20 字节帧**：和 13 字节老帧布局不同，需要单独适配

---

## 免责声明

本项目仅用于**自有设备**的本地互联，不涉及破解付费功能、不绕过任何认证、
不提取用户数据。协议信息来自对自有设备通信的观察，请勿用于他人设备。

---

## License

MIT
