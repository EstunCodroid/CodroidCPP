# 力控 API 参考

> 对应控制器固件：力控工艺包（Compliance / ConstForce / Contact / Search）
> C++ 接口入口：`Codroid::CodroidClient`（`#include "Codroid/client.hpp"`）

本文档说明 C++ SDK 对力控 action 指令的封装。所有接口最终发送：

---

## 1. 快速开始

```cpp
#include "Codroid/client.hpp"

Codroid::CodroidClient robot;
robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");

// 1. 零力校准（机器人静止、无接触）
auto calib = robot.ForceCtrlZeroCalibration(1000);
if (!calib.Ok()) { /* 处理错误 */ }

// 2. 初始化力控坐标系
Codroid::ForceCtrlInitParams init;
init.frame = Codroid::ForceFrame::Tcp;
if (!robot.InitForceCtrl(init).Ok()) { /* ... */ }

// 3. 配置并进入柔顺模式
Codroid::ForceComplianceParams comp;
comp.axis_mode = Codroid::ForceAxisModes{
    Codroid::ForceAxisMode::Compliant, Codroid::ForceAxisMode::Compliant,
    Codroid::ForceAxisMode::Compliant, Codroid::ForceAxisMode::Compliant,
    Codroid::ForceAxisMode::Compliant, Codroid::ForceAxisMode::Compliant};
comp.stiffness = Codroid::ForceVector6{800, 800, 800, 50, 50, 50};
robot.InitCompliance(comp);
robot.EnableCompliance(200);

// 4. 轮询状态
while (robot.GetForceState().state != Codroid::ForceSessionState::Compliance) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

// 5. 退出力控
robot.StopForceCtrl();
```

> `Enable*` 返回成功仅代表受理；状态达到 `10`–`13` 才表示模式已生效。

---

## 2. 枚举与单位

### 2.1 枚举

| 枚举 | 值 | 说明 |
|------|----|------|
| `ForceFrame` | `Tcp=0`、`User=1`、`World=2` | 力控坐标系 |
| `ForceAxisMode` | `Position=0`、`Force=1`、`Compliant=2` | 逐轴模式 |
| `ForceHealth` | `Ok=0`、`Invalid=1`、`Timeout=2`、`Saturated=3`、`PacketLoss=4` | 外力数据健康 |
| `ForceSessionState` | `Disabled=0`、`Pending=1`、`Stopping=2`、`Switching=3`、`Error=4`、`Compliance=10`、`ConstForce=11`、`Contact=12`、`Search=13` | 会话状态 |
| `ForceMode` | `None=0`、`Compliance=1`、`ConstForce=2`、`Contact=3`、`Search=4` | 工艺模式（切换中为目标模式） |
| `ForceErrorFlags` | `Overforce=1`、`ContactMiss=2`、`SearchTimeout=4` | `errorFlags` 位标志 |
| `ForceSearchPatternType` | `Lissajous`、`Spiral`、`Sine` | 法面搜索曲线 |

`HasForceErrorFlag(flags, ForceErrorFlags::Overforce)` 用于判断某一位。

### 2.2 单位

| 量 | 单位 |
|----|------|
| 力 / 力矩 | N / N·m |
| 刚度 | N/m、N·m/rad |
| 阻尼 | N·s/m、N·m·s/rad |
| 行程、深度、间隙、位移 | mm |
| 位姿平动 / 姿态 | mm / deg（RPY） |
| 时间 | ms |

六维数组顺序统一为 `[X, Y, Z, Rx, Ry, Rz]`；C++ 类型为 `ForceVector6 = std::array<double, 6>`，逐轴模式为 `ForceAxisModes = std::array<ForceAxisMode, 6>`。

---

## 3. 数据类型

### 3.1 参数结构

#### ForceCtrlInitParams

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `frame` | `ForceFrame` | `Tcp` | 力控坐标系 |
| `user_frame_rpy` | `std::optional<std::array<double,3>>` | 空 | 用户系姿态（deg）；`frame == User` 时必填，其它坐标系禁止传入 |
| `damping` | `std::optional<ForceVector6>` | 空 | 阻尼；省略用控制器默认 `[250,250,250,7.5,7.5,7.5]` |

#### ForceComplianceParams

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `axis_mode` | `ForceAxisModes` | 全 `Position` | 逐轴 `0`/`2`，至少一个非位置 |
| `stiffness` | `std::optional<ForceVector6>` | 空 | 柔顺轴刚度；省略用 `[800,800,800,50,50,50]` |

#### ForceConstForceParams

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `axis_mode` | `ForceAxisModes` | 全 `Position` | 逐轴 `0`/`1`/`2`，至少一个非位置 |
| `desired_force` | `ForceVector6` | 全 0 | 带符号期望力，仅力控轴生效 |
| `stiffness` | `std::optional<ForceVector6>` | 空 | 柔顺轴刚度 |
| `modulation_freq_hz` | `std::optional<ForceVector6>` | 空 | 叠加正弦力频率（Hz），0 = 不调制 |
| `modulation_amplitude` | `std::optional<ForceVector6>` | 空 | 叠加正弦力幅值（N / N·m） |

#### ForceContactParams

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `contact_axis` | `int` | 2 | 0 X / 1 Y / 2 Z |
| `contact_force` | `double` | 0 | 接触力（N，带符号，绝对值须大于 epsilon） |
| `axis_mode` | `std::optional<ForceAxisModes>` | 空 | 省略用 `[2,2,2,2,2,2]`，接触轴会被控制器覆盖为 `1` |
| `stiffness` | `std::optional<ForceVector6>` | 空 | 省略用 `[800,800,800,25,25,25]`，接触轴覆盖为 `0` |
| `max_travel` | `std::optional<double>` | 空 | 最大接触行程（mm，> 0）；省略用 200 |
| `timeout_ms` | `std::optional<double>` | 空 | 最大接触时间（ms，0 = 不限）；省略用 20000 |
| `contacted` | `std::optional<ForceParamTable>` | 空 | 接触后的参数表 |

`ForceParamTable`（`contacted` / `found`）：

| 字段 | 类型 | 说明 |
|------|------|------|
| `axis_mode` | `std::optional<ForceAxisModes>` | 逐轴 0/1/2 |
| `stiffness` | `std::optional<ForceVector6>` | 柔顺轴刚度 |
| `desired_force` | `std::optional<ForceVector6>` | 力控轴期望力 |

#### ForceSearchParams

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `hole_axis` | `int` | 2 | 0 X / 1 Y / 2 Z |
| `press_force` | `double` | 0 | 孔轴压紧力（N，带符号） |
| `axis_mode` | `std::optional<ForceAxisModes>` | 空 | 省略用 `[2,2,2,2,2,2]`；孔轴、法面轴会被控制器覆盖 |
| `stiffness` | `std::optional<ForceVector6>` | 空 | 省略用 `[400,400,400,25,25,25]`，孔轴覆盖为 `0` |
| `sink_depth` | `std::optional<double>` | 空 | 沉入深度判据（mm，> 0）；省略用 3 |
| `radial_gap` | `std::optional<double>` | 空 | 径向间隙判据（mm，<= 0 关闭）；省略用 0 |
| `radial_window_ms` | `std::optional<double>` | 空 | 径向判定窗长（ms，> 0）；省略用 1000 |
| `timeout_ms` | `std::optional<double>` | 空 | 最大搜索时间（ms，> 0）；省略用 15000 |
| `orient_search_axis` | `std::optional<int>` | 空 | 姿态搜索轴 0 Rx / 1 Ry / 2 Rz；省略用 2 |
| `orient_search_amp` | `std::optional<double>` | 空 | 姿态搜索幅值（N·m，0 = 关闭）；省略用 0 |
| `orient_search_freq` | `std::optional<double>` | 空 | 姿态搜索频率（Hz）；省略用 0.5 |
| `search_pattern` | `std::optional<ForceSearchPattern>` | 空 | 法面搜索曲线；省略用 lissajous 默认参数 |
| `found` | `std::optional<ForceParamTable>` | 空 | 落孔后的参数表 |

#### ForceSearchPattern

```cpp
struct ForceSearchPattern {
    ForceSearchPatternType type;

    // lissajous
    std::optional<double> amplitude;
    std::optional<double> freq_hz;
    std::optional<double> period;

    // spiral
    std::optional<double> amplitude_step_per_rev;
    std::optional<double> max_amplitude;
    std::optional<std::string> sweep;   // "hold" / "pingpong"

    // sine
    std::optional<ForceSineAxisPattern> u;
    std::optional<ForceSineAxisPattern> v;
};
```

推荐使用静态工厂：

```cpp
auto liss = Codroid::ForceSearchPattern::Lissajous(5.0, 1.0, 6.283);
auto spiral = Codroid::ForceSearchPattern::Spiral(0.5, 5.0, 1.0, "pingpong");
auto sine = Codroid::ForceSearchPattern::Sine();
```

| 曲线 | 字段 | 单位 | 默认 |
|------|------|------|------|
| lissajous | `amplitude` / `freq_hz` / `period` | N / Hz / s | 5 / 1 / 6.283 |
| spiral | `amplitude_step_per_rev` / `freq_hz` / `max_amplitude` / `sweep` | N/圈 / 圈/s / N / 字符串 | 1 / 0.5 / 5 / `"pingpong"` |
| sine | `u` / `v`（`ForceSineAxisPattern`） | 见字段 | u 偏置 3 N、v 相位 90° |

`ForceSineAxisPattern` 字段：`amplitude_slope`（N/s）、`amplitude_offset`（N）、`max_amplitude`（N）、`freq_hz`（Hz）、`phase_deg`（deg）。

#### ForceTuneParams

| 字段 | 类型 | 说明 |
|------|------|------|
| `stiffness` | `std::optional<ForceVector6>` | 刚度（逐轴 >= 0） |
| `damping` | `std::optional<ForceVector6>` | 阻尼（逐轴 > 0，修改后常驻） |
| `desired_force` | `std::optional<ForceVector6>` | 期望力（仅恒力模式生效） |
| `switch_time_ms` | `std::optional<double>` | 本次过渡时长（ms），省略用 250 |

#### ForceOverforceProtectionParams

| 字段 | 类型 | 说明 |
|------|------|------|
| `enable` | `std::optional<bool>` | 总开关，省略不变（初始 `true`） |
| `force_threshold` | `std::optional<ForceVector6>` | 各方向阈值（N / N·m），0 = 不监测 |
| `hold_ms` | `std::optional<double>` | 超阈持续时间（ms），0 = 立即触发 |

#### ForceDataHealthParams

| 字段 | 类型 | 说明 |
|------|------|------|
| `enable` | `std::optional<bool>` | 总开关，省略不变（初始 `true`） |
| `timeout_ms` | `std::optional<double>` | 数据更新超时（ms），初始 100 |
| `max_packet_loss_ratio` | `std::optional<double>` | 滑窗丢包率上限 [0,1]，初始 0.875 |
| `packet_loss_window` | `std::optional<int>` | 丢包统计窗长（周期数），初始 1000 |
| `force_saturation` | `std::optional<double>` | 力量程饱和阈值（N），< 1e-3 不检测 |
| `torque_saturation` | `std::optional<double>` | 力矩量程饱和阈值（N·m），< 1e-3 不检测 |

### 3.2 状态结构

#### ClientForceControlState（`GetForceState`）

| 字段 | 类型 | 说明 |
|------|------|------|
| `success` / `msg` | `bool` / `std::string` | 调用是否成功及失败原因 |
| `inited` | `bool` | 已调用 `InitForceCtrl` |
| `inited_mode_mask` | `uint32_t` | bit0 柔顺 / bit1 恒力 / bit2 接触 / bit3 搜孔 |
| `enabled` | `bool` | 已进入力控 |
| `state` | `ForceSessionState` | 会话状态 |
| `mode` | `ForceMode` | 当前/目标工艺模式 |
| `error_flags` | `unsigned` | `ForceErrorFlags` 位组合；非零时 `state == Error` |
| `last_error` | `int` | 最近一次异常退出的事件码 |
| `is_switching` | `bool` | 等于 `state == Switching` |
| `axis_mode` | `ForceAxisModes` | 当前表（切换中为目标表） |
| `valid` | `bool` | 外力数据是否有效 |
| `health` | `ForceHealth` | 数据健康状态 |
| `is_overforce` | `bool` | 是否过力 |
| `is_contact` / `contact_state` | `bool` / `int` | 与 `GetContactState` 相同 |
| `is_found` / `search_state` | `bool` / `int` | 与 `GetForceSearchState` 相同 |
| `wrench_tcp` / `wrench_base` | `ForceVector6` | 工具系 / 基座系外力 |
| `desired_wrench` | `ForceVector6` | 期望力（过渡期为插值值） |
| `track_error` | `ForceVector6` | 力跟踪误差 |
| `delta_pose` | `ForceVector6` | 叠加到规划位姿的修正（mm + 旋转矢量 deg） |

#### ClientContactState（`GetContactState`）

| 字段 | 类型 | 说明 |
|------|------|------|
| `success` / `msg` | `bool` / `std::string` | 力控未初始化时为 `false` |
| `contact_state` | `int` | `-2` 扎空 / `-1` 未启动 / `0` 已接触 / `1` 搜索中 |
| `is_contact` | `bool` | 等于 `contact_state == 0` |
| `contact_axis` | `int` | 0/1/2；非接触模式为 `-1` |
| `travel` | `double` | 沿按压方向的行程（mm） |
| `has_contact_pose` | `bool` | 是否解析到 `contactPose` |
| `contact_pose` | `ForceVector6` | 判定时刻的基座系位姿（mm + deg RPY） |

#### ClientForceSearchState（`GetForceSearchState`）

| 字段 | 类型 | 说明 |
|------|------|------|
| `success` / `msg` | `bool` / `std::string` | 力控未初始化时为 `false` |
| `search_state` | `int` | `-2` 超时 / `-1` 未启动 / `0` 已落孔 / `1` 按压中 / `2` 搜索中 |
| `is_found` | `bool` | 等于 `search_state == 0` |
| `hole_axis` | `int` | 0/1/2；非搜孔模式为 `-1` |
| `sink_depth` | `double` | 相对压紧基线的沉入量（mm） |
| `radial_displacement` | `double` | 法面内相对搜索原点的径向位移（mm） |
| `has_found_pose` | `bool` | 是否解析到 `foundPose` |
| `found_pose` | `ForceVector6` | 判定时刻的基座系位姿（mm + deg RPY） |

#### ClientForceCalibrationResult（`ForceCtrlZeroCalibration`）

| 字段 | 类型 | 说明 |
|------|------|------|
| `success` / `msg` | `bool` / `std::string` | 是否成功及失败原因 |
| `has_ext_wrench_after_tare` | `bool` | 是否解析到 `extWrenchAfterTare` |
| `ext_wrench_after_tare` | `ForceVector6` | 校准后的外力（世界系，N / N·m） |

`Ok()` 等价于 `success`。

---

## 4. 接口说明

所有接口的 `id` 参数为请求序号（默认 1）。返回值 `CommandResult::Ok()` 为 `true` 表示**已受理**；失败时 `error_msg` 包含控制器 `msg` 或框架错误。

### 4.1 零力校准

```cpp
ClientForceCalibrationResult ForceCtrlZeroCalibration(int calibrationTimeMs = 1000, int id = 1);
```

| 参数 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `calibrationTimeMs` | `int` | 1000 | 校准时长（ms，> 0） |
| `id` | `int` | 1 | 请求 ID |

- SDK 等待超时自动设为 `calibrationTimeMs + 5000` ms。
- 要求已配置六维力传感器、机器人静止、无外部接触、负载配置正确。
- 失败时可看 `msg`：无传感器 `16100`、未静止 `16101`、时长非法 `16103`、配置写入失败 `13835`。

### 4.2 初始化力控

```cpp
CommandResult InitForceCtrl(const ForceCtrlInitParams& params, int id = 1);
```

- 仅 `state == Disabled` 时受理。
- **会清空四种工艺模式已配置的参数表**，之后须重新 `Init*` 再 `Enable*`。
- `frame == User` 时必须提供 `user_frame_rpy`；其它坐标系传入该字段会在本地抛 `std::invalid_argument`。

### 4.3 配置工艺模式

```cpp
CommandResult InitCompliance(const ForceComplianceParams& params, int id = 1);
CommandResult InitConstForce(const ForceConstForceParams& params, int id = 1);
CommandResult InitContact(const ForceContactParams& params, int id = 1);
CommandResult InitForceSearch(const ForceSearchParams& params, int id = 1);
```

- 须先调用 `InitForceCtrl`。
- `state == Disabled` 时可配置任意模式；运行中（`state >= 10`）只能配置**当前未生效**的模式。
- 各模式至少需要一个非位置轴（`InitContact` / `InitForceSearch` 由控制器按接触轴/孔轴自动覆盖）。
- `contact_axis` / `hole_axis` 超出 0–2 时本地抛 `std::invalid_argument`。

### 4.4 进入 / 切换模式

```cpp
CommandResult EnableCompliance(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
CommandResult EnableConstForce(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
CommandResult EnableContact(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
CommandResult EnableForceSearch(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
```

| 参数 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `switchTimeMs` | `std::optional<int>` | 空 | 平滑窗口（ms）；空 = 控制器默认 200；0 = 立即切换（不建议） |

进入前提（首次进入时由控制器校验，`16111`）：

1. TCP 速度 < 1 mm/s（带速另报 `16110`）；
2. 机器人 `Ready`；
3. 模式为 `Auto` 或 `Remote`；
4. 非救援模式；
5. 无未清错误。

受理后 `state` 依次为 `Pending(1)` → `Switching(3)` → 目标模式 `10`–`13`。**不要**把 `success` 当作已生效。

### 4.5 运行中调参

```cpp
CommandResult TuneForceParams(const ForceTuneParams& params, int id = 1);
```

- 仅在柔顺（`state == 10`）或恒力（`state == 11`）模式受理；接触/搜孔及其它状态返回 `16121`。
- `success == true` 表示过渡已开始，过渡期间 `state` 为 `3`。
- `switch_time_ms < 0` 时本地抛 `std::invalid_argument`。

### 4.6 停止力控

```cpp
CommandResult StopForceCtrl(int smoothTimeMs = -1, int id = 1);
```

| 参数 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `smoothTimeMs` | `int` | -1 | 退出斜坡（ms）；`< 0` 时省略并使用控制器默认 300 |

- `Pending(1)`：撤销进入，直接回到 `Disabled(0)`。
- `Switching(3)` / `Error(4)` / `10`–`13`：受理，`state` 变为 `Stopping(2)`，斜坡结束后回到 `0`。
- `Disabled(0)`：返回 `"力控未启用"`。
- 轨迹正在执行时拒绝，须先停止运动。

### 4.7 状态获取

```cpp
ClientForceControlState GetForceState(int id = 1);
ClientContactState GetContactState(int id = 1);
ClientForceSearchState GetForceSearchState(int id = 1);
```

- 三条指令均无入参，只读快照，不改变会话。
- 力控未初始化时，`GetContactState` / `GetForceSearchState` 的 `success` 为 `false`；SDK **不**将其视为异常。
- 通信错误时 `success == false`、`msg` 为错误说明；`SetThrowOnCommandError(true)` 时抛 `CodroidCommandException`。

### 4.8 安全参数

```cpp
CommandResult SetOverforceProtection(const ForceOverforceProtectionParams& params, int id = 1);
CommandResult SetForceDataHealth(const ForceDataHealthParams& params, int id = 1);
```

- 两条指令都是**部分更新**：只改请求中出现的字段，未出现的保持原值。
- 任何状态均可调用，下一控制周期生效。

### 4.9 阻塞辅助

```cpp
int DoContact(double timeout_s = 60.0, double poll_interval_s = 0.1);
int DoForceSearch(double timeout_s = 60.0, double poll_interval_s = 0.1);
```

- `DoContact`：调用 `EnableContact` 后轮询 `GetForceState`，直到 `contact_state` 为 `0`（已接触）或 `-2`（扎空）；返回该值。
- `DoForceSearch`：调用 `EnableForceSearch` 后轮询，直到 `search_state` 为 `0`（落孔）或 `-2`（超时）；返回该值。
- 受理被拒绝、过力、通信失败或整体超时时抛 `CodroidException`。
- **会真实启动力控并可能带动机器人运动**，调用前须确认安全条件。

---

## 5. 状态机与错误

### 5.1 会话状态

```
                 enableX                       (切换走完)
 Disabled(0) ───────────▶ Pending(1) ───▶ Switching(3) ───────▶ 10 / 11 / 12 / 13
     ▲                        │  stop          ▲     ▲
     │                        └──────┐         │     └──enableX── 模式间切换
     │                               │         │
     └──────────── Stopping(2) ◀─────┴─────────┘
```

- `state >= 10`：模式已生效。
- `is_switching == true`（`state == 3`）：切换中，此时 `mode` 为目标模式。
- `state == 4`：错误态，看 `error_flags` / `last_error`。

### 5.2 错误标志

| 位 | 值 | 含义 | 清除方式 |
|----|----|------|----------|
| bit0 | 1 | 过力 | 力低于恢复比例后自动清除，`state` 回到过力前状态 |
| bit1 | 2 | 扎空（粘性） | 对应 `enableContact` 受理成功，或退出到 `Disabled` |
| bit2 | 4 | 搜孔超时（粘性） | 对应 `enableForceSearch` 受理成功，或退出到 `Disabled` |

粘性错误时可直接 `InitContact` / `InitForceSearch` 后重新 `Enable*` 原地重试，不必先 `StopForceCtrl`。过力与粘性位同时存在时按过力处理。

### 5.3 子状态

| `contact_state` | 含义 | `search_state` | 含义 |
|-----------------|------|----------------|------|
| `-2` | 扎空 | `-2` | 搜孔超时 |
| `-1` | 未启动 / 已退出 | `-1` | 未启动 / 已退出 |
| `0` | 已接触（`contacted` 表切换完成） | `0` | 已落孔（`found` 表切换完成） |
| `1` | 按压中 / 表切换中 | `1` | 按压中 |
| | | `2` | 法面搜索中 / 表切换中 |

---

## 6. 安全机制

以下监控默认开启：

- **过力保护**：进入力控后生效。超阈先保护性停止（`16109`，`Error` bit0）；持续不低于阈值达 `escalateMs` 则紧急停止（`16112`）并退出力控。
- **扎空**：`16108`，接触轴切位置模式并卸压，`Error` bit1（粘性）。
- **搜孔超时**：`16120`，孔轴保持力控、期望力与曲线力降到 0，`Error` bit2（粘性）。
- **搜孔共振**：`enableForceSearch` 受理时校验法面位移增益，超过配置阈值则拒绝。
- **输出限幅**：任务空间力/力矩模长限制。
- **数据健康**：超时、饱和、丢包或数值无效时退出力控并保位，事件 `16116`–`16119`。

---

## 7. 完整示例

见 `examples_client/09_force_control.cpp`（构建目标 `client_09_force_control`）。该示例对齐 Python SDK
`examples/16_force_control.py`，按力控工艺包 v1.2 分类演示四种工艺模式：

| 场景 | 说明 |
|------|------|
| `compliance` | 全轴导纳柔顺，关节往复运动 |
| `constant_force` | Z 轴恒力 2N，运行中在线调整到 5N、2N |
| `contact` | Z 向 5N 找面，X/Y 柔顺 |
| `search` | Z 向 5N 按压，法面螺旋搜索，沉入 15mm 判落孔 |

每个场景先做 1s 零力校准，再重新 `InitForceCtrl` 并配置对应模式，结束时退出力控；
全部演示结束后自动下电并退出远程。

```bash
client_09_force_control                        # 依次运行四种演示（会出力/按压）
client_09_force_control --demo compliance      # 只运行柔顺演示
client_09_force_control --demo contact search  # 可多选场景
client_09_force_control --robot 192.168.1.136  # 指定控制器 IP
```

恒力/接触/搜孔会让机器人出力或按压，运行前须确认工作空间安全；进入力控前 TCP
速度须接近 0，且机器人须处于可上使能、可远程控制状态。
