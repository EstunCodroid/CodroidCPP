/**
 * @file client.hpp
 * @brief 客户侧主入口 `CodroidClient`：TCP JSON 指令、IO/寄存器、点到点/路径运动、CRI 推送与实时控制会话。
 *
 * @par 单位与惯例（与 AGENTS.md 一致）
 * - 关节角：**度**；笛卡尔位姿 `[x,y,z,rx,ry,rz]`：**mm + 度**（固定欧拉 XYZ 外旋）。
 * - CRI 上行 UDP（308 字节）线上为 SI；本 SDK 在内部解析后，`ClientRealtimeState` 已为 **mm/度**。
 * - CRI **实时控制**下发（`StartCriControl` + `CriRealtimeDispatcher`）：周期须与 `durationMs` 一致（见 `cri_realtime_dispatcher.hpp`、`AGENTS.md` §6）。
 *
 * @par 固件要求
 * - 本 SDK **所有对外接口**均要求控制器固件 **≥ 2.3.3.43**（见 `MinControllerFirmware`）。
 *
 * @note 本头仅依赖标准库与 `CodroidExport.h`；Asio / nlohmann 留在实现编译单元，客户工程无需引入。
 */

#ifndef CODROID_SDK_CLIENT_HPP
#define CODROID_SDK_CLIENT_HPP

#include "Codroid/CodroidExport.h"
#include "Codroid/CodroidDefine.h"

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace Codroid {

/** @brief 单次 TCP 指令结果：`error_msg` 非空表示失败；`raw_json` 为完整响应 JSON 便于排查。 */
struct CommandResult {
    int id = 0;                 ///< 请求 id（与下发一致）
    std::string ty;             ///< 响应类型 / 路由
    std::string error_msg;      ///< 控制器 `err` 或本地错误说明；空表示成功
    std::string raw_json;       ///< 最近一次完整响应 JSON

    /** @brief 是否成功（`error_msg` 为空）。 */
    bool Ok() const noexcept { return error_msg.empty(); }
};

/**
 * @brief 阻塞运动等待参数（C# `MotionWaitOptions`）。
 * @note 用于 `MoveSync` / `MovJSync` / `MovLSync` / `MovCSync` / `MovCircleSync`。
 * @note v2.1.8：完成判定仅依据 CRI InMotion 标志，已移除容差字段。
 */
struct MotionWaitOptions {
    double timeout_s = 60.0;                        ///< 整体等待超时（秒）
    double poll_interval_s = 0.05;                  ///< CRI 轮询间隔（秒）
    double cri_stale_timeout_s = 0.5;               ///< CRI 数据过期判定（秒）
    int settled_samples = 3;                        ///< InMotion=false 连续稳定采样数
};

/**
 * @brief CRI 实时快照（与 `AGENTS.md` §2.3.4 对齐）：关节 **度**，TCP **mm+度**，速度 mm/s 与 °/s。
 * @note 须先 `Connect`/`ConnectRemoteAndSwitchOn` 并 `StartCriDataPush`；首帧到达前 `data_valid` 可能为 false。
 */
struct ClientRealtimeState {
    int64_t timestamp_ms = 0;
    bool data_valid = false;
    uint16_t status1_raw = 0;   ///< status1 原始 16 位（位语义见 AGENTS.md §2.3.2）
    uint16_t status2_raw = 0;   ///< 含 CRI 错误码高 8 位与实时控制模式位 0

    std::vector<double> joint_position;       ///< 关节位置，度
    std::vector<double> joint_velocity;       ///< 关节角速度，度/s
    std::vector<double> tcp_pose;             ///< [x,y,z,rx,ry,rz]，mm + 度
    std::vector<double> tcp_velocity;         ///< 线 mm/s，角 °/s
    double tcp_linear_velocity_mm_s = 0.0;
    std::vector<double> joint_output_torque;
    std::vector<double> joint_external_force;
    std::vector<double> external_axis_position; ///< 当前解析策略下可能为空

    bool project_running = false;
    bool project_stopped = false;
    bool project_paused = false;
    bool enabling = false;
    bool not_enabled = false;
    bool manual_mode = false;
    bool dragging = false;
    bool in_motion = false;
    bool collision_stopped = false;
    bool in_safety_position = false;
    bool has_alarm = false;
    bool simulation_mode = false;
    bool emergency_stop_pressed = false;
    bool rescue_mode = false;
    bool auto_mode = false;
    bool remote_mode = false;
    bool realtime_control_mode = false; ///< `StartCriControl` 生效后为 true（建议下发前轮询）
    uint8_t cri_error_code = 0;
};

/** @brief 单路 IO 读回：`type` 为控制器返回的类型字符串，`value` 为解析后的数值。 */
struct ClientIoInfo {
    std::string type;
    int port = 0;
    double value = 0.0;
};

/** @brief 寄存器一项：地址与值。 */
struct ClientRegisterInfo {
    int address = 0;
    double value = 0.0;
};

/** @brief 路径指令中的运动种类（与内部 `MoveType` 对应）。 */
enum class ClientMoveType {
    MovJ,       ///< 关节运动
    MovL,       ///< 直线（笛卡尔）
    MovC,       ///< 圆弧（经由中间点）
    MovCircle   ///< 整圆/多圈（`circle_num`）
};

using ClientJointPoint = JointPoint;
using ClientCartesianPoint = CartesianPoint;
/** @brief 路径段目标点，与 `MovePoint` 相同（`Robot/move` 的 targetPoint / middlePoint）。 */
using ClientMovePoint = MovePoint;

/**
 * @brief `Move` / `MovePath` 路径中的单段指令（对应 `MoveInstruction` + `ClientMoveType`）。
 * @note 推荐用静态工厂 `MovJ` / `MovL` / `MovC` / `MovCircle`，目标点传 `JointPoint` / `CartesianPoint`。
 */
struct ClientMoveInstruction {
    ClientMoveType type = ClientMoveType::MovJ;
    double speed = 60.0;
    double acceleration = 150.0;
    double blend = -1.0;
    double relative_blend = -1.0;
    int circle_num = 1;
    ClientMovePoint target;
    ClientMovePoint middle;
    std::vector<double> coor;
    std::vector<double> tool;

    static ClientMoveInstruction MovJ(ClientJointPoint target, double speed, double acceleration, double blend = -1.0) {
        ClientMoveInstruction inst;
        inst.type = ClientMoveType::MovJ;
        inst.speed = speed;
        inst.acceleration = acceleration;
        inst.blend = blend;
        inst.target = ClientMovePoint::Joint(std::move(target));
        return inst;
    }

    static ClientMoveInstruction MovJ(ClientCartesianPoint target, double speed, double acceleration, double blend = -1.0) {
        ClientMoveInstruction inst;
        inst.type = ClientMoveType::MovJ;
        inst.speed = speed;
        inst.acceleration = acceleration;
        inst.blend = blend;
        inst.target = ClientMovePoint::Cartesian(std::move(target));
        return inst;
    }

    static ClientMoveInstruction MovL(ClientCartesianPoint target, double speed, double acceleration, double blend = -1.0) {
        ClientMoveInstruction inst;
        inst.type = ClientMoveType::MovL;
        inst.speed = speed;
        inst.acceleration = acceleration;
        inst.blend = blend;
        inst.target = ClientMovePoint::Cartesian(std::move(target));
        return inst;
    }

    static ClientMoveInstruction MovL(ClientJointPoint target, double speed, double acceleration, double blend = -1.0) {
        ClientMoveInstruction inst;
        inst.type = ClientMoveType::MovL;
        inst.speed = speed;
        inst.acceleration = acceleration;
        inst.blend = blend;
        inst.target = ClientMovePoint::Joint(std::move(target));
        return inst;
    }

    static ClientMoveInstruction MovC(ClientCartesianPoint middle, ClientCartesianPoint target, double speed,
                                    double acceleration, double blend = -1.0) {
        ClientMoveInstruction inst;
        inst.type = ClientMoveType::MovC;
        inst.speed = speed;
        inst.acceleration = acceleration;
        inst.blend = blend;
        inst.middle = ClientMovePoint::Cartesian(std::move(middle));
        inst.target = ClientMovePoint::Cartesian(std::move(target));
        return inst;
    }

    static ClientMoveInstruction MovCircle(ClientCartesianPoint middle, ClientCartesianPoint target, int circle_num,
                                           double speed, double acceleration, double blend = -1.0) {
        ClientMoveInstruction inst;
        inst.type = ClientMoveType::MovCircle;
        inst.circle_num = circle_num;
        inst.speed = speed;
        inst.acceleration = acceleration;
        inst.blend = blend;
        inst.middle = ClientMovePoint::Cartesian(std::move(middle));
        inst.target = ClientMovePoint::Cartesian(std::move(target));
        return inst;
    }
};

/** @brief 主题推送一帧：`ty` 为主题类型；`db_json` 为 `db` 子树的 JSON 字符串；`raw_json` 为整帧。 */
struct ClientPublishNotification {
    std::string ty;
    std::string db_json;
    std::string raw_json;
};

// ============================================================================
// 力控
// ============================================================================
//
// 单位：力/力矩 N / N·m；刚度 N/m、N·m/rad；阻尼 N·s/m、N·m·s/rad；
// 行程/深度/间隙 mm；位姿 mm + deg（RPY）；时间 ms。
// 六维数组顺序均为 `[X, Y, Z, Rx, Ry, Rz]`。

/** @brief 力控坐标系（`initForceCtrl.frame`）。 */
enum class ForceFrame : int {
    Tcp = 0,    ///< 工具坐标系
    User = 1,   ///< 用户坐标系（须同时给出 `userFrameRpy`）
    World = 2   ///< 世界/基座坐标系
};

/** @brief 逐轴力控模式（`axisMode[]` 元素）。 */
enum class ForceAxisMode : int {
    Position = 0,  ///< 位置：不参与力控，透传规划位姿
    Force = 1,     ///< 力：恒力跟踪，刚度恒为 0，取 `desiredForce`
    Compliant = 2  ///< 柔顺：虚拟弹簧，取 `stiffness`，期望力为 0
};

/** @brief 外力数据健康状态（`getForceState.health`）。 */
enum class ForceHealth : int {
    Ok = 0,          ///< 正常
    Invalid = 1,     ///< 数值无效
    Timeout = 2,     ///< 数据更新超时
    Saturated = 3,   ///< 量程饱和
    PacketLoss = 4   ///< 丢包率超限
};

/** @brief 力控会话状态（`getForceState.state`）：非模式态 0–4，模式态 10–13。 */
enum class ForceSessionState : int {
    Disabled = 0,    ///< 未进入
    Pending = 1,     ///< 进入中（已受理，尚未完成）
    Stopping = 2,    ///< 退出中
    Switching = 3,   ///< 模式切换中（`mode` 为目标模式）
    Error = 4,       ///< 错误态（看 `errorFlags`）
    Compliance = 10, ///< 柔顺模式生效
    ConstForce = 11, ///< 恒力模式生效
    Contact = 12,    ///< 接触模式生效
    Search = 13      ///< 搜孔模式生效
};

/** @brief 力控工艺模式（`getForceState.mode`）；切换中为目标模式。 */
enum class ForceMode : int {
    None = 0,
    Compliance = 1,
    ConstForce = 2,
    Contact = 3,
    Search = 4
};

/** @brief 力控错误标志（`getForceState.errorFlags`）；非零时 `state == Error`。 */
enum class ForceErrorFlags : unsigned {
    None = 0u,
    Overforce = 1u << 0,     ///< 过力（解除后自动清除）
    ContactMiss = 1u << 1,   ///< 扎空（粘性，需重新 enableContact）
    SearchTimeout = 1u << 2  ///< 搜孔超时（粘性，需重新 enableForceSearch）
};

/** @brief 判断 `errorFlags` 是否包含某一位。 */
inline constexpr bool HasForceErrorFlag(unsigned flags, ForceErrorFlags flag) noexcept {
    return (flags & static_cast<unsigned>(flag)) != 0u;
}

/** @brief 六维力/力矩数组，顺序 `[X, Y, Z, Rx, Ry, Rz]`（N / N·m）。 */
using ForceVector6 = std::array<double, 6>;
/** @brief 六轴模式数组，顺序 `[X, Y, Z, Rx, Ry, Rz]`。 */
using ForceAxisModes = std::array<ForceAxisMode, 6>;

/** @brief `initForceCtrl` 参数。 */
struct ForceCtrlInitParams {
    ForceFrame frame = ForceFrame::Tcp;                     ///< 力控坐标系
    std::optional<std::array<double, 3>> user_frame_rpy;    ///< 用户系姿态（deg）；`frame == User` 时必填
    std::optional<ForceVector6> damping;                    ///< 阻尼；省略用控制器默认 `[250,250,250,7.5,7.5,7.5]`
};

/** @brief 接触/落孔后的力控参数表（`initContact.contacted`、`initForceSearch.found`）。 */
struct ForceParamTable {
    std::optional<ForceAxisModes> axis_mode;      ///< 逐轴 0/1/2
    std::optional<ForceVector6> stiffness;        ///< 柔顺轴刚度
    std::optional<ForceVector6> desired_force;    ///< 力控轴期望力（带符号）
};

/** @brief `initCompliance` 参数。 */
struct ForceComplianceParams {
    ForceAxisModes axis_mode{};                   ///< 逐轴 `0`/`2`，至少一个非位置
    std::optional<ForceVector6> stiffness;        ///< 柔顺轴刚度；省略用 `[800,800,800,50,50,50]`
};

/** @brief `initConstForce` 参数。 */
struct ForceConstForceParams {
    ForceAxisModes axis_mode{};                   ///< 逐轴 `0`/`1`/`2`，至少一个非位置
    ForceVector6 desired_force{};                 ///< 期望力（带符号）；仅力控轴生效
    std::optional<ForceVector6> stiffness;        ///< 柔顺轴刚度
    std::optional<ForceVector6> modulation_freq_hz;    ///< 叠加正弦力频率（Hz），0 = 不调制
    std::optional<ForceVector6> modulation_amplitude;  ///< 叠加正弦力幅值（N / N·m）
};

/** @brief `initContact` 参数。 */
struct ForceContactParams {
    int contact_axis = 2;                         ///< 接触轴：0 X / 1 Y / 2 Z
    double contact_force = 0.0;                   ///< 接触力（N，带符号，指向工件为负）
    std::optional<ForceAxisModes> axis_mode;      ///< 接触阶段逐轴模式；省略用 `[2,2,2,2,2,2]`（接触轴覆盖为 1）
    std::optional<ForceVector6> stiffness;        ///< 接触阶段刚度；省略用 `[800,800,800,25,25,25]`（接触轴覆盖为 0）
    std::optional<double> max_travel;             ///< 最大接触行程（mm，> 0）；省略用 200
    std::optional<double> timeout_ms;             ///< 最大接触时间（ms，0 = 不限）；省略用 20000
    std::optional<ForceParamTable> contacted;     ///< 接触后的参数表
};

/** @brief 搜孔法面力-时间曲线类型（`searchPattern.type`）。 */
enum class ForceSearchPatternType {
    Lissajous,  ///< "lissajous"
    Spiral,     ///< "spiral"
    Sine        ///< "sine"
};

/** @brief `searchPattern.sine` 单个方向（u / v）参数。 */
struct ForceSineAxisPattern {
    std::optional<double> amplitude_slope;   ///< 幅值斜率（N/s，>= 0）
    std::optional<double> amplitude_offset;  ///< 幅值偏置（N，>= 0）
    std::optional<double> max_amplitude;     ///< 幅值上限（N，>= 0）
    std::optional<double> freq_hz;           ///< 频率（Hz）
    std::optional<double> phase_deg;         ///< 相位（deg）
};

/** @brief 搜孔法面力-时间搜索曲线（`initForceSearch.searchPattern`）。 */
struct ForceSearchPattern {
    ForceSearchPatternType type = ForceSearchPatternType::Lissajous;

    // lissajous
    std::optional<double> amplitude;              ///< 幅值（N，> 0）
    std::optional<double> freq_hz;                ///< 频率（Hz，> 0）
    std::optional<double> period;                 ///< 周期（s，> 0）

    // spiral
    std::optional<double> amplitude_step_per_rev; ///< 每圈幅值增量（N/圈，> 0）
    std::optional<double> max_amplitude;          ///< 幅值上限（N，> 0）
    std::optional<std::string> sweep;             ///< `"hold"` / `"pingpong"`

    // sine
    std::optional<ForceSineAxisPattern> u;
    std::optional<ForceSineAxisPattern> v;

    /** @brief 李萨如曲线（控制器默认：amplitude 5 N、freqHz 1 Hz、period 6.283 s）。 */
    static ForceSearchPattern Lissajous(double amplitude = 5.0, double freq_hz = 1.0, double period = 6.283) {
        ForceSearchPattern p;
        p.type = ForceSearchPatternType::Lissajous;
        p.amplitude = amplitude;
        p.freq_hz = freq_hz;
        p.period = period;
        return p;
    }

    /** @brief 螺旋曲线（控制器默认：freqHz 0.5、maxAmplitude 5、amplitudeStepPerRev 1、sweep "pingpong"）。 */
    static ForceSearchPattern Spiral(double freq_hz = 0.5, double max_amplitude = 5.0,
                                     double amplitude_step_per_rev = 1.0, std::string sweep = "pingpong") {
        ForceSearchPattern p;
        p.type = ForceSearchPatternType::Spiral;
        p.freq_hz = freq_hz;
        p.max_amplitude = max_amplitude;
        p.amplitude_step_per_rev = amplitude_step_per_rev;
        p.sweep = std::move(sweep);
        return p;
    }

    /** @brief 正弦双轴曲线；未设置的字段补控制器默认值（u 偏置 3 N、v 相位 90°）。 */
    static ForceSearchPattern Sine(ForceSineAxisPattern u = {}, ForceSineAxisPattern v = {}) {
        auto fill_defaults = [](ForceSineAxisPattern& s, double phase_deg) {
            if (!s.amplitude_slope) s.amplitude_slope = 0.0;
            if (!s.amplitude_offset) s.amplitude_offset = 3.0;
            if (!s.max_amplitude) s.max_amplitude = 5.0;
            if (!s.freq_hz) s.freq_hz = 1.0;
            if (!s.phase_deg) s.phase_deg = phase_deg;
        };
        fill_defaults(u, 0.0);
        fill_defaults(v, 90.0);

        ForceSearchPattern p;
        p.type = ForceSearchPatternType::Sine;
        p.u = std::move(u);
        p.v = std::move(v);
        return p;
    }
};

/** @brief `initForceSearch` 参数。 */
struct ForceSearchParams {
    int hole_axis = 2;                            ///< 孔轴：0 X / 1 Y / 2 Z
    double press_force = 0.0;                     ///< 孔轴压紧力（N，带符号）
    std::optional<ForceAxisModes> axis_mode;      ///< 逐轴模式；省略用 `[2,2,2,2,2,2]`（孔轴覆盖为 1）
    std::optional<ForceVector6> stiffness;        ///< 刚度；省略用 `[400,400,400,25,25,25]`（孔轴覆盖为 0）
    std::optional<double> sink_depth;             ///< 沉入深度判据（mm，> 0）；省略用 3
    std::optional<double> radial_gap;             ///< 径向间隙判据（mm，<= 0 关闭）；省略用 0
    std::optional<double> radial_window_ms;       ///< 径向判定窗长（ms，> 0）；省略用 1000
    std::optional<double> timeout_ms;             ///< 最大搜索时间（ms，> 0）；省略用 15000
    std::optional<int> orient_search_axis;        ///< 姿态搜索轴：0 Rx / 1 Ry / 2 Rz；省略用 2
    std::optional<double> orient_search_amp;      ///< 姿态搜索幅值（N·m，0 = 关闭）；省略用 0
    std::optional<double> orient_search_freq;     ///< 姿态搜索频率（Hz，> 0）；省略用 0.5
    std::optional<ForceSearchPattern> search_pattern; ///< 法面搜索曲线；省略用 lissajous 默认参数
    std::optional<ForceParamTable> found;         ///< 落孔后的参数表
};

/** @brief `tuneForceParams` 参数：只改出现的字段，`switchTimeMs` 默认 250 ms。 */
struct ForceTuneParams {
    std::optional<ForceVector6> stiffness;        ///< 刚度（N/m、N·m/rad，逐轴 >= 0）
    std::optional<ForceVector6> damping;          ///< 阻尼（N·s/m、N·m·s/rad，逐轴 > 0，修改后常驻）
    std::optional<ForceVector6> desired_force;    ///< 期望力（仅恒力模式生效）
    std::optional<double> switch_time_ms;         ///< 本次过渡时长（ms），省略用 250
};

/** @brief `setOverforceProtection` 参数：部分更新，只改出现的字段。 */
struct ForceOverforceProtectionParams {
    std::optional<bool> enable;                   ///< 总开关；省略不变（初始 true）
    std::optional<ForceVector6> force_threshold;  ///< 各方向阈值（N / N·m），0 = 不监测
    std::optional<double> hold_ms;                ///< 超阈持续时间（ms），0 = 立即触发
};

/** @brief `setForceDataHealth` 参数：部分更新，只改出现的字段。 */
struct ForceDataHealthParams {
    std::optional<bool> enable;                   ///< 总开关；省略不变（初始 true）
    std::optional<double> timeout_ms;             ///< 数据更新超时（ms）；省略不变（初始 100）
    std::optional<double> max_packet_loss_ratio;  ///< 滑窗丢包率上限，[0, 1]；初始 0.875
    std::optional<int> packet_loss_window;        ///< 丢包统计窗长（周期数）；初始 1000
    std::optional<double> force_saturation;       ///< 力量程饱和阈值（N），< 1e-3 不检测
    std::optional<double> torque_saturation;      ///< 力矩量程饱和阈值（N·m），< 1e-3 不检测
};

/** @brief 零力校准结果（`forceCtrlZeroCalibration`）。 */
struct ClientForceCalibrationResult {
    bool success = false;                   ///< `db.success`
    std::string msg;                        ///< 失败原因（`db.msg` 或本地/框架错误）
    bool has_ext_wrench_after_tare = false; ///< 是否解析到 `extWrenchAfterTare`
    ForceVector6 ext_wrench_after_tare{};   ///< 校准后的外力（世界系，N / N·m），无接触时应接近 0

    bool Ok() const noexcept { return success; }
};

/** @brief `getForceState` 快照。 */
struct ClientForceControlState {
    bool success = false;                            ///< 调用是否成功（业务失败/通信失败为 false）
    std::string msg;                                 ///< 失败原因
    bool inited = false;                             ///< 已调用 `initForceCtrl`
    uint32_t inited_mode_mask = 0;                   ///< 已配表：bit0 柔顺 / bit1 恒力 / bit2 接触 / bit3 搜孔
    bool enabled = false;                            ///< 已进入力控
    ForceSessionState state = ForceSessionState::Disabled; ///< 会话状态
    ForceMode mode = ForceMode::None;                ///< 当前/目标工艺模式（切换中为目标）
    unsigned error_flags = 0;                        ///< `ForceErrorFlags` 位组合；非零时 `state == Error`
    int last_error = 0;                              ///< 最近一次异常退出的事件码
    bool is_switching = false;                       ///< 等于 `state == Switching`
    ForceAxisModes axis_mode{ForceAxisMode::Position, ForceAxisMode::Position, ForceAxisMode::Position,
                             ForceAxisMode::Position, ForceAxisMode::Position, ForceAxisMode::Position};
    bool valid = false;                              ///< 外力数据是否有效
    ForceHealth health = ForceHealth::Ok;            ///< 数据健康状态
    bool is_overforce = false;                       ///< 是否过力
    bool is_contact = false;                         ///< 是否已接触
    int contact_state = -1;                          ///< 接触子状态：-2 / -1 / 0 / 1
    bool is_found = false;                           ///< 是否已落孔
    int search_state = -1;                           ///< 搜孔子状态：-2 / -1 / 0 / 1 / 2
    ForceVector6 wrench_tcp{};                       ///< 工具系外力（N / N·m）
    ForceVector6 wrench_base{};                      ///< 基座系外力（N / N·m）
    ForceVector6 desired_wrench{};                   ///< 期望力（过渡期为插值值）
    ForceVector6 track_error{};                      ///< 力跟踪误差
    ForceVector6 delta_pose{};                       ///< 叠加到规划位姿的修正（基座系，mm + 旋转矢量 deg）
};

/** @brief `getContactState` 快照。 */
struct ClientContactState {
    bool success = false;          ///< 调用是否成功；力控未初始化时控制器返回 false
    std::string msg;               ///< 失败原因
    int contact_state = -1;        ///< -2 扎空 / -1 未启动 / 0 已接触 / 1 搜索中
    bool is_contact = false;       ///< 等于 `contact_state == 0`
    int contact_axis = -1;         ///< 0/1/2；非接触模式为 -1
    double travel = 0.0;           ///< 沿按压方向的行程（mm）
    bool has_contact_pose = false; ///< 是否解析到 `contactPose`（仅 `contact_state == 0` 后存在）
    ForceVector6 contact_pose{};   ///< 判定时刻的基座系位姿（mm + deg RPY）
};

/** @brief `getForceSearchState` 快照。 */
struct ClientForceSearchState {
    bool success = false;             ///< 调用是否成功；力控未初始化时控制器返回 false
    std::string msg;                  ///< 失败原因
    int search_state = -1;            ///< -2 超时 / -1 未启动 / 0 已落孔 / 1 按压中 / 2 搜索中
    bool is_found = false;            ///< 等于 `search_state == 0`
    int hole_axis = -1;               ///< 0/1/2；非搜孔模式为 -1
    double sink_depth = 0.0;          ///< 相对压紧基线的沉入量（mm）
    double radial_displacement = 0.0; ///< 法面内相对搜索原点的径向位移（mm）
    bool has_found_pose = false;      ///< 是否解析到 `foundPose`（仅 `search_state == 0` 后存在）
    ForceVector6 found_pose{};        ///< 判定时刻的基座系位姿（mm + deg RPY）
};

/**
 * @brief 订阅句柄：析构或 `Dispose()` 后停止本地分发（不向控制器发退订）；断线后须重连并重新订阅。
 */
class CODROID_API ClientPublishSubscription {
public:
    ClientPublishSubscription();
    ~ClientPublishSubscription();

    ClientPublishSubscription(const ClientPublishSubscription&) = delete;
    ClientPublishSubscription& operator=(const ClientPublishSubscription&) = delete;
    ClientPublishSubscription(ClientPublishSubscription&&) noexcept;
    ClientPublishSubscription& operator=(ClientPublishSubscription&&) noexcept;

    /** @brief 提前结束订阅（与析构效果类似）。 */
    void Dispose();
    /** @brief 是否仍绑定有效内部资源。 */
    bool IsValid() const noexcept;

private:
    class Impl;
    explicit ClientPublishSubscription(std::unique_ptr<Impl> impl);

    std::unique_ptr<Impl> impl_;

    friend class CodroidClient;
};

/**
 * @brief 对外门面：连接、模式、IO、寄存器、运动、CRI、主题订阅。
 * @note 详见 `examples_client/` 与 README；异常模式见 `SetThrowOnCommandError`。
 */
class CODROID_API CodroidClient {
public:
    CodroidClient();
    ~CodroidClient();

    CodroidClient(const CodroidClient&) = delete;
    CodroidClient& operator=(const CodroidClient&) = delete;
    CodroidClient(CodroidClient&&) noexcept;
    CodroidClient& operator=(CodroidClient&&) noexcept;

    /** @brief 生成下一个单调递增请求 id（多线程发令时勿重复）。 */
    int NextRequestId();

    /** @brief 建立 TCP（默认 9001），不切模式、不自动上电。 */
    bool Connect(const std::string& ip, int port = 9001);
    /**
     * @brief 连接并执行与 C# 一致的远程上电/模式切换；`local_ip` 非空时用于 `StartCriDataPush` 绑定本机 UDP。
     */
    bool ConnectRemoteAndSwitchOn(const std::string& ip, int port = 9001, std::string local_ip = {});
    /** @brief 断开 TCP，停止 CRI 相关线程与缓存。 */
    void Disconnect();

    /** @brief 上电使能类指令封装，@p id 为请求序号。 */
    CommandResult SwitchOn(int id = 1);
    CommandResult SwitchOff(int id = 1);
    CommandResult ToManual(int id = 1);
    CommandResult ToAuto(int id = 1);
    CommandResult ToRemote(int id = 1);
    CommandResult ClearSystemError(int id = 1);

    /** @brief 读数字量输入（端口 @p port）。 */
    int GetDi(int port, int id = 1);
    int GetDo(int port, int id = 1);
    double GetAi(int port, int id = 1);
    double GetAo(int port, int id = 1);
    CommandResult SetDo(int port, int value, int id = 1);
    CommandResult SetAo(int port, double value, int id = 1);

    double GetRegisterValue(int address, int id = 1);
    std::vector<ClientRegisterInfo> GetRegisterValues(const std::vector<int>& addresses, int id = 1);
    CommandResult SetRegisterValue(int address, double value, int id = 1);

    CommandResult SetManualMoveRate(int pct, int id = 1);
    CommandResult SetAutoMoveRate(int pct, int id = 1);
    CommandResult SetCollisionSensitivity(int sensitivity, int id = 1);
    /** @brief 运行时切换当前负载（`Robot/setPayload`）。 */
    CommandResult SetPayload(int payloadId, int id = 1);

    // --- 19.2~19.7 机器人设置（协议 2.2.9：getTools/setTools/getCoordinates/setCoordinates 等）---
    // 工具/用户坐标系单槽位写入：**1~15**；默认编号与当前坐标系切换：**0~15**。
    // 协议 2.2.9 未定义负载表读写与默认负载接口，相关方法返回失败。

    /** @brief 工具/负载/用户坐标系单帧（x,y,z,a,b,c）。 */
    struct ClientRobotFrame {
        int id = 0;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double a = 0.0;
        double b = 0.0;
        double c = 0.0;
    };

    /** @brief 负载坐标系单帧（m, mx, my, mz）。 */
    struct ClientRobotPayload {
        int id = 0;
        double m = 0.0;
        double mx = 0.0;
        double my = 0.0;
        double mz = 0.0;
    };

    /**
     * @brief `Robot/getTools` + `Robot/getCoordinates` 快照；失败时 `valid` 为 false（未开抛错模式）。
     * @note 协议 2.2.9 未定义负载表读取，`payload` 为空、`default_payload_id` 与 `max_payload` 为 0。
     */
    struct ClientRobotParameters {
        bool valid = false;
        int default_tool_id = 0;
        int default_payload_id = 0;
        int default_coordinate_id = 0;
        double max_payload = 0.0;
        std::vector<ClientRobotFrame> tool;
        std::vector<ClientRobotPayload> payload;
        std::vector<ClientRobotFrame> coordinate;
    };

    /** @brief 读取工具表与用户坐标系列表（`Robot/getTools` + `Robot/getCoordinates`）。 */
    ClientRobotParameters GetRobotParameters(int id = 1);

    /** @brief 已废弃：协议 2.2.9 未定义默认负载接口，调用返回失败。 */
    CommandResult SetDefaultPayloadId(int payloadId, int id = 1);
    /** @brief 设置默认工具坐标系编号（`Robot/setDefaultTool`，0~15）。 */
    CommandResult SetDefaultToolId(int toolId, int id = 1);
    /** @brief 设置默认用户坐标系编号（`Robot/setDefaultCoordinate`，0~15）。 */
    CommandResult SetDefaultUserCoordinateId(int coordinateId, int id = 1);

    /** @brief 写入工具坐标系（与控制器当前 16 槽位合并后 `Robot/setTools`）。 */
    CommandResult SaveToolFrames(const std::vector<ClientRobotFrame>& frames, int id = 1);
    /** @brief 修改单个工具坐标系（`getTools` 合并后 `setTools`；@p frame_id 为 1~15）。 */
    CommandResult SetToolFrame(int frame_id, const ClientRobotFrame& frame, int id = 1);

    /** @brief 已废弃：协议 2.2.9 未定义负载表写入接口，调用返回失败。 */
    CommandResult SavePayloadFrames(const std::vector<ClientRobotPayload>& frames, int id = 1);
    /** @brief 已废弃：协议 2.2.9 未定义负载表写入接口，调用返回失败。 */
    CommandResult SetPayloadFrame(int frame_id, const ClientRobotPayload& frame, int id = 1);

    /** @brief 修改单个用户坐标系（`getCoordinates` 合并后 `setCoordinates`；@p frame_id 为 1~15）。 */
    CommandResult SetUserCoordinateFrame(int frame_id, const ClientRobotFrame& frame, int id = 1);

    /** @brief 关节运动到关节目标（度）。 */
    CommandResult MovJ(const ClientJointPoint& target, double speed, double acceleration,
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /** @brief 关节运动到笛卡尔目标（mm+度）；@p target.rj 建议填当前关节参考。 */
    CommandResult MovJ(const ClientCartesianPoint& target, double speed, double acceleration,
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /** @brief 关节运动；@p target 须为 `ClientMovePoint::Joint` 或 `Cartesian`。 */
    CommandResult MovJ(const ClientMovePoint& target, double speed, double acceleration,
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /** @brief 直线运动到笛卡尔目标（mm+度）。 */
    CommandResult MovL(const ClientCartesianPoint& target, double speed, double acceleration,
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /** @brief 直线运动到关节目标（度）。 */
    CommandResult MovL(const ClientJointPoint& target, double speed, double acceleration,
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /** @brief 直线运动；@p target 须为 `ClientMovePoint::Joint` 或 `Cartesian`。 */
    CommandResult MovL(const ClientMovePoint& target, double speed, double acceleration,
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /** @brief 圆弧：中间点与目标点均为笛卡尔（mm+度）。 */
    CommandResult MovC(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                       double speed, double acceleration,
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /** @brief 整圆/多圈：中间点、目标点为笛卡尔（mm+度）。 */
    CommandResult MovCircle(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                            int circle_num, double speed, double acceleration,
                            double blend = -1, double relativeBlend = -1,
                            const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
    /**
     * @brief 多段路径 `Robot/move`：按顺序执行 @p path 中各 `ClientMoveInstruction`。
     * @note 与 C# `Move` 对齐；等价于 `MovePath`。
     */
    CommandResult Move(const std::vector<ClientMoveInstruction>& path, int id = 1);
    /** @brief 同 `Move`（保留别名）。 */
    CommandResult MovePath(const std::vector<ClientMoveInstruction>& path, int id = 1);
    CommandResult PauseRobotMotion(int id = 1);
    CommandResult ResumeRobotMotion(int id = 1);
    /** @brief 停止运动（`Robot/stop`）；阻塞 @p time + 255 ms 后返回。
     *  @param time 停止（减速）时间，单位毫秒，随指令下发控制器。
     *  @param id 请求 ID。 */
    CommandResult StopRobotMove(int time = 0, int id = 1);

    // --- 11b. 阻塞式运动（Sync Motion，对齐 C#）---

    /** @brief 阻塞式路径执行，等待 CRI 确认最后一段到达目标。 */
    bool MoveSync(const std::vector<ClientMoveInstruction>& path, const MotionWaitOptions& wait = {});
    /** @brief 阻塞式关节运动到关节目标。 */
    bool MovJSync(const ClientJointPoint& target, double speed, double acc,
                  const MotionWaitOptions& wait = {},
                  double blend = -1, double relativeBlend = -1,
                  const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
    /** @brief 阻塞式关节运动到笛卡尔目标。 */
    bool MovJSync(const ClientCartesianPoint& target, double speed, double acc,
                  const MotionWaitOptions& wait = {},
                  double blend = -1, double relativeBlend = -1,
                  const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
    /** @brief 阻塞式直线运动到笛卡尔目标。 */
    bool MovLSync(const ClientCartesianPoint& target, double speed, double acc,
                  const MotionWaitOptions& wait = {},
                  double blend = -1, double relativeBlend = -1,
                  const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
    /** @brief 阻塞式直线运动到关节目标。 */
    bool MovLSync(const ClientJointPoint& target, double speed, double acc,
                  const MotionWaitOptions& wait = {},
                  double blend = -1, double relativeBlend = -1,
                  const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
    /** @brief 阻塞式圆弧运动。 */
    bool MovCSync(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                  double speed, double acc, const MotionWaitOptions& wait = {},
                  double blend = -1, double relativeBlend = -1,
                  const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
    /** @brief 阻塞式整圆运动。 */
    bool MovCircleSync(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                       int circle_num, double speed, double acc, const MotionWaitOptions& wait = {},
                       double blend = -1, double relativeBlend = -1,
                       const std::vector<double>& coor = {}, const std::vector<double>& tool = {});

    // --- 11.4 MoveTo ---

    /** @brief MoveTo 预设/规划运动。 */
    CommandResult MoveTo(const MoveToParams& params, int id = 1);
    /** @brief MoveTo 心跳（每 ≥500ms 调用一次）。 */
    CommandResult MoveToHeartbeat(int id = 1);
    /** @brief 停止 MoveTo 运动（发送 type=-1）。 */
    CommandResult StopMoveTo(int id = 1);

    // --- 11.3 Jog ---

    /** @brief 点动。 */
    CommandResult Jog(const JogParams& params, int id = 1);
    /** @brief 停止点动。 */
    CommandResult StopJog(int id = 1);
    /** @brief 点动心跳（每 ≥500ms 调用一次）。 */
    CommandResult JogHeartbeat(int id = 1);

    /**
     * @brief 请求 CRI 状态 UDP 推送到本机 @p udpIp:@p udpPort（载荷 308 字节，周期等默认与 C# 一致）。
     */
    CommandResult StartCriDataPush(const std::string& udpIp, int udpPort, int id = 1);
    CommandResult StopCriDataPush(int id = 1);
    CommandResult StopCriDataPush(const std::string& udpIp, int udpPort, int id = 1);
    /**
     * @brief 启动实时控制会话：@p durationMs 为控制周期（ms），须与后续 `CriRealtimeDispatcher::SendTrajectory` 的 period 一致。
     * @param filterType 滤波类型（0~3）；@p startBuffer 起始缓冲。
     */
    CommandResult StartCriControl(int filterType, int durationMs, int startBuffer, int id = 1);
    CommandResult StopCriControl(int id = 1);

    /** @brief 本机为 CRI 推送绑定的 UDP 监听端口（未启动推送时可能为 0）。 */
    int GetCriUdpListenPort() const;
    /** @brief 线程安全快照，字段单位见 `ClientRealtimeState`。 */
    ClientRealtimeState GetRobotRealtimeState() const;
    /** @brief 每次收到 CRI 帧时回调（在内部接收路径上触发，避免长时间阻塞）。 */
    void SetCriDataReceived(std::function<void(const ClientRealtimeState&)> cb);
    /**
     * @brief 阻塞等待第一个 CRI 数据帧到达。
     * @param timeout_s 最大等待秒数，默认 5.0。
     * @note 调用 `*Sync` 阻塞运动方法前，须确保 CRI 数据已开始推送。
     */
    void WaitForCriData(double timeout_s = 5.0);

    // --- 12. 模式控制（对齐 C#）---

    /** @brief 先切自动再切手动（Auto → Manual）。 */
    CommandResult EnterManualModeViaAuto(int id = 1);
    /** @brief 先切自动再切远程（Auto → Remote）。 */
    CommandResult EnterRemoteModeViaAuto(int id = 1);
    /** @brief 进入仿真模式。 */
    CommandResult ToSimulation(int id = 1);
    /** @brief 进入实机模式。 */
    CommandResult ToActual(int id = 1);
    /** @brief 进入拖拽示教模式。 */
    CommandResult StartDrag(int id = 1);
    /** @brief 退出拖拽示教模式。 */
    CommandResult StopDrag(int id = 1);

    // --- 2. 工程/脚本（对齐 C#）---

    /** @brief 运行远程 Lua 脚本。 */
    CommandResult RunScript(const std::string& mainScript,
                            const std::unordered_map<std::string, std::string>& subThreads = {},
                            const std::unordered_map<std::string, std::string>& subPrograms = {},
                            const std::unordered_map<std::string, std::string>& interrupts = {},
                            const nlohmann::json& vars = {},
                            int id = 1);
    /** @brief 进入远程脚本模式。 */
    CommandResult EnterRemoteScriptMode(int id = 1);
    /** @brief 运行指定工程。 */
    CommandResult Run(const std::string& projectId, int id = 1);
    /** @brief 通过索引运行工程。 */
    CommandResult RunByIndex(int index, int id = 1);
    /** @brief 单步运行工程。 */
    CommandResult RunStep(const std::string& projectId, int id = 1);
    /** @brief 暂停工程。 */
    CommandResult PauseProject(int id = 1);
    /** @brief 恢复工程。 */
    CommandResult ResumeProject(int id = 1);
    /** @brief 停止工程。 */
    CommandResult StopProject(int id = 1);

    // --- 2.13/2.14 启动行（对齐 C#）---

    /** @brief 设置工程执行启动行。 */
    CommandResult SetStartLine(int line, int id = 1);
    /** @brief 清除启动行设置。 */
    CommandResult ClearStartLine(int id = 1);

    // --- 3. 全局变量（对齐 C#）---

    /** @brief 获取所有全局变量（原始 JSON 响应）。 */
    nlohmann::json GetGlobalVars(int id = 1);
    /** @brief 获取全局变量目录（结构化解析）。 */
    nlohmann::json GetGlobalVarsCatalog(int id = 1);
    /** @brief 保存全局变量。 */
    CommandResult SaveGlobalVars(const std::map<std::string, Variable>& vars, int id = 1);
    /** @brief 删除全局变量。 */
    CommandResult RemoveGlobalVars(const std::vector<std::string>& names, int id = 1);

    // --- 4.1 工程变量（对齐 C#）---

    /** @brief 获取当前工程变量值。 */
    nlohmann::json GetProjectVar(int id = 1);

    // --- 5. 末端 RS485（RS485Flange/*）---

    /** @brief 初始化末端 RS485 通信（stopBit 默认 1，parity 默认无校验）。 */
    CommandResult Rs485Init(int baudrate, RS485StopBits stopBit = RS485StopBits::One,
                            RS485Parity parity = RS485Parity::None, int id = 1);
    /** @brief 清空末端 RS485 读取缓冲区。 */
    CommandResult Rs485Flush(int id = 1);
    /** @brief 读取末端 RS485 数据，length 范围 1~250；返回字节值数组，空数组表示读取失败。 */
    nlohmann::json Rs485Read(int length, int id = 1);
    /** @brief 写入末端 RS485 数据，每个元素为字节值 0~255。 */
    CommandResult Rs485Write(const std::vector<uint8_t>& data, int id = 1);

    // --- 10. 运动学（对齐 C#）---

    /** @brief 正解：关节角 → TCP 位姿。 */
    std::vector<double> ForwardKinematics(const FKParams& params, int id = 1);
    /** @brief 逆解：TCP 位姿 → 关节角。 */
    std::vector<double> InverseKinematics(const IKParams& params, int id = 1);
    /** @brief 笛卡尔相对位姿计算。 */
    std::vector<double> CalculateRelativePose(const RelativePoseParams& params, int id = 1);
    /** @brief 坐标系转换：TCP 位姿从坐标系1+工具1 转换到坐标系2+工具2。 */
    std::vector<double> CposToCpos(const std::vector<double>& cp,
                                   const std::vector<double>& coor1, const std::vector<double>& tool1,
                                   const std::vector<double>& coor2, const std::vector<double>& tool2,
                                   int id = 1);
    /** @brief 坐标系转换（返回 CartesianPoint）。 */
    CartesianPoint CposToCposPose(const CartesianPoint& cp,
                                  const std::vector<double>& coor1, const std::vector<double>& tool1,
                                  const std::vector<double>& coor2, const std::vector<double>& tool2,
                                  int id = 1);
    /** @brief 关节偏移计算：关节空间逐轴相加 newJp = jp + offset（指令手册 3.4.15 `jointRel`）。 */
    std::vector<double> CalculateRelativeJointPose(const std::vector<double>& jp,
                                                   const std::vector<double>& offset,
                                                   int id = 1);

    // --- 14. 寄存器扩展（对齐 C#）---

    /** @brief 设置扩展数组元素类型。 */
    CommandResult SetExtendArrayType(int index, ExtendArrayType type, int id = 1);
    /** @brief 重置扩展数组。 */
    CommandResult RemoveExtendArray(int index, int id = 1);

    // --- 19. 机器人设置（对齐 C#）---

    /** @brief 写入用户坐标系（与控制器当前 16 槽位合并后 `Robot/setCoordinates`）。 */
    CommandResult SaveUserCoordinateFrames(const std::vector<ClientRobotFrame>& frames, int id = 1);

    // --- 19.8 查询 / 标定（协议 2.2.9）---

    /** @brief 读取运行时当前工具 TCP（`Robot/getCurrentToolAsJsonString`）。失败返回 `std::nullopt`。 */
    std::optional<ClientRobotFrame> GetCurrentTool(int id = 1);
    /** @brief 读取法兰位姿（`Robot/GetFlangePosition`）。失败返回 `std::nullopt`。 */
    std::optional<ClientRobotFrame> GetFlangePosition(int id = 1);
    /** @brief 切换运行时当前用户坐标系（`Robot/SetCurrentCoordinateId`，0~15）。 */
    CommandResult SetCurrentCoordinateId(int coordinateId, int id = 1);
    /** @brief 四点法工具 TCP 标定（`Robot/ToolCalibrationFourPoint`），只返回结果，不写工具表。 */
    std::optional<ClientRobotFrame> ToolCalibrationFourPoint(const std::vector<ClientRobotFrame>& points, int id = 1);
    /** @brief 一点法工具姿态标定（`Robot/ToolCalibrationOnePoint`），只返回结果，不写工具表。 */
    std::optional<ClientRobotFrame> ToolCalibrationOnePoint(const ClientRobotFrame& point, int id = 1);
    /** @brief 三点法用户坐标系标定（`Robot/CoordinateCalibration`），只返回结果，不写坐标表。 */
    std::optional<ClientRobotFrame> CoordinateCalibration(const std::vector<ClientRobotFrame>& points, int id = 1);
    /**
     * @brief 订阅协议 15.x 推送主题；首次订阅发送 `ty`+`tc`，无整数 id。
     * @param topicTy 主题字符串须与控制器一致（如 `publish/RobotStatus`）。
     * @param tc_milliseconds 推送周期协商，默认 100 ms。
     */
    ClientPublishSubscription SubscribePublishTopic(std::string topicTy,
                                                    std::function<void(const ClientPublishNotification&)> handler,
                                                    int tc_milliseconds = 100);

    // --- 25. 力控（力控工艺包 action 指令，见 docs/09-api-reference-force-control.md）---

    /**
     * @brief 零力校准：清除六维力零点漂移（`forceCtrlZeroCalibration`）。
     * @param calibrationTimeMs 校准时长（ms，默认 1000）。
     * @note 须配置六维力传感器、机器人静止且无外部接触；长耗时指令，等待超时自动放宽为 `calibrationTimeMs + 5000`。
     */
    ClientForceCalibrationResult ForceCtrlZeroCalibration(int calibrationTimeMs = 1000, int id = 1);

    /** @brief 初始化力控坐标系与阻尼（`initForceCtrl`）：仅 `state == Disabled` 时受理，会清空各模式已配表。 */
    CommandResult InitForceCtrl(const ForceCtrlInitParams& params, int id = 1);

    /** @brief 配置柔顺模式参数（`initCompliance`）：需先 `InitForceCtrl`。 */
    CommandResult InitCompliance(const ForceComplianceParams& params, int id = 1);

    /** @brief 配置恒力模式参数（`initConstForce`）：需先 `InitForceCtrl`。 */
    CommandResult InitConstForce(const ForceConstForceParams& params, int id = 1);

    /** @brief 配置接触模式参数（`initContact`）：需先 `InitForceCtrl`。 */
    CommandResult InitContact(const ForceContactParams& params, int id = 1);

    /** @brief 配置搜孔模式参数（`initForceSearch`）：需先 `InitForceCtrl`。 */
    CommandResult InitForceSearch(const ForceSearchParams& params, int id = 1);

    /**
     * @brief 进入或切换到柔顺模式（`enableCompliance`）。
     * @param switchTimeMs 平滑窗口（ms）；`std::nullopt` 用控制器默认 200 ms，0 表示立即切换。
     * @note 受理成功仅表示 `state` 进入 `Pending`，完成与否须轮询 `GetForceState().state == Compliance`。
     */
    CommandResult EnableCompliance(std::optional<int> switchTimeMs = std::nullopt, int id = 1);

    /** @brief 进入或切换到恒力模式（`enableConstForce`）；`switchTimeMs` 语义同 `EnableCompliance`。 */
    CommandResult EnableConstForce(std::optional<int> switchTimeMs = std::nullopt, int id = 1);

    /** @brief 进入或切换到接触模式（`enableContact`）；`switchTimeMs` 语义同 `EnableCompliance`。 */
    CommandResult EnableContact(std::optional<int> switchTimeMs = std::nullopt, int id = 1);

    /** @brief 进入或切换到搜孔模式（`enableForceSearch`）；`switchTimeMs` 语义同 `EnableCompliance`。 */
    CommandResult EnableForceSearch(std::optional<int> switchTimeMs = std::nullopt, int id = 1);

    /**
     * @brief 退出力控（`stopForceCtrl`）。
     * @param smoothTimeMs 退出斜坡时长（ms）；`< 0` 时省略并使用控制器默认 300 ms。
     */
    CommandResult StopForceCtrl(int smoothTimeMs = -1, int id = 1);

    /** @brief 运行中调参（`tuneForceParams`）：仅柔顺/恒力模式受理；`success` 表示过渡已开始。 */
    CommandResult TuneForceParams(const ForceTuneParams& params, int id = 1);

    /** @brief 设置过力保护（`setOverforceProtection`）：部分更新，任何状态可调用，下一控制周期生效。 */
    CommandResult SetOverforceProtection(const ForceOverforceProtectionParams& params, int id = 1);

    /** @brief 设置外力数据健康监控（`setForceDataHealth`）：部分更新，任何状态可调用。 */
    CommandResult SetForceDataHealth(const ForceDataHealthParams& params, int id = 1);

    /** @brief 读取力控会话快照（`getForceState`）；`success == false` 时看 `msg`。 */
    ClientForceControlState GetForceState(int id = 1);

    /**
     * @brief 读取接触子状态（`getContactState`）。
     * @note 力控未初始化时控制器返回 `success: false`（读 `success` / `msg` 判断），本方法不抛出业务异常。
     */
    ClientContactState GetContactState(int id = 1);

    /** @brief 读取搜孔子状态（`getForceSearchState`）；`success == false` 语义同 `GetContactState`。 */
    ClientForceSearchState GetForceSearchState(int id = 1);

    /**
     * @brief 阻塞式接触：`EnableContact` 后轮询 `GetForceState`，直到 `contactState` 变为 0（已接触）或 -2（扎空）。
     * @param timeout_s 整体超时（秒，默认 60）。
     * @param poll_interval_s 轮询间隔（秒，默认 0.1）。
     * @return 0 = 已接触；-2 = 扎空。
     * @throws CodroidException 受理被拒绝、过力、通信失败或等待超时。
     * @warning 会真实启动力控并可能带动机器人运动；调用前确认工作空间与安全条件。
     */
    int DoContact(double timeout_s = 60.0, double poll_interval_s = 0.1);

    /**
     * @brief 阻塞式搜孔：`EnableForceSearch` 后轮询 `GetForceState`，直到 `searchState` 变为 0（落孔）或 -2（超时）。
     * @return 0 = 已落孔；-2 = 搜孔超时。
     * @throws CodroidException 受理被拒绝、过力、通信失败或等待超时。
     * @warning 会真实启动力控并可能带动机器人运动；调用前确认工作空间与安全条件。
     */
    int DoForceSearch(double timeout_s = 60.0, double poll_interval_s = 0.1);

    /**
     * @brief true 时指令失败抛 `CodroidCommandException`；false 时通过 `CommandResult::error_msg` 返回。
     */
    void SetThrowOnCommandError(bool enable);
    bool ThrowOnCommandError() const noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace Codroid

#endif
