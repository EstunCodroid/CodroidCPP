# CodroidCPP SDK 手册

**版本:** 2.1.10 | **命名空间:** `Codroid`

---

## 目录

| # | 章节 | 说明 |
|---|------|------|
| 1 | [快速上手](#快速上手) | 构建、连接并运行第一个程序 |
| 2 | [核心概念](#核心概念) | 生命周期、TCP 模型、单位约定、异常处理 |
| 3 | [CodroidClient API](#codroidclient-api-参考) | CodroidClient 完整 API 参考 |
| 4 | [运动 API](#运动-api-参考) | JointPoint、CartesianPoint、MoveInstruction、MotionWaitOptions、枚举 |
| 5 | [力控 API](#力控-api-参考) | 零力校准、ForceCtrlInitParams、四种工艺模式、状态机与安全参数 |
| 6 | [数据类型与枚举](#数据类型与枚举) | CommandResult、ClientRealtimeState、RobotFrame、异常类 |
| 7 | [CRI 实时数据与控制](#cri-实时数据与控制-api-参考) | CriRealtimeDispatcher、TrajectoryGenerator、TrajectoryRequest |
| 8 | [IO 与寄存器](#io-与寄存器-api-参考) | DI/DO/AI/AO 操作、寄存器读写 |
| 9 | [辅助工具](#辅助工具-api-参考) | 主题订阅、全局变量、运动学、ConsoleUtf8 |

---

## 环境要求

| 平台 | 编译器 | 构建工具 |
|------|--------|----------|
| Linux | GCC 9+ / Clang 10+ | CMake 3.14+ |
| Windows | MSVC 2019/2022/2026 | CMake 3.14+ |
| Windows | MinGW-w64 (MSYS2) | CMake 3.14+ |

### 依赖项

- **Asio** (独立版，非 Boost) — 网络通信
- **nlohmann/json** — JSON 序列化
- **GoogleTest** (可选) — 单元测试

### 构建

#### Linux

```bash
chmod +x build_linux.sh
./build_linux.sh
```

产物在 `build_linux/`（包含 `libCodroid.so` 与示例程序）。

#### Windows (MSVC)

```bat
build_msvc.bat
```

脚本支持：
- `1`：Visual Studio 2019
- `2`：Visual Studio 2022
- `3`：Visual Studio 2026

产物在 `build_msvc/Debug` 与 `build_msvc/Release`。

#### Windows (MinGW)

```bat
build_mingw.bat
```

产物在 `build_mingw/`。

---

## API 命名约定

所有公共方法使用 **PascalCase** 命名，与 C# 和 Python SDK 保持一致。

```cpp
// 正确
robot.ConnectRemoteAndSwitchOn("192.168.8.136");
int di = robot.GetDi(0);
robot.MovJ(joints, 40, 100);
```

---

## 单位约定

| 层级 | 线性 | 角度 |
|------|------|------|
| SDK 公共 API | **mm** | **deg（度）** |
| TCP JSON 协议 | **mm** | **deg** |
| CRI UDP 二进制（线路层） | **m** | **rad（弧度）** |
| `ClientRealtimeState`（已解析） | **mm** | **deg** |

`CriRealtimeDispatcher` 在 `convert_to_si=true`（默认）时会自动将 mm/deg 转换为 m/rad。

---

## 固件要求

本 SDK 所有对外接口均要求控制器固件 **≥ 2.3.3.43**。

代码常量见 `Codroid::MinControllerFirmware`（`CodroidDefine.h`）。

<div style="page-break-after: always;"></div>

# 快速上手

## 构建 SDK

### Linux

```bash
# 克隆仓库
git clone <repository-url>
cd CodroidCPP

# 构建
chmod +x build_linux.sh
./build_linux.sh
```

产物在 `build_linux/`：
- `libCodroid.so` — 动态库
- `examples/` — 示例程序

### Windows (MSVC)

```bat
REM 克隆仓库后
cd CodroidCPP

REM 构建
build_msvc.bat
```

选择 Visual Studio 版本：
- `1`：Visual Studio 2019
- `2`：Visual Studio 2022
- `3`：Visual Studio 2026

产物在 `build_msvc/Debug` 和 `build_msvc/Release`。

### Windows (MinGW)

```bat
cd CodroidCPP
build_mingw.bat
```

产物在 `build_mingw/`。

---

## 最小示例

连接控制器，读取数字输入，写入数字输出，然后断开。

```cpp
#include "Codroid/client.hpp"
#include <iostream>

int main() {
    Codroid::CodroidClient robot;

    // 连接、切换远程、上电
    if (!robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150")) {
        std::cerr << "连接失败" << std::endl;
        return 1;
    }

    // 读取 DI 端口 0
    int di0 = robot.GetDi(0);
    std::cout << "DI 0 = " << di0 << std::endl;

    // 将 DI 值写入 DO 端口 10
    robot.SetDo(10, di0);

    // 断开连接
    robot.Disconnect();
    return 0;
}
```

---

## 完整工作流示例

```cpp
#include "Codroid/client.hpp"
#include "Codroid/cri_realtime_dispatcher.hpp"
#include "Codroid/trajectory_generator.hpp"
#include <iostream>

int main() {
    // Windows 控制台 UTF-8 支持
    #ifdef _WIN32
    Codroid::ConsoleUtf8::InitConsoleUtf8();
    #endif

    Codroid::CodroidClient robot;

    // 1. 连接
    if (!robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150")) {
        std::cerr << "连接失败" << std::endl;
        return 1;
    }

    // 2. IO 操作
    int di0 = robot.GetDi(0);
    robot.SetDo(10, di0);

    // 3. 寄存器
    double regValue = robot.GetRegisterValue(49100);
    robot.SetRegisterValue(49100, regValue + 1);

    // 4. 运动
    auto joints = Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0});
    robot.MovJ(joints, 40, 100);

    // 5. 阻塞运动
    auto state = robot.GetRobotRealtimeState();
    auto target = Codroid::CartesianPoint::MmDegWithRef(
        {400, 0, 300, 180, 0, 0},
        state.joint_position
    );
    robot.MovLSync(target, 150, 500);

    // 6. 断开
    robot.Disconnect();
    return 0;
}
```

---

## 运行示例程序

```bash
# Linux
cd build_linux
./examples/01_basic_usage 192.168.8.136

# Windows (MSVC)
cd build_msvc\Release
01_basic_usage.exe 192.168.8.136
```

---

## 错误处理

TCP 指令失败时的行为取决于 `SetThrowOnCommandError` 设置：

### 默认模式（不抛异常）

```cpp
Codroid::CodroidClient robot;
robot.Connect("192.168.8.136");

auto result = robot.SetDo(999, 1); // 无效端口
if (!result.Ok()) {
    std::cerr << "控制器错误: " << result.error_msg << std::endl;
}
```

### 抛异常模式

```cpp
robot.SetThrowOnCommandError(true);

try {
    robot.SetDo(999, 1); // 无效端口
} catch (const Codroid::CodroidCommandException& ex) {
    std::cerr << "控制器错误: " << ex.controller_error() << std::endl;
}
```

### 异常类型

| 异常 | 条件 |
|------|------|
| `CodroidCommandException` | 控制器返回 `err` 字段 |
| `CodroidException` | 通用运行时错误 |
| `std::runtime_error` | 标准库异常 |

<div style="page-break-after: always;"></div>

# 核心概念

## CodroidClient 生命周期

```
CodroidClient robot;
        |
        v
   Connect()  --or--  ConnectRemoteAndSwitchOn()
        |
        v
   [ IO / Register / Motion / CRI ... ]
        |
        v
    Disconnect()
```

```cpp
Codroid::CodroidClient robot;

try {
    robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");
    // ... 使用 robot ...
} catch (...) {
    robot.Disconnect(); // 始终调用
    throw;
}
robot.Disconnect();
```

### 构造函数

```cpp
Codroid::CodroidClient robot;
```

- 默认构造，不连接
- 调用 `Connect` 或 `ConnectRemoteAndSwitchOn` 建立连接
- TCP 端口默认 **9001**

### 属性

| 方法 | 返回类型 | 说明 |
|------|----------|------|
| `GetRobotRealtimeState()` | `ClientRealtimeState` | CRI 数据快照的线程安全副本 |
| `GetCriUdpListenPort()` | `int` | CRI UDP 监听端口 |

### 回调

```cpp
robot.SetCriDataReceived([](const Codroid::ClientRealtimeState& data) {
    std::cout << "关节: ";
    for (auto j : data.joint_position) std::cout << j << " ";
    std::cout << std::endl;
});
```

每当解析完一个有效的 CRI UDP 帧后触发。回调在内部接收线程上执行，避免长时间阻塞。

---

## TCP 指令模型

每个与控制器通信的 SDK 方法都遵循以下模式：

1. SDK 分配唯一的 `id`
2. SDK 将 `{ id, ty, db }` 序列化为 JSON 并通过 TCP 发送
3. 控制器响应 `{ id, ty, db, err }`
4. SDK 通过 `id` 匹配响应
5. 若 `err` 非空则 `CommandResult::error_msg` 非空（或抛异常）
6. 若 10 秒内未收到响应则超时

### CommandResult

```cpp
struct CommandResult {
    int id = 0;                 // 请求 id
    std::string ty;             // 响应类型
    std::string error_msg;      // 错误信息（空表示成功）
    std::string raw_json;       // 完整响应 JSON

    bool Ok() const noexcept;   // error_msg 为空返回 true
};
```

大多数方法返回 `CommandResult`。检查 `Ok()` 判断是否成功。

---

## 单位约定

SDK 公共 API 使用**毫米**和**度**。这与 TCP JSON 协议一致。

| 上下文 | 线性 | 角度 |
|--------|------|------|
| SDK API、TCP JSON | **mm** | **deg** |
| CRI UDP 线路格式 | **m** | **rad** |
| `ClientRealtimeState`（已解析） | **mm** | **deg** |

**重要:** CRI UDP 二进制载荷使用米和弧度。SDK 在内部自动转换为 mm/deg。不要假设原始 UDP 浮点数是 mm/deg。

---

## 命名约定

所有公共方法使用 **PascalCase**，与 C# 和 Python SDK 保持一致。

```cpp
robot.ConnectRemoteAndSwitchOn("192.168.8.136");
int di = robot.GetDi(0);
robot.MovJ(joints, 40, 100);
robot.SetDo(10, 1);
```

---

## 线程安全

- `GetRobotRealtimeState()` — 线程安全（返回副本）
- `SetCriDataReceived(callback)` — 线程安全
- 所有 TCP 方法 — 可从任意线程调用，但不要在同一 `CodroidClient` 上并发调用
- `CriRealtimeDispatcher::SendCommand` / `SendTrajectory` — 非线程安全

---

## 异常类型

| 异常 | 触发条件 | 来源 |
|------|----------|------|
| `CodroidCommandException` | 控制器返回 `err` 字段 | TCP 响应 |
| `CodroidException` | 通用运行时错误 | SDK 内部 |
| `std::runtime_error` | 标准库异常 | 标准库 |

### CodroidCommandException 属性

```cpp
class CodroidCommandException : public CodroidException {
public:
    int request_id() const noexcept;                    // 协议请求 ID
    const std::string& command_ty() const noexcept;     // 如 "Robot/move"
    const std::string& controller_error() const noexcept;  // 控制器的 err 字段
    const std::string& raw_response_json() const noexcept; // 完整响应
};
```

<div style="page-break-after: always;"></div>

# CodroidClient API 参考

**类:** `CodroidClient`
**命名空间:** `Codroid`
**头文件:** `Codroid/client.hpp`

---

## 构造与析构

### CodroidClient()

默认构造函数，不建立连接。

```cpp
Codroid::CodroidClient robot;
```

### ~CodroidClient()

析构函数。如果未调用 `Disconnect()`，析构时会自动清理资源。

---

## 连接管理

### Connect

```cpp
bool Connect(const std::string& ip, int port = 9001);
```

建立 TCP 连接，不切模式、不自动上电。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `ip` | `string` | — | 控制器 IP 地址 |
| `port` | `int` | 9001 | TCP 端口 |

**返回值：** `bool` — 连接成功返回 `true`

```cpp
if (!robot.Connect("192.168.8.136")) {
    std::cerr << "连接失败" << std::endl;
}
```

---

### ConnectRemoteAndSwitchOn

```cpp
bool ConnectRemoteAndSwitchOn(const std::string& ip, int port = 9001, std::string local_ip = {});
```

连接 TCP、切换远程模式、然后上电。推荐的一键初始化方法。`local_ip` 非空时用于 `StartCriDataPush` 绑定本机 UDP。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `ip` | `string` | — | 控制器 IP 地址 |
| `port` | `int` | 9001 | TCP 端口 |
| `local_ip` | `string` | 空 | 本机 IP，用于 CRI UDP 绑定 |

**返回值：** `bool` — 连接、切换远程、上电均成功返回 `true`

```cpp
if (!robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150")) {
    std::cerr << "连接失败" << std::endl;
    return 1;
}
```

---

### Disconnect

```cpp
void Disconnect();
```

断开 TCP 连接，停止 CRI 相关线程与缓存。始终在程序结束前调用。

**返回值：** 无

```cpp
try {
    robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");
    // ... 操作 ...
} catch (...) {
    robot.Disconnect();
    throw;
}
robot.Disconnect();
```

---

### NextRequestId

```cpp
int NextRequestId();
```

生成下一个单调递增的请求 ID。多线程发令时避免重复。

**返回值：** `int` — 下一个可用的请求 ID

---

## 模式控制

### SwitchOn / SwitchOff

```cpp
CommandResult SwitchOn(int id = 1);
CommandResult SwitchOff(int id = 1);
```

机器人上电 / 下电。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.SwitchOn();
// ... 操作 ...
robot.SwitchOff();
```

---

### ToManual / ToAuto / ToRemote

```cpp
CommandResult ToManual(int id = 1);
CommandResult ToAuto(int id = 1);
CommandResult ToRemote(int id = 1);
```

切换到手动/自动/远程模式。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.ToRemote();
```

---

### EnterManualModeViaAuto / EnterRemoteModeViaAuto

```cpp
CommandResult EnterManualModeViaAuto(int id = 1);
CommandResult EnterRemoteModeViaAuto(int id = 1);
```

先切自动再切手动/远程。满足控制器"必须经过自动模式"的限制。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.EnterRemoteModeViaAuto();
```

---

### ToSimulation / ToActual

```cpp
CommandResult ToSimulation(int id = 1);
CommandResult ToActual(int id = 1);
```

进入仿真/实机模式。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### StartDrag / StopDrag

```cpp
CommandResult StartDrag(int id = 1);
CommandResult StopDrag(int id = 1);
```

进入/退出拖拽示教模式。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### ClearSystemError

```cpp
CommandResult ClearSystemError(int id = 1);
```

清除系统错误状态。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

## IO 操作

### GetDi / GetDo / GetAi / GetAo

```cpp
int GetDi(int port, int id = 1);
int GetDo(int port, int id = 1);
double GetAi(int port, int id = 1);
double GetAo(int port, int id = 1);
```

读取数字量/模拟量输入/输出。`GetDi`/`GetDo` 返回 `0` 或 `1`；`GetAi`/`GetAo` 返回浮点值。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `port` | `int` | — | IO 端口号 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `GetDi`/`GetDo` → `int`（0 或 1）；`GetAi`/`GetAo` → `double`

```cpp
int di0 = robot.GetDi(0);
std::cout << "DI 0 = " << di0 << std::endl;

double ai1 = robot.GetAi(1);
std::cout << "AI 1 = " << ai1 << std::endl;
```

---

### SetDo / SetAo

```cpp
CommandResult SetDo(int port, int value, int id = 1);
CommandResult SetAo(int port, double value, int id = 1);
```

设置数字量/模拟量输出。`SetDo` 的 `value` 必须为 `0` 或 `1`。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `port` | `int` | — | IO 端口号 |
| `value` | `int` / `double` | — | 写入值（`SetDo` 为 0 或 1，`SetAo` 为浮点值） |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.SetDo(10, 1);   // 设为 ON
robot.SetDo(10, 0);   // 设为 OFF
robot.SetAo(0, 3.14);
```

---

## 寄存器操作

### GetRegisterValue

```cpp
double GetRegisterValue(int address, int id = 1);
```

读取单个寄存器值。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `address` | `int` | — | 寄存器地址 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `double` — 寄存器值

```cpp
double value = robot.GetRegisterValue(49100);
std::cout << "Register 49100 = " << value << std::endl;
```

---

### GetRegisterValues

```cpp
std::vector<ClientRegisterInfo> GetRegisterValues(const std::vector<int>& addresses, int id = 1);
```

批量读取寄存器值。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `addresses` | `vector<int>` | — | 寄存器地址列表 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `vector<ClientRegisterInfo>` — 寄存器值列表，顺序与输入地址一致

```cpp
std::vector<int> addresses = {49100, 49101, 49102};
auto values = robot.GetRegisterValues(addresses);
for (auto& v : values)
    std::cout << "Address " << v.address << " = " << v.value << std::endl;
```

---

### SetRegisterValue

```cpp
CommandResult SetRegisterValue(int address, double value, int id = 1);
```

设置寄存器值。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `address` | `int` | — | 寄存器地址 |
| `value` | `double` | — | 写入值 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.SetRegisterValue(49100, 42);
robot.SetRegisterValue(49101, 3.14);
```

---

## 运动控制（非阻塞）

所有运动方法发送指令后立即返回。使用 `*Sync` 变体进行阻塞等待。

### MovJ -- 关节运动

```cpp
CommandResult MovJ(const ClientJointPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);

CommandResult MovJ(const ClientCartesianPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `target` | `ClientJointPoint` / `ClientCartesianPoint` | — | 目标位置 |
| `speed` | `double` | — | 速度（deg/s） |
| `acceleration` | `double` | — | 加速度 |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
// 关节目标
auto joints = Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0});
robot.MovJ(joints, 40, 100);

// 笛卡尔目标（关节运动到 TCP 位姿）
auto pose = Codroid::CartesianPoint::MmDeg({400, 0, 300, 180, 0, 0});
robot.MovJ(pose, 40, 100);
```

---

### MovL -- 直线运动

```cpp
CommandResult MovL(const ClientCartesianPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);

CommandResult MovL(const ClientJointPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `target` | `ClientCartesianPoint` / `ClientJointPoint` | — | 目标位置 |
| `speed` | `double` | — | 速度（mm/s） |
| `acceleration` | `double` | — | 加速度 |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
auto state = robot.GetRobotRealtimeState();
auto target = Codroid::CartesianPoint::MmDegWithRef(
    {400, 0, 300, 180, 0, 0}, state.joint_position);
robot.MovL(target, 150, 500);
```

---

### MovC -- 圆弧运动

```cpp
CommandResult MovC(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                   double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `middle` | `ClientCartesianPoint` | — | 中间点（圆弧上） |
| `target` | `ClientCartesianPoint` | — | 终点 |
| `speed` | `double` | — | 速度（mm/s） |
| `acceleration` | `double` | — | 加速度 |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
auto mid = Codroid::CartesianPoint::MmDeg({450, 100, 300, 180, 0, 0});
auto end = Codroid::CartesianPoint::MmDeg({500, 0, 300, 180, 0, 0});
robot.MovC(mid, end, 100, 300);
```

---

### MovCircle -- 整圆运动

```cpp
CommandResult MovCircle(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                        int circle_num, double speed, double acceleration,
                        double blend = -1, double relativeBlend = -1,
                        const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `middle` | `ClientCartesianPoint` | — | 中间点 |
| `target` | `ClientCartesianPoint` | — | 终点 |
| `circle_num` | `int` | — | 整圆圈数 |
| `speed` | `double` | — | 速度（mm/s） |
| `acceleration` | `double` | — | 加速度 |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
auto mid = Codroid::CartesianPoint::MmDeg({450, 100, 300, 180, 0, 0});
auto end = Codroid::CartesianPoint::MmDeg({500, 0, 300, 180, 0, 0});
robot.MovCircle(mid, end, 1, 80, 200);
```

---

### Move / MovePath -- 多段路径

```cpp
CommandResult Move(const std::vector<ClientMoveInstruction>& path, int id = 1);
CommandResult MovePath(const std::vector<ClientMoveInstruction>& path, int id = 1);
```

将一组运动指令作为单条路径命令发送。`MovePath` 为 `Move` 的别名。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `path` | `vector<ClientMoveInstruction>` | — | 运动指令列表 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
auto state = robot.GetRobotRealtimeState();
std::vector<Codroid::ClientMoveInstruction> path = {
    Codroid::ClientMoveInstruction::MovJ(
        Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0}), 40, 100),
    Codroid::ClientMoveInstruction::MovL(
        Codroid::CartesianPoint::MmDegWithRef({400, 0, 300, 180, 0, 0}, state.joint_position),
        150, 500)
};
robot.Move(path);
```

---

## 阻塞运动（Sync）

`*Sync` 方法发送运动指令后**阻塞直到 CRI 确认机器人停稳**。成功返回 `true`，错误/超时抛出异常。

**必须先调用** `StartCriDataPush` 并等待首帧（`WaitForCriData`）。


### MoveSync

```cpp
bool MoveSync(const std::vector<ClientMoveInstruction>& path, const MotionWaitOptions& wait = {});
```

发送多段路径并阻塞直到最后一段目标到达。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `path` | `vector<ClientMoveInstruction>` | — | 运动指令列表 |
| `wait` | `MotionWaitOptions` | 默认值 | 等待选项（超时、容差等） |

**返回值：** `bool` — 成功到达目标返回 `true`

**异常：** 运动超时由 `MotionWaitOptions.timeout_s` 控制；机器人异常状态（碰撞、急停、报警）时返回 `false`

```cpp
robot.MoveSync({
    Codroid::ClientMoveInstruction::MovJ(
        Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0}), 40, 100),
    Codroid::ClientMoveInstruction::MovL(target, 150, 500)
});
```

---

### MovJSync

```cpp
bool MovJSync(const ClientJointPoint& target, double speed, double acc,
              const MotionWaitOptions& wait = {},
              double blend = -1, double relativeBlend = -1,
              const std::vector<double>& coor = {}, const std::vector<double>& tool = {});

bool MovJSync(const ClientCartesianPoint& target, double speed, double acc,
              const MotionWaitOptions& wait = {},
              double blend = -1, double relativeBlend = -1,
              const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `target` | `ClientJointPoint` / `ClientCartesianPoint` | — | 目标位置 |
| `speed` | `double` | — | 速度（deg/s） |
| `acc` | `double` | — | 加速度 |
| `wait` | `MotionWaitOptions` | 默认值 | 等待选项（超时、容差等） |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |

**返回值：** `bool` — 成功到达目标返回 `true`

**异常：** 机器人异常状态（碰撞、急停、报警）时返回 `false`

```cpp
Codroid::MotionWaitOptions wait;
wait.timeout_s = 90.0;

robot.MovJSync(Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0}), 40, 100, wait);
```

---

### MovLSync

```cpp
bool MovLSync(const ClientCartesianPoint& target, double speed, double acc,
              const MotionWaitOptions& wait = {},
              double blend = -1, double relativeBlend = -1,
              const std::vector<double>& coor = {}, const std::vector<double>& tool = {});

bool MovLSync(const ClientJointPoint& target, double speed, double acc,
              const MotionWaitOptions& wait = {},
              double blend = -1, double relativeBlend = -1,
              const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `target` | `ClientCartesianPoint` / `ClientJointPoint` | — | 目标位置 |
| `speed` | `double` | — | 速度（mm/s） |
| `acc` | `double` | — | 加速度 |
| `wait` | `MotionWaitOptions` | 默认值 | 等待选项 |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |

**返回值：** `bool` — 成功到达目标返回 `true`

**异常：** 机器人异常状态（碰撞、急停、报警）时返回 `false`

```cpp
auto state = robot.GetRobotRealtimeState();
auto target = Codroid::CartesianPoint::MmDegWithRef(
    {400, 0, 300, 180, 0, 0}, state.joint_position);

Codroid::MotionWaitOptions wait;
wait.timeout_s = 60.0;

robot.MovLSync(target, 150, 500, wait);
```

---

### MovCSync

```cpp
bool MovCSync(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
              double speed, double acc, const MotionWaitOptions& wait = {},
              double blend = -1, double relativeBlend = -1,
              const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `middle` | `ClientCartesianPoint` | — | 中间点（圆弧上） |
| `target` | `ClientCartesianPoint` | — | 终点 |
| `speed` | `double` | — | 速度（mm/s） |
| `acc` | `double` | — | 加速度 |
| `wait` | `MotionWaitOptions` | 默认值 | 等待选项 |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |

**返回值：** `bool` — 成功到达目标返回 `true`

**异常：** 机器人异常状态（碰撞、急停、报警）时返回 `false`

```cpp
auto mid = Codroid::CartesianPoint::MmDeg({450, 100, 300, 180, 0, 0});
auto end = Codroid::CartesianPoint::MmDeg({500, 0, 300, 180, 0, 0});
robot.MovCSync(mid, end, 100, 300);
```

---

### MovCircleSync

```cpp
bool MovCircleSync(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                   int circle_num, double speed, double acc, const MotionWaitOptions& wait = {},
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {});
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `middle` | `ClientCartesianPoint` | — | 中间点 |
| `target` | `ClientCartesianPoint` | — | 终点 |
| `circle_num` | `int` | — | 整圆圈数 |
| `speed` | `double` | — | 速度（mm/s） |
| `acc` | `double` | — | 加速度 |
| `wait` | `MotionWaitOptions` | 默认值 | 等待选项 |
| `blend` | `double` | -1 | 平滑半径。与 `relativeBlend` 互斥——同时传入时 `relativeBlend` 无效。-1 表示无过渡 |
| `relativeBlend` | `double` | -1 | 相对平滑比（0–100）。与 `blend` 互斥——同时传入时此参数无效 |
| `coor` | `vector<double>` | {} | 用户坐标系。空时不包含该字段 |
| `tool` | `vector<double>` | {} | 工具坐标系。空时不包含该字段 |

**返回值：** `bool` — 成功到达目标返回 `true`

**异常：** 机器人异常状态（碰撞、急停、报警）时返回 `false`

---

## 运动控制

### PauseRobotMotion

```cpp
CommandResult PauseRobotMotion(int id = 1);
```

暂停当前运动。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### ResumeRobotMotion

```cpp
CommandResult ResumeRobotMotion(int id = 1);
```

恢复暂停的运动。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### StopRobotMove

```cpp
CommandResult StopRobotMove(int time = 0, int id = 1);
```

停止当前运动（`Robot/stop`）。指令下发后阻塞 `time + 255` 毫秒再返回，确保机器人已完全停稳。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `time` | `int` | 0 | 停止（减速）时间，单位毫秒，随指令下发控制器 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

## MoveTo（规划运动）

### MoveTo

```cpp
CommandResult MoveTo(const MoveToParams& params, int id = 1);
```

移动到预设或规划位置。使用 `MoveToType::Joint` 或 `Line` 时需要心跳。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `params` | `MoveToParams` | — | 目标类型与可选目标点 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
// 移动到原点
robot.MoveTo(Codroid::MoveToParams{Codroid::MoveToType::Home});

// 移动到安全位
robot.MoveTo(Codroid::MoveToParams{Codroid::MoveToType::Safe});
```

---

### MoveToHeartbeat

```cpp
CommandResult MoveToHeartbeat(int id = 1);
```

发送心跳以维持 MoveTo 运动。使用 `MoveToType::Joint` 或 `Line` 时每 ≥500ms 调用一次。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### StopMoveTo

```cpp
CommandResult StopMoveTo(int id = 1);
```

停止当前 MoveTo 运动。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

## Jog（点动）

### Jog

```cpp
CommandResult Jog(const JogParams& params, int id = 1);
```

启动点动。需要约每 500ms 发送心跳。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `params` | `JogParams` | — | 点动参数（模式、速度、轴索引、坐标系） |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
Codroid::JogParams jog;
jog.mode = Codroid::JogMode::Joint;
jog.speed = 10.0;
jog.index = 0;
jog.coorType = Codroid::CoorType::User;
jog.coorId = 0;
robot.Jog(jog);

// 持续发送心跳
while (jogging) {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot.JogHeartbeat();
}
robot.StopJog();
```

---

### StopJog

```cpp
CommandResult StopJog(int id = 1);
```

停止点动。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### JogHeartbeat

```cpp
CommandResult JogHeartbeat(int id = 1);
```

发送心跳以维持点动状态。约每 500ms 调用一次。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

## CRI 实时数据

### StartCriDataPush

```cpp
CommandResult StartCriDataPush(const std::string& udpIp, int udpPort, int id = 1);
```

启动本地 UDP 监听并请求控制器推送 CRI 实时数据。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `udpIp` | `string` | — | 本地 IP 地址，用于接收 UDP 数据 |
| `udpPort` | `int` | — | 本地端口号 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.StartCriDataPush("192.168.8.150", 18888);
robot.WaitForCriData(5.0); // 等待首帧

robot.SetCriDataReceived([](const Codroid::ClientRealtimeState& data) {
    std::cout << "Joints: ";
    for (auto j : data.joint_position) std::cout << j << " ";
    std::cout << std::endl;
});
```

---

### StopCriDataPush

```cpp
CommandResult StopCriDataPush(int id = 1);
CommandResult StopCriDataPush(const std::string& udpIp, int udpPort, int id = 1);
```

请求控制器停止 CRI 数据推送并关闭本地 UDP 监听。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `udpIp` | `string` | — | 本地 IP 地址（可选重载） |
| `udpPort` | `int` | — | 本地端口号（可选重载） |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### WaitForCriData

```cpp
void WaitForCriData(double timeout_s = 5.0);
```

阻塞等待第一个 CRI 数据帧到达。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `timeout_s` | `double` | 5.0 | 最大等待秒数 |

**返回值：** 无

---

## CRI 实时控制

### StartCriControl

```cpp
CommandResult StartCriControl(int filterType, int durationMs, int startBuffer, int id = 1);
```

启用 CRI 实时控制模式。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `filterType` | `int` | — | 0=关闭，1=均值，2=二阶低通，3=椭圆 |
| `durationMs` | `int` | — | 控制周期（1~16ms，必须整除 1000） |
| `startBuffer` | `int` | — | 起始缓冲帧数（1~100） |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.StartCriControl(1, 4, 5);
```

---

### StopCriControl

```cpp
CommandResult StopCriControl(int id = 1);
```

禁用 CRI 实时控制模式。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### GetRobotRealtimeState

```cpp
ClientRealtimeState GetRobotRealtimeState() const;
```

获取线程安全的 CRI 数据快照。

**返回值：** `ClientRealtimeState` — CRI 实时数据副本

```cpp
auto state = robot.GetRobotRealtimeState();
std::cout << "J1 = " << state.joint_position[0] << " deg" << std::endl;
std::cout << "TCP X = " << state.tcp_pose[0] << " mm" << std::endl;
```

---

### SetCriDataReceived

```cpp
void SetCriDataReceived(std::function<void(const ClientRealtimeState&)> cb);
```

设置 CRI 数据回调。每次收到有效 CRI UDP 帧时触发。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `cb` | `function<void(const ClientRealtimeState&)>` | — | 回调函数；在内部接收线程上执行，避免长时间阻塞 |

**返回值：** 无

```cpp
robot.SetCriDataReceived([](const Codroid::ClientRealtimeState& data) {
    if (data.has_alarm) {
        std::cerr << "机器人有报警!" << std::endl;
    }
});
```

---

### GetCriUdpListenPort

```cpp
int GetCriUdpListenPort() const;
```

获取本机 CRI 推送绑定的 UDP 监听端口。未启动推送时可能为 0。

**返回值：** `int` — UDP 监听端口

---

## 项目执行

### EnterRemoteScriptMode

```cpp
CommandResult EnterRemoteScriptMode(int id = 1);
```

请求进入远程脚本模式。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

### RunScript

```cpp
CommandResult RunScript(const std::string& mainScript,
                        const std::unordered_map<std::string, std::string>& subThreads = {},
                        const std::unordered_map<std::string, std::string>& subPrograms = {},
                        const std::unordered_map<std::string, std::string>& interrupts = {},
                        const nlohmann::json& vars = {},
                        int id = 1);
```

发送脚本立即执行。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `mainScript` | `string` | — | 主脚本内容 |
| `subThreads` | `unordered_map<string, string>` | {} | 子线程脚本 |
| `subPrograms` | `unordered_map<string, string>` | {} | 子程序脚本 |
| `interrupts` | `unordered_map<string, string>` | {} | 中断处理脚本 |
| `vars` | `nlohmann::json` | {} | 注入变量 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.RunScript("movej(j1, v50) sub1() end");
```

---

### Run / RunByIndex / RunStep

```cpp
CommandResult Run(const std::string& projectId, int id = 1);
CommandResult RunByIndex(int index, int id = 1);
CommandResult RunStep(const std::string& projectId, int id = 1);
```

按 ID / 索引启动项目 / 单步执行。

**Run / RunStep 参数：**

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `projectId` | `string` | — | 项目 ID |
| `id` | `int` | 1 | 请求 ID |

**RunByIndex 参数：**

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `index` | `int` | — | 项目索引 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.Run("project_001");
robot.RunByIndex(0);
robot.RunStep("project_001");
```

---

### PauseProject / ResumeProject / StopProject

```cpp
CommandResult PauseProject(int id = 1);
CommandResult ResumeProject(int id = 1);
CommandResult StopProject(int id = 1);
```

暂停、恢复、停止工程。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

---

## 发布订阅

### SubscribePublishTopic

```cpp
ClientPublishSubscription SubscribePublishTopic(
    std::string topicTy,
    std::function<void(const ClientPublishNotification&)> handler,
    int tc_milliseconds = 100);
```

订阅 TCP 主题推送。返回可释放的订阅句柄。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `topicTy` | `string` | — | 主题名，如 `PublishTopics::RobotStatus` |
| `handler` | `function<void(const ClientPublishNotification&)>` | — | 处理通知的回调；不应长时间阻塞 |
| `tcMilliseconds` | `int` | 100 | 推送周期（ms） |

**返回值：** `ClientPublishSubscription` — 可释放的订阅句柄

```cpp
auto sub = robot.SubscribePublishTopic(
    Codroid::PublishTopics::RobotStatus,
    [](const Codroid::ClientPublishNotification& n) {
        std::cout << "状态: " << n.db_json << std::endl;
    });

// 订阅在 sub.Dispose() 或析构前有效
std::this_thread::sleep_for(std::chrono::seconds(10));
sub.Dispose();
```

---

## 全局变量

### GetGlobalVars

```cpp
nlohmann::json GetGlobalVars(int id = 1);
```

获取所有全局变量。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `nlohmann::json` — 全局变量 JSON

```cpp
auto vars = robot.GetGlobalVars();
std::cout << vars.dump(2) << std::endl;
```

---

### SaveGlobalVars

```cpp
CommandResult SaveGlobalVars(const std::map<std::string, Variable>& vars, int id = 1);
```

保存全局变量。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `vars` | `map<string, Variable>` | — | 要保存的变量键值对 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.SaveGlobalVars({
    {"counter", Codroid::Variable(42, "计数器")},
    {"name", Codroid::Variable(std::string("test"), "名称")}
});
```

---

### RemoveGlobalVars

```cpp
CommandResult RemoveGlobalVars(const std::vector<std::string>& names, int id = 1);
```

删除指定全局变量。删除不存在的变量不会报错。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `names` | `vector<string>` | — | 要删除的变量名列表 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应

```cpp
robot.RemoveGlobalVars({"counter", "name"});
```

---

## 运动学

### ForwardKinematics

```cpp
std::vector<double> ForwardKinematics(const FKParams& params, int id = 1);
```

正运动学：关节空间 -> 笛卡尔空间。返回 `[x,y,z,rx,ry,rz]`，单位 mm + deg。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `params` | `FKParams` | — | 关节角、坐标系、工具等参数 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `vector<double>` — 笛卡尔位姿 `[x,y,z,rx,ry,rz]`

```cpp
Codroid::FKParams fk({0, 0, 90, 0, 90, 0});
auto tcp = robot.ForwardKinematics(fk);
```

---

### InverseKinematics

```cpp
std::vector<double> InverseKinematics(const IKParams& params, int id = 1);
```

逆运动学：笛卡尔 -> 关节空间。返回 6 个关节角度（度）。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `params` | `IKParams` | — | TCP 位姿、参考关节、外部轴等参数 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `vector<double>` — 6 个关节角度（度）

```cpp
Codroid::IKParams ik({400, 0, 300, 180, 0, 0});
ik.rj = {0, 0, 90, 0, 90, 0};
auto joints = robot.InverseKinematics(ik);
```

---

### CalculateRelativePose

```cpp
std::vector<double> CalculateRelativePose(const RelativePoseParams& params, int id = 1);
```

在用户或工具坐标系中计算相对位姿/偏移。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `params` | `RelativePoseParams` | — | 当前位姿、偏移量、坐标系类型等参数 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `vector<double>` — 计算后的位姿 `[x,y,z,rx,ry,rz]`

```cpp
Codroid::RelativePoseParams rp;
rp.pos = {400, 0, 300, 180, 0, 0};
rp.offset = {50, 0, 0, 0, 0, 0};
rp.coorType = Codroid::CoorType::User;
auto newPose = robot.CalculateRelativePose(rp);
```

---

## 机器人设置参数

### GetRobotParameters

```cpp
ClientRobotParameters GetRobotParameters(int id = 1);
```

读取工具表与用户坐标系列表。SDK 内部依次调用 `Robot/getTools`、`Robot/getCoordinates`，合并为一个 `ClientRobotParameters` 快照。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `id` | `int` | 1 | 请求 ID |

**返回值：** `ClientRobotParameters` — `valid` 为 `false` 表示获取失败。


```cpp
auto param = robot.GetRobotParameters();
if (param.valid) {
    std::cout << "默认工具: " << param.default_tool_id << std::endl;
    std::cout << "默认坐标系: " << param.default_coordinate_id << std::endl;
}
```

---

### SetDefaultToolId / SetDefaultUserCoordinateId

```cpp
CommandResult SetDefaultToolId(int toolId, int id = 1);
CommandResult SetDefaultUserCoordinateId(int coordinateId, int id = 1);
```

设置默认工具 / 默认用户坐标系编号，并切换为当前工具/坐标系、写入配置文件。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `toolId` / `coordinateId` | `int` | — | 槽位编号，0~15 |
| `id` | `int` | 1 | 请求 ID |

对应协议：`Robot/setDefaultTool`、`Robot/setDefaultCoordinate`。

```cpp
robot.SetDefaultToolId(2);
robot.SetDefaultUserCoordinateId(0);   // 0 = 世界坐标系
```

---

### SaveToolFrames / SetToolFrame

```cpp
CommandResult SaveToolFrames(const std::vector<ClientRobotFrame>& frames, int id = 1);
CommandResult SetToolFrame(int frame_id, const ClientRobotFrame& frame, int id = 1);
```

写入工具坐标系。

- `SaveToolFrames`：SDK 先调用 `Robot/getTools` 读取当前 16 槽位表，按 `frames` 中的 `id` 合并，再调用 `Robot/setTools` 写回。未提供的槽位以及名称、偏置等字段保持不变。
- `SetToolFrame`：只改一个槽位，内部同样是 `getTools` → 合并 → `setTools`。
- 单槽位写入 `frame_id` 范围 **1~15**；0 号槽位只读，`SaveToolFrames` 传入 id 0 会被忽略。

**SaveToolFrames 参数：**

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `frames` | `vector<ClientRobotFrame>` | — | 要写入的工具坐标系（id 1~15，可只传部分槽位） |
| `id` | `int` | 1 | 请求 ID |

**SetToolFrame 参数：**

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `frame_id` | `int` | — | 工具坐标系编号，1~15 |
| `frame` | `ClientRobotFrame` | — | 坐标系定义 |
| `id` | `int` | 1 | 请求 ID |

**返回值：** `CommandResult` — 控制器响应；`Robot/setTools` 成功时返回 `db: true`。

```cpp
Codroid::CodroidClient::ClientRobotFrame tool;
tool.id = 1; tool.x = 0; tool.y = 0; tool.z = 100;
tool.a = 0; tool.b = 0; tool.c = 0;
robot.SetToolFrame(1, tool);
```

---

### SaveUserCoordinateFrames / SetUserCoordinateFrame

```cpp
CommandResult SaveUserCoordinateFrames(const std::vector<ClientRobotFrame>& frames, int id = 1);
CommandResult SetUserCoordinateFrame(int frame_id, const ClientRobotFrame& frame, int id = 1);
```

写入用户坐标系，行为与工具坐标系一致：`Robot/getCoordinates` 读取当前 16 槽位 → 按 id 合并 → `Robot/setCoordinates` 写回。

- 单槽位 `frame_id` 范围 **1~15**；0 号为世界坐标系，只读，整表写入时传入 id 0 会被忽略。
- 成功时控制器返回 `db: true`。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `frames` / `frame` | `vector<ClientRobotFrame>` / `ClientRobotFrame` | — | 坐标系列表 / 单个坐标系 |
| `frame_id` | `int` | — | 用户坐标系编号，1~15（仅 `SetUserCoordinateFrame`） |
| `id` | `int` | 1 | 请求 ID |

```cpp
Codroid::CodroidClient::ClientRobotFrame coor;
coor.id = 2; coor.x = 100; coor.y = 200; coor.z = 0;
coor.a = 0; coor.b = 0; coor.c = 90;
robot.SetUserCoordinateFrame(2, coor);
```

---

### SetPayload / SetManualMoveRate / SetAutoMoveRate / SetCollisionSensitivity

```cpp
CommandResult SetPayload(int payloadId, int id = 1);
CommandResult SetManualMoveRate(int pct, int id = 1);
CommandResult SetAutoMoveRate(int pct, int id = 1);
CommandResult SetCollisionSensitivity(int sensitivity, int id = 1);
```

运行时参数设置。

**SetPayload：** `Robot/setPayload`，切换当前负载。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `payloadId` | `int` | — | 负载槽位编号，0~15 |
| `id` | `int` | 1 | 请求 ID |

**SetManualMoveRate / SetAutoMoveRate：** 手动/自动运动倍率，`pct` 范围 1~100。

**SetCollisionSensitivity：** `Robot/setCollisionSensitivity`，灵敏度范围 0~100。

```cpp
robot.SetPayload(1);
robot.SetManualMoveRate(50);
robot.SetAutoMoveRate(100);
robot.SetCollisionSensitivity(50);
```

---

### GetCurrentTool

```cpp
std::optional<ClientRobotFrame> GetCurrentTool(int id = 1);
```

读取运行时当前工具的实际 TCP（含偏置叠加后的内部值），对应 `Robot/getCurrentToolAsJsonString`。失败返回 `std::nullopt`。

```cpp
if (auto tool = robot.GetCurrentTool()) {
    std::cout << "当前工具: " << tool->x << ", " << tool->y << ", " << tool->z << std::endl;
}
```

---

### GetFlangePosition

```cpp
std::optional<ClientRobotFrame> GetFlangePosition(int id = 1);
```

按空工具、世界坐标系读取当前法兰位姿，对应 `Robot/GetFlangePosition`，常用于工具/坐标系标定取点。失败返回 `std::nullopt`。

```cpp
if (auto flange = robot.GetFlangePosition()) {
    std::cout << "法兰位姿: " << flange->x << ", " << flange->y << ", " << flange->z << std::endl;
}
```

---

### SetCurrentCoordinateId

```cpp
CommandResult SetCurrentCoordinateId(int coordinateId, int id = 1);
```

仅切换运行时当前用户坐标系，不修改默认项，不写入配置文件。对应 `Robot/SetCurrentCoordinateId`，`coordinateId` 范围 0~15。

```cpp
robot.SetCurrentCoordinateId(1);
```

---

### ToolCalibrationFourPoint

```cpp
std::optional<ClientRobotFrame> ToolCalibrationFourPoint(
    const std::vector<ClientRobotFrame>& points, int id = 1);
```

用 4 个不同姿态下同一尖点对应的法兰位姿，计算工具 TCP 位置，对应 `Robot/ToolCalibrationFourPoint`。只返回计算结果，不写入工具表；写入需再调用 `SaveToolFrames` / `SetToolFrame`。失败返回 `std::nullopt`。

| 参数 | 类型 | 说明 |
|------|------|------|
| `points` | `vector<ClientRobotFrame>` | 4 个法兰位姿（mm + 度） |
| `id` | `int` | 请求 ID |

返回的 `ClientRobotFrame` 中仅 `x` / `y` / `z` 有效。

---

### ToolCalibrationOnePoint

```cpp
std::optional<ClientRobotFrame> ToolCalibrationOnePoint(
    const ClientRobotFrame& point, int id = 1);
```

用 1 个法兰姿态计算工具姿态，对应 `Robot/ToolCalibrationOnePoint`。只返回计算结果，不写入工具表。失败返回 `std::nullopt`。

返回的 `ClientRobotFrame` 中仅 `a` / `b` / `c` 有效。

---

### CoordinateCalibration

```cpp
std::optional<ClientRobotFrame> CoordinateCalibration(
    const std::vector<ClientRobotFrame>& points, int id = 1);
```

用 3 个点（原点、X 向点、XY 平面点）计算用户坐标系，对应 `Robot/CoordinateCalibration`。只返回计算结果，不写入坐标表；写入需再调用 `SaveUserCoordinateFrames` / `SetUserCoordinateFrame`。失败返回 `std::nullopt`。

| 参数 | 类型 | 说明 |
|------|------|------|
| `points` | `vector<ClientRobotFrame>` | 3 个点的位置（mm） |
| `id` | `int` | 请求 ID |

---

## 错误处理设置

### SetThrowOnCommandError / ThrowOnCommandError

```cpp
void SetThrowOnCommandError(bool enable);
bool ThrowOnCommandError() const noexcept;
```

设置/获取错误处理模式。设为 `true` 时，指令失败将抛出 `CodroidCommandException`。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `enable` | `bool` | — | `true` 启用异常模式 |

**返回值：** `SetThrowOnCommandError` 无返回；`ThrowOnCommandError` 返回 `bool`

```cpp
robot.SetThrowOnCommandError(true);
try {
    robot.SetDo(999, 1);
} catch (const Codroid::CodroidCommandException& ex) {
    std::cerr << "控制器错误: " << ex.controller_error() << std::endl;
}
```

<div style="page-break-after: always;"></div>

# 运动 API 参考

本文档涵盖 CodroidCPP SDK 中所有与运动相关的类型，包括关节/笛卡尔点定义、运动指令、点动参数和运动等待选项。

---

## 点位类型

### JointPoint

关节空间目标点（六轴角，单位：度）。

```cpp
struct JointPoint {
    std::vector<double> jp;  // 六轴关节角（度）

    static JointPoint Degrees(std::vector<double> joints_deg);
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `jp` | `vector<double>` | 六轴关节角（度） |

| 工厂方法 | 说明 |
|----------|------|
| `JointPoint::Degrees(vector<double> joints_deg)` | 从 6 个关节角度（度）创建。数组必须恰好为长度 6。 |

**使用示例：**
```cpp
auto joints = Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0});
robot.MovJ(joints, 40, 100);
```

---

### CartesianPoint

笛卡尔末端目标点（TCP 位姿：mm + 度）。

```cpp
struct CartesianPoint {
    std::vector<double> cp;  // [x, y, z, rx, ry, rz]
    std::vector<double> rj;  // 逆解参考关节角（度）

    static CartesianPoint MmDeg(std::vector<double> pose_mm_deg);
    static CartesianPoint MmDegWithRef(std::vector<double> pose_mm_deg, std::vector<double> ref_joints_deg);
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `cp` | `vector<double>` | TCP 位姿 `[x, y, z, rx, ry, rz]` — 位置单位 mm，姿态单位度 |
| `rj` | `vector<double>` | 用于逆运动学的参考关节（6 个关节角度，度）。空时使用默认值 |

| 工厂方法 | 说明 |
|----------|------|
| `CartesianPoint::MmDeg(vector<double> pose)` | 仅使用 TCP 位姿创建（使用默认参考关节） |
| `CartesianPoint::MmDegWithRef(vector<double> pose, vector<double> refJoints)` | 使用 TCP 位姿和显式参考关节创建 |

**使用示例：**
```cpp
// 不指定参考关节
auto pose1 = Codroid::CartesianPoint::MmDeg({400, 0, 300, 180, 0, 0});

// 指定参考关节（推荐）
auto state = robot.GetRobotRealtimeState();
auto pose2 = Codroid::CartesianPoint::MmDegWithRef(
    {400, 0, 300, 180, 0, 0},
    state.joint_position
);
```

---

### MovePoint

路径段中的单个目标点（协议层）。

```cpp
struct MovePoint {
    std::vector<double> jp;
    std::vector<double> cp;
    std::vector<double> rj;
    std::vector<double> ep;

    static MovePoint Joint(JointPoint joint);
    static MovePoint Cartesian(CartesianPoint cart);
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `jp` | `vector<double>` | 关节角度（度），笛卡尔目标时为空 |
| `cp` | `vector<double>` | TCP 位姿（mm + 度），关节目标时为空 |
| `rj` | `vector<double>` | 用于逆运动学的参考关节 |
| `ep` | `vector<double>` | 外部轴 |

---

## 路径指令

### ClientMoveInstruction

路径中的一段运动指令。

```cpp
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

    static ClientMoveInstruction MovJ(ClientJointPoint target, double speed, double acceleration, double blend = -1.0);
    static ClientMoveInstruction MovJ(ClientCartesianPoint target, double speed, double acceleration, double blend = -1.0);
    static ClientMoveInstruction MovL(ClientCartesianPoint target, double speed, double acceleration, double blend = -1.0);
    static ClientMoveInstruction MovL(ClientJointPoint target, double speed, double acceleration, double blend = -1.0);
    static ClientMoveInstruction MovC(ClientCartesianPoint middle, ClientCartesianPoint target, ...);
    static ClientMoveInstruction MovCircle(ClientCartesianPoint middle, ClientCartesianPoint target, int circle_num, ...);
};
```

| 属性 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `type` | `ClientMoveType` | `MovJ` | 运动类型 |
| `speed` | `double` | 60.0 | 速度（直线 mm/s，关节 deg/s） |
| `acceleration` | `double` | 150.0 | 加速度 |
| `blend` | `double` | -1.0 | 平滑半径。与 `relative_blend` 互斥——同时设置时 `relative_blend` 无效。-1 表示无过渡 |
| `relative_blend` | `double` | -1.0 | 相对平滑比（0–100）。与 `blend` 互斥——同时设置时此属性无效 |
| `circle_num` | `int` | 1 | 整圆圈数（仅用于 `MovCircle`） |
| `target` | `ClientMovePoint` | — | 本段的目标点 |
| `middle` | `ClientMovePoint` | — | 中间/经过点（`MovC` 和 `MovCircle` 必需） |
| `coor` | `vector<double>` | {} | 用户坐标系定义 |
| `tool` | `vector<double>` | {} | 工具坐标系定义 |

**工厂方法参数参考：**

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `target` | `ClientJointPoint` / `ClientCartesianPoint` | — | 目标点 |
| `speed` | `double` | — | 速度（mm/s 或 deg/s） |
| `acceleration` | `double` | — | 加速度 |
| `blend` | `double` | -1.0 | 平滑半径。-1 表示无过渡 |

**使用示例：**
```cpp
auto state = robot.GetRobotRealtimeState();

std::vector<Codroid::ClientMoveInstruction> path = {
    Codroid::ClientMoveInstruction::MovJ(
        Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0}), 40, 100),
    Codroid::ClientMoveInstruction::MovL(
        Codroid::CartesianPoint::MmDegWithRef({400, 0, 300, 180, 0, 0}, state.joint_position),
        150, 500)
};
robot.Move(path);
```

---

## 运动类型枚举

### ClientMoveType

```cpp
enum class ClientMoveType {
    MovJ,       // 关节运动
    MovL,       // 直线（笛卡尔）
    MovC,       // 圆弧（经由中间点）
    MovCircle   // 整圆/多圈
};
```

| 名称 | 说明 |
|------|------|
| `MovJ` | 关节运动 |
| `MovL` | 直线（笛卡尔）运动 |
| `MovC` | 圆弧运动（经由中间点） |
| `MovCircle` | 整圆/多圈运动 |

---

## 阻塞运动参数

### MotionWaitOptions

配置 SDK 等待运动完成的方式。

> **v2.1.10 变更**：完成判定仅依据 CRI `InMotion` 标志，容差字段已废弃。

```cpp
struct MotionWaitOptions {
    double timeout_s = 60.0;
    double poll_interval_s = 0.05;
    double cri_stale_timeout_s = 0.5;
    int settled_samples = 3;
};
```

| 属性 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `timeout_s` | `double` | 60.0 | 等待运动完成的最长时间（秒） |
| `poll_interval_s` | `double` | 0.05 | 检查运动状态的轮询间隔（秒） |
| `cri_stale_timeout_s` | `double` | 0.5 | CRI 数据被视为过期的最长时间（秒） |
| `settled_samples` | `int` | 3 | 确认运动完成所需的连续稳定采样数 |

**使用示例：**
```cpp
// 使用默认选项
robot.MovJSync(Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0}), 40, 100);

// 自定义等待选项
Codroid::MotionWaitOptions wait;
wait.timeout_s = 120.0;
wait.poll_interval_s = 0.02;
wait.settled_samples = 5;
robot.MovLSync(target, 50, 200, wait);
```

---

## MoveTo 参数

### MoveToType

```cpp
enum class MoveToType : int {
    Stop = -1,       // 停止 MoveTo
    Home = 0,        // 回 Home
    Safe = 1,        // 回安全位
    Candle = 2,      // 回 Candle 位
    Packing = 3,     // 回 Packing 位
    Joint = 4,       // 关节规划到目标
    Line = 5,        // 直线规划到目标
    ResumePoint = 6  // 恢复程序执行
};
```

| 名称 | 值 | 说明 |
|------|-----|------|
| `Stop` | -1 | 停止 MoveTo 操作 |
| `Home` | 0 | 原点位置 |
| `Safe` | 1 | 安全位置 |
| `Candle` | 2 | 烛台（垂直）位置 |
| `Packing` | 3 | 打包（运输）位置 |
| `Joint` | 4 | 关节规划运动到目标 |
| `Line` | 5 | 直线规划运动到目标 |
| `ResumePoint` | 6 | 恢复程序执行 |

### MoveToParams

```cpp
struct MoveToParams {
    MoveToType type = MoveToType::Home;
    MoveToTarget target;
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `type` | `MoveToType` | 目标类型 |
| `target` | `MoveToTarget` | 规划目标点（仅 Joint/Line 时需要） |

---

## Jog 参数

### JogMode

```cpp
enum class JogMode {
    Joint = 1,  // 关节点动
    Line = 2    // 直线点动
};
```

| 名称 | 值 | 说明 |
|------|-----|------|
| `Joint` | 1 | 点动单个关节 |
| `Line` | 2 | 在笛卡尔空间中直线点动 |

### JogParams

```cpp
struct JogParams {
    JogMode mode = JogMode::Line;
    double speed = 0.0;
    int index = 1;
    CoorType coorType = CoorType::User;
    int coorId = 1;
};
```

| 属性 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `mode` | `JogMode` | `Line` | 点动模式：关节或直线 |
| `speed` | `double` | 0.0 | 点动速度（-1~1 的比例） |
| `index` | `int` | 1 | 轴号或方向 |
| `coorType` | `CoorType` | `User` | 坐标系类型：用户或工具 |
| `coorId` | `int` | 1 | 坐标系 ID |

<div style="page-break-after: always;"></div>

# 力控 API 参考

本章说明 CodroidCPP SDK 对力控工艺包（Compliance / ConstForce / Contact / Search）action 指令的封装，涵盖零力校准、力控初始化、四种工艺模式的配置与切换、运行中调参、状态读取与安全参数设置。

> 对应控制器固件：力控工艺包。C++ 接口入口为 `Codroid::CodroidClient`（`#include "Codroid/client.hpp"`）。

---

## 快速开始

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

> `Enable*` 返回成功仅代表控制器已受理；`state` 达到 `10`–`13` 才表示模式已生效。

---

## 枚举与单位

### 力控枚举

| 枚举 | 值 | 说明 |
|------|----|------|
| `ForceFrame` | `Tcp=0`、`User=1`、`World=2` | 力控坐标系 |
| `ForceAxisMode` | `Position=0`、`Force=1`、`Compliant=2` | 逐轴模式 |
| `ForceHealth` | `Ok=0`、`Invalid=1`、`Timeout=2`、`Saturated=3`、`PacketLoss=4` | 外力数据健康状态 |
| `ForceSessionState` | `Disabled=0`、`Pending=1`、`Stopping=2`、`Switching=3`、`Error=4`、`Compliance=10`、`ConstForce=11`、`Contact=12`、`Search=13` | 会话状态 |
| `ForceMode` | `None=0`、`Compliance=1`、`ConstForce=2`、`Contact=3`、`Search=4` | 工艺模式（切换中为目标模式） |
| `ForceErrorFlags` | `Overforce=1`、`ContactMiss=2`、`SearchTimeout=4` | `error_flags` 位标志 |
| `ForceSearchPatternType` | `Lissajous`、`Spiral`、`Sine` | 法面搜索曲线类型 |

`HasForceErrorFlag(flags, ForceErrorFlags::Overforce)` 用于判断某个错误位是否置位。

### 单位约定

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

## 数据类型

### 参数结构

#### ForceCtrlInitParams

`InitForceCtrl` 的参数。

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `frame` | `ForceFrame` | `Tcp` | 力控坐标系 |
| `user_frame_rpy` | `std::optional<std::array<double,3>>` | 空 | 用户系姿态（deg）；`frame == User` 时必填，其它坐标系禁止传入 |
| `damping` | `std::optional<ForceVector6>` | 空 | 阻尼；省略用控制器默认 `[250,250,250,7.5,7.5,7.5]` |

#### ForceComplianceParams

`InitCompliance` 的参数。

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `axis_mode` | `ForceAxisModes` | 全 `Position` | 逐轴 `0`/`2`，至少一个非位置 |
| `stiffness` | `std::optional<ForceVector6>` | 空 | 柔顺轴刚度；省略用 `[800,800,800,50,50,50]` |

#### ForceConstForceParams

`InitConstForce` 的参数。

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `axis_mode` | `ForceAxisModes` | 全 `Position` | 逐轴 `0`/`1`/`2`，至少一个非位置 |
| `desired_force` | `ForceVector6` | 全 0 | 带符号期望力，仅力控轴生效 |
| `stiffness` | `std::optional<ForceVector6>` | 空 | 柔顺轴刚度 |
| `modulation_freq_hz` | `std::optional<ForceVector6>` | 空 | 叠加正弦力频率（Hz），0 = 不调制 |
| `modulation_amplitude` | `std::optional<ForceVector6>` | 空 | 叠加正弦力幅值（N / N·m） |

#### ForceContactParams

`InitContact` 的参数。

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `contact_axis` | `int` | 2 | 接触轴：0 X / 1 Y / 2 Z |
| `contact_force` | `double` | 0 | 接触力（N，带符号，指向工件为负；绝对值须大于 epsilon） |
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

`InitForceSearch` 的参数。

| 字段 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `hole_axis` | `int` | 2 | 孔轴：0 X / 1 Y / 2 Z |
| `press_force` | `double` | 0 | 孔轴压紧力（N，带符号） |
| `axis_mode` | `std::optional<ForceAxisModes>` | 空 | 省略用 `[2,2,2,2,2,2]`；孔轴、法面轴会被控制器覆盖 |
| `stiffness` | `std::optional<ForceVector6>` | 空 | 省略用 `[400,400,400,25,25,25]`，孔轴覆盖为 `0` |
| `sink_depth` | `std::optional<double>` | 空 | 沉入深度判据（mm，> 0）；省略用 3 |
| `radial_gap` | `std::optional<double>` | 空 | 径向间隙判据（mm，<= 0 关闭）；省略用 0 |
| `radial_window_ms` | `std::optional<double>` | 空 | 径向判定窗长（ms，> 0）；省略用 1000 |
| `timeout_ms` | `std::optional<double>` | 空 | 最大搜索时间（ms，> 0）；省略用 15000 |
| `orient_search_axis` | `std::optional<int>` | 空 | 姿态搜索轴：0 Rx / 1 Ry / 2 Rz；省略用 2 |
| `orient_search_amp` | `std::optional<double>` | 空 | 姿态搜索幅值（N·m，0 = 关闭）；省略用 0 |
| `orient_search_freq` | `std::optional<double>` | 空 | 姿态搜索频率（Hz，> 0）；省略用 0.5 |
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
auto liss   = Codroid::ForceSearchPattern::Lissajous(5.0, 1.0, 6.283);
auto spiral = Codroid::ForceSearchPattern::Spiral(0.5, 5.0, 1.0, "pingpong");
auto sine   = Codroid::ForceSearchPattern::Sine();
```

| 曲线 | 字段 | 单位 | 默认 |
|------|------|------|------|
| lissajous | `amplitude` / `freq_hz` / `period` | N / Hz / s | 5 / 1 / 6.283 |
| spiral | `amplitude_step_per_rev` / `freq_hz` / `max_amplitude` / `sweep` | N/圈 / 圈/s / N / 字符串 | 1 / 0.5 / 5 / `"pingpong"` |
| sine | `u` / `v`（`ForceSineAxisPattern`） | 见字段 | u 偏置 3 N、v 相位 90° |

`ForceSineAxisPattern` 字段：`amplitude_slope`（N/s）、`amplitude_offset`（N）、`max_amplitude`（N）、`freq_hz`（Hz）、`phase_deg`（deg）。

#### ForceTuneParams

`TuneForceParams` 的参数：只修改出现的字段，`switch_time_ms` 默认 250 ms。

| 字段 | 类型 | 说明 |
|------|------|------|
| `stiffness` | `std::optional<ForceVector6>` | 刚度（N/m、N·m/rad，逐轴 >= 0） |
| `damping` | `std::optional<ForceVector6>` | 阻尼（N·s/m、N·m·s/rad，逐轴 > 0，修改后常驻） |
| `desired_force` | `std::optional<ForceVector6>` | 期望力（仅恒力模式生效） |
| `switch_time_ms` | `std::optional<double>` | 本次过渡时长（ms），省略用 250 |

#### ForceOverforceProtectionParams

`SetOverforceProtection` 的参数：部分更新。

| 字段 | 类型 | 说明 |
|------|------|------|
| `enable` | `std::optional<bool>` | 总开关，省略不变（初始 `true`） |
| `force_threshold` | `std::optional<ForceVector6>` | 各方向阈值（N / N·m），0 = 不监测 |
| `hold_ms` | `std::optional<double>` | 超阈持续时间（ms），0 = 立即触发 |

#### ForceDataHealthParams

`SetForceDataHealth` 的参数：部分更新。

| 字段 | 类型 | 说明 |
|------|------|------|
| `enable` | `std::optional<bool>` | 总开关，省略不变（初始 `true`） |
| `timeout_ms` | `std::optional<double>` | 数据更新超时（ms），初始 100 |
| `max_packet_loss_ratio` | `std::optional<double>` | 滑窗丢包率上限 [0,1]，初始 0.875 |
| `packet_loss_window` | `std::optional<int>` | 丢包统计窗长（周期数），初始 1000 |
| `force_saturation` | `std::optional<double>` | 力量程饱和阈值（N），< 1e-3 不检测 |
| `torque_saturation` | `std::optional<double>` | 力矩量程饱和阈值（N·m），< 1e-3 不检测 |

### 状态结构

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
| `axis_mode` | `ForceAxisModes` | 当前逐轴模式（切换中为目标表） |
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
| `success` / `msg` | `bool` / `std::string` | 力控未初始化时 `success` 为 `false` |
| `contact_state` | `int` | `-2` 扎空 / `-1` 未启动 / `0` 已接触 / `1` 按压中 |
| `is_contact` | `bool` | 等于 `contact_state == 0` |
| `contact_axis` | `int` | 0/1/2；非接触模式为 `-1` |
| `travel` | `double` | 沿按压方向的行程（mm） |
| `has_contact_pose` | `bool` | 是否解析到 `contactPose` |
| `contact_pose` | `ForceVector6` | 判定时刻的基座系位姿（mm + deg RPY） |

#### ClientForceSearchState（`GetForceSearchState`）

| 字段 | 类型 | 说明 |
|------|------|------|
| `success` / `msg` | `bool` / `std::string` | 力控未初始化时 `success` 为 `false` |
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

## 接口说明

所有接口的 `id` 参数为请求序号（默认 1）。返回值 `CommandResult::Ok()` 为 `true` 表示**已受理**；失败时 `error_msg` 包含控制器 `msg` 或框架错误。

### 零力校准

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

### 初始化力控

```cpp
CommandResult InitForceCtrl(const ForceCtrlInitParams& params, int id = 1);
```

- 仅 `state == Disabled` 时受理。
- **会清空四种工艺模式已配置的参数表**，之后须重新 `Init*` 再 `Enable*`。
- `frame == User` 时必须提供 `user_frame_rpy`；其它坐标系传入该字段会在本地抛 `std::invalid_argument`。

### 配置工艺模式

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

### 进入 / 切换模式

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

### 运行中调参

```cpp
CommandResult TuneForceParams(const ForceTuneParams& params, int id = 1);
```

- 仅在柔顺（`state == 10`）或恒力（`state == 11`）模式受理；接触/搜孔及其它状态返回 `16121`。
- `success == true` 表示过渡已开始，过渡期间 `state` 为 `3`。
- `switch_time_ms < 0` 时本地抛 `std::invalid_argument`。

### 停止力控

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

### 状态获取

```cpp
ClientForceControlState GetForceState(int id = 1);
ClientContactState GetContactState(int id = 1);
ClientForceSearchState GetForceSearchState(int id = 1);
```

- 三条指令均无入参，只读快照，不改变会话。
- 力控未初始化时，`GetContactState` / `GetForceSearchState` 的 `success` 为 `false`；SDK **不**将其视为异常。
- 通信错误时 `success == false`、`msg` 为错误说明；`SetThrowOnCommandError(true)` 时抛 `CodroidCommandException`。

### 安全参数

```cpp
CommandResult SetOverforceProtection(const ForceOverforceProtectionParams& params, int id = 1);
CommandResult SetForceDataHealth(const ForceDataHealthParams& params, int id = 1);
```

- 两条指令都是**部分更新**：只改请求中出现的字段，未出现的保持原值。
- 任何状态均可调用，下一控制周期生效。

### 阻塞辅助

```cpp
int DoContact(double timeout_s = 60.0, double poll_interval_s = 0.1);
int DoForceSearch(double timeout_s = 60.0, double poll_interval_s = 0.1);
```

- `DoContact`：调用 `EnableContact` 后轮询 `GetForceState`，直到 `contact_state` 为 `0`（已接触）或 `-2`（扎空）；返回该值。
- `DoForceSearch`：调用 `EnableForceSearch` 后轮询，直到 `search_state` 为 `0`（落孔）或 `-2`（超时）；返回该值。
- 受理被拒绝、过力、通信失败或整体超时时抛 `CodroidException`。
- **会真实启动力控并可能带动机器人运动**，调用前须确认安全条件。

---

## 状态机与错误

### 会话状态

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

### 错误标志

| 位 | 值 | 含义 | 清除方式 |
|----|----|------|----------|
| bit0 | 1 | 过力 | 力低于恢复比例后自动清除，`state` 回到过力前状态 |
| bit1 | 2 | 扎空（粘性） | 对应 `EnableContact` 受理成功，或退出到 `Disabled` |
| bit2 | 4 | 搜孔超时（粘性） | 对应 `EnableForceSearch` 受理成功，或退出到 `Disabled` |

粘性错误时可直接 `InitContact` / `InitForceSearch` 后重新 `Enable*` 原地重试，不必先 `StopForceCtrl`。过力与粘性位同时存在时按过力处理。

### 子状态

| `contact_state` | 含义 | `search_state` | 含义 |
|-----------------|------|----------------|------|
| `-2` | 扎空 | `-2` | 搜孔超时 |
| `-1` | 未启动 / 已退出 | `-1` | 未启动 / 已退出 |
| `0` | 已接触（`contacted` 表切换完成） | `0` | 已落孔（`found` 表切换完成） |
| `1` | 按压中 / 表切换中 | `1` | 按压中 |
| | | `2` | 法面搜索中 / 表切换中 |

---

## 安全机制

以下监控默认开启：

- **过力保护**：进入力控后生效。超阈先保护性停止（`16109`，`Error` bit0）；持续不低于阈值达 `escalateMs` 则紧急停止（`16112`）并退出力控。
- **扎空**：`16108`，接触轴切位置模式并卸压，`Error` bit1（粘性）。
- **搜孔超时**：`16120`，孔轴保持力控、期望力与曲线力降到 0，`Error` bit2（粘性）。
- **搜孔共振**：`EnableForceSearch` 受理时校验法面位移增益，超过配置阈值则拒绝。
- **输出限幅**：任务空间力/力矩模长限制。
- **数据健康**：超时、饱和、丢包或数值无效时退出力控并保位，事件 `16116`–`16119`。

---

## 完整示例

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

<div style="page-break-after: always;"></div>

# 数据类型与枚举

## 通信相关

### CommandResult

大多数 TCP 指令返回的结果。

```cpp
struct CommandResult {
    int id = 0;
    std::string ty;
    std::string error_msg;
    std::string raw_json;

    bool Ok() const noexcept;
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `id` | `int` | 请求 ID |
| `ty` | `string` | 响应类型 / 路由 |
| `error_msg` | `string` | 错误信息（空表示成功） |
| `raw_json` | `string` | 完整响应 JSON |

| 方法 | 返回类型 | 说明 |
|------|----------|------|
| `Ok()` | `bool` | `error_msg` 为空返回 `true` |

---

## 实时数据

### ClientRealtimeState

CRI 实时数据快照，包含关节位置、TCP 位姿、状态标志等。

#### 时间戳

| 属性 | 类型 | 说明 |
|------|------|------|
| `timestamp_ms` | `int64_t` | 控制器端的时间戳，单位为毫秒 |
| `data_valid` | `bool` | 数据是否有效 |

#### 状态标志

| 属性 | 类型 | 说明 |
|------|------|------|
| `status1_raw` | `uint16_t` | 控制器原始状态寄存器 1 |
| `status2_raw` | `uint16_t` | 控制器原始状态寄存器 2 |
| `project_running` | `bool` | 当前是否有程序在运行 |
| `project_stopped` | `bool` | 程序是否已停止 |
| `project_paused` | `bool` | 程序是否处于暂停状态 |
| `enabling` | `bool` | 使能开关是否处于激活状态 |
| `not_enabled` | `bool` | 机器人未处于使能状态 |
| `manual_mode` | `bool` | 当前是否为手动操作模式 |
| `dragging` | `bool` | 机器人是否处于拖动示教状态 |
| `in_motion` | `bool` | 机器人当前是否有轴在运动 |
| `collision_stopped` | `bool` | 机器人是否因检测到碰撞而停止 |
| `in_safety_position` | `bool` | 机器人是否已到达安全位置 |
| `has_alarm` | `bool` | 控制器是否有活跃的报警信息 |
| `simulation_mode` | `bool` | 控制器是否运行在仿真模式下 |
| `emergency_stop_pressed` | `bool` | 急停按钮是否被按下 |
| `rescue_mode` | `bool` | 机器人是否处于碰撞救援模式 |
| `auto_mode` | `bool` | 控制器是否处于自动运行模式 |
| `remote_mode` | `bool` | 控制器是否处于远程控制模式 |
| `realtime_control_mode` | `bool` | 控制器是否处于实时控制模式 |
| `cri_error_code` | `uint8_t` | CRI 协议层的错误代码 |

#### 关节数据

| 属性 | 类型 | 说明 |
|------|------|------|
| `joint_position` | `vector<double>` | 各关节的当前角度，单位为度 |
| `joint_velocity` | `vector<double>` | 各关节的当前角速度 |
| `joint_output_torque` | `vector<double>` | 各关节的当前输出力矩百分比 |
| `joint_external_force` | `vector<double>` | 各关节检测到的外部力 |

#### TCP 数据

| 属性 | 类型 | 说明 |
|------|------|------|
| `tcp_pose` | `vector<double>` | 工具中心点位姿，XYZ 单位 mm，ABC 单位度 |
| `tcp_velocity` | `vector<double>` | 工具中心点的六维速度 |
| `tcp_linear_velocity_mm_s` | `double` | 工具中心点的线速度标量值 |

#### 外部轴

| 属性 | 类型 | 说明 |
|------|------|------|
| `external_axis_position` | `vector<double>` | 外部轴（如导轨、转台）的位置数组 |

---

## IO 相关

### ClientIoInfo / ClientRegisterInfo

```cpp
struct ClientIoInfo {
    std::string type;
    int port = 0;
    double value = 0.0;
};

struct ClientRegisterInfo {
    int address = 0;
    double value = 0.0;
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `type` | `string` | IO 类型字符串 |
| `port` | `int` | 端口号 |
| `value` | `double` | 值 |
| `address` | `int` | 寄存器地址 |

---

## 机器人设置

### ClientRobotFrame / ClientRobotPayload

```cpp
struct ClientRobotFrame {
    int id = 0;
    double x = 0.0, y = 0.0, z = 0.0;
    double a = 0.0, b = 0.0, c = 0.0;
};

struct ClientRobotPayload {
    int id = 0;
    double m = 0.0;
    double mx = 0.0, my = 0.0, mz = 0.0;
};
```

**ClientRobotFrame 属性：**

| 属性 | 类型 | 说明 |
|------|------|------|
| `id` | `int` | 坐标系槽位编号（0~15） |
| `x`, `y`, `z` | `double` | 位置偏移（mm） |
| `a`, `b`, `c` | `double` | 姿态角度（度） |

**ClientRobotPayload 属性：**

| 属性 | 类型 | 说明 |
|------|------|------|
| `id` | `int` | 负载配置槽位编号 |
| `m` | `double` | 负载质量（kg） |
| `mx`, `my`, `mz` | `double` | 质心偏移（mm） |

> 协议 2.2.9 未定义负载表读写接口；`ClientRobotPayload` 仅用于兼容 `ClientRobotParameters.payload` 字段。

### ClientRobotParameters

```cpp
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
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `valid` | `bool` | 数据是否有效（获取失败为 false） |
| `default_tool_id` | `int` | 当前工具坐标系编号（0~15） |
| `default_payload_id` | `int` | 协议 2.2.9 未提供，恒为 0 |
| `default_coordinate_id` | `int` | 当前用户坐标系编号（0~15） |
| `max_payload` | `double` | 协议 2.2.9 未提供，恒为 0 |
| `tool` | `vector<ClientRobotFrame>` | 工具表，16 项（id 0~15） |
| `payload` | `vector<ClientRobotPayload>` | 协议 2.2.9 未提供，为空 |
| `coordinate` | `vector<ClientRobotFrame>` | 用户坐标系表，16 项（id 0~15） |

---

## 主题推送

### ClientPublishNotification

```cpp
struct ClientPublishNotification {
    std::string ty;
    std::string db_json;
    std::string raw_json;
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `ty` | `string` | 主题类型 |
| `db_json` | `string` | 业务载荷的 JSON 字符串 |
| `raw_json` | `string` | 完整 JSON 文本 |

### ClientPublishSubscription

```cpp
class ClientPublishSubscription {
public:
    void Dispose();
    bool IsValid() const noexcept;
};
```

| 方法 | 说明 |
|------|------|
| `Dispose()` | 提前结束订阅（与析构效果类似） |
| `IsValid()` | 是否仍绑定有效内部资源 |

---

## 全局变量

### Variable

```cpp
struct Variable {
    std::string val;
    std::string nm;

    template<typename T>
    Variable(const T& value, const std::string& note = "");
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `val` | `string` | 变量的 JSON 值字符串 |
| `nm` | `string` | 变量的备注名称 |

---

## 运动学

### FKParams / IKParams

```cpp
struct FKParams {
    std::vector<double> jp;
    std::vector<double> coor, tool, ep;
};

struct IKParams {
    std::vector<double> cp;
    std::vector<double> rj;
    std::vector<double> ep;
};
```

**FKParams 属性：**

| 属性 | 类型 | 说明 |
|------|------|------|
| `jp` | `vector<double>` | 6 个关节角度（度） |
| `coor` | `vector<double>` | 用户坐标系 |
| `tool` | `vector<double>` | 工具坐标系 |
| `ep` | `vector<double>` | 外部轴位置 |

**IKParams 属性：**

| 属性 | 类型 | 说明 |
|------|------|------|
| `cp` | `vector<double>` | TCP 位姿 [x,y,z,rx,ry,rz]（mm + 度） |
| `rj` | `vector<double>` | 参考关节角（度） |
| `ep` | `vector<double>` | 外部轴位置 |

### RelativePoseParams

```cpp
struct RelativePoseParams {
    std::vector<double> pos;
    std::vector<double> offset;
    CoorType coorType = CoorType::Tool;
    std::vector<double> posCoor;
    std::vector<double> coor;
};
```

| 属性 | 类型 | 说明 |
|------|------|------|
| `pos` | `vector<double>` | 世界坐标系中的当前 TCP 位姿 |
| `offset` | `vector<double>` | [dx,dy,dz,drx,dry,drz] 偏移量 |
| `coorType` | `CoorType` | 用户或工具坐标系 |
| `posCoor` | `vector<double>` | 位置坐标系中的 TCP 位姿 |
| `coor` | `vector<double>` | 用户坐标系定义 |

---

## 异常类

### CodroidException / CodroidCommandException

```cpp
class CodroidException : public std::runtime_error {
public:
    explicit CodroidException(const std::string& message);
};

class CodroidCommandException : public CodroidException {
public:
    int request_id() const noexcept;
    const std::string& command_ty() const noexcept;
    const std::string& controller_error() const noexcept;
    const std::string& raw_response_json() const noexcept;
};
```

**CodroidCommandException 属性：**

| 属性 | 类型 | 说明 |
|------|------|------|
| `request_id()` | `int` | 用于匹配请求与响应的标识符 |
| `command_ty()` | `string` | 字符串标识符，表示哪个 CRI 命令失败 |
| `controller_error()` | `string` | 控制器返回的错误描述 |
| `raw_response_json()` | `string` | 完整响应 JSON，可用于进一步诊断 |

---

## 固件版本常量

```cpp
inline constexpr const char* MinControllerFirmware = "2.3.3.43";
```

<div style="page-break-after: always;"></div>

# CRI 实时数据与控制 API 参考

## CRI 数据推送

### StartCriDataPush / StopCriDataPush

```cpp
CommandResult StartCriDataPush(const std::string& udpIp, int udpPort, int id = 1);
CommandResult StopCriDataPush(int id = 1);
CommandResult StopCriDataPush(const std::string& udpIp, int udpPort, int id = 1);
```

### WaitForCriData

```cpp
void WaitForCriData(double timeout_s = 5.0);
```

### GetRobotRealtimeState

```cpp
ClientRealtimeState GetRobotRealtimeState() const;
```

### SetCriDataReceived

```cpp
void SetCriDataReceived(std::function<void(const ClientRealtimeState&)> cb);
```

---

## CRI 实时控制

### StartCriControl / StopCriControl

```cpp
CommandResult StartCriControl(int filterType, int durationMs, int startBuffer, int id = 1);
CommandResult StopCriControl(int id = 1);
```

---

## CriRealtimeDispatcher

向控制器 CRI 实时控制 UDP 端口发送 64 字节指令帧。

```cpp
#include "Codroid/cri_realtime_dispatcher.hpp"
```

### 构造函数

```cpp
explicit CriRealtimeDispatcher(std::string controller_ip, int controller_udp_port = 9030,
                               bool convert_to_si = true);
```

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `controller_ip` | `string` | — | 机器人控制器的 IP 地址 |
| `controller_udp_port` | `int` | 9030 | 发送命令的 UDP 端口 |
| `convert_to_si` | `bool` | `true` | 若为 `true`，发送前将度转换为弧度、毫米转换为米 |

### SendCommand

```cpp
void SendCommand(const std::array<double, 6>& position6, TrajectorySpace space);
```

| 参数 | 类型 | 说明 |
|------|------|------|
| `position6` | `array<double, 6>` | 目标位置，必须为 6 个元素 |
| `space` | `TrajectorySpace` | 坐标空间：`Joint` 或 `Cartesian` |

```cpp
CriRealtimeDispatcher dispatcher("192.168.8.136");
dispatcher.SendCommand({0, 0, 90, 0, 90, 0}, TrajectorySpace::Joint);
```

### SendTrajectory

```cpp
void SendTrajectory(const std::vector<TrajectoryPoint>& trajectory, TrajectorySpace space, int period_ms,
                    const std::atomic<bool>* cancel = nullptr);
```

| 参数 | 类型 | 说明 |
|------|------|------|
| `trajectory` | `vector<TrajectoryPoint>` | 要发送的轨迹点序列 |
| `space` | `TrajectorySpace` | 坐标空间：`Joint` 或 `Cartesian` |
| `period_ms` | `int` | 相邻点之间的时间间隔（毫秒） |
| `cancel` | `atomic<bool>*` | 取消标志（可选） |

```cpp
CriRealtimeDispatcher dispatcher("192.168.8.136", 9030, true);
dispatcher.SendTrajectory(trajectory, TrajectorySpace::Joint, 4);
```

### Close / IsOpen

```cpp
void Close() noexcept;
bool IsOpen() const noexcept;
```

---

## TrajectoryGenerator

离线轨迹生成。

```cpp
#include "Codroid/trajectory_generator.hpp"
```

### Generate

```cpp
static std::vector<TrajectoryPoint> Generate(const std::array<double, 6>& start,
                                             const std::array<double, 6>& target,
                                             const TrajectoryRequest& request);
```

| 参数 | 类型 | 说明 |
|------|------|------|
| `start` | `array<double, 6>` | 起始位置 |
| `target` | `array<double, 6>` | 目标位置 |
| `request` | `TrajectoryRequest` | 轨迹生成参数 |

**返回值：** `vector<TrajectoryPoint>` — 轨迹点序列

```cpp
auto start = std::array<double, 6>{0, 0, 90, 0, 90, 0};
auto target = std::array<double, 6>{10, 20, 45, 0, 60, 30};

Codroid::TrajectoryRequest request;
request.space = Codroid::TrajectorySpace::Joint;
request.duration_s = 2.0;
request.frequency_hz = 250;

auto trajectory = Codroid::TrajectoryGenerator::Generate(start, target, request);
```

### GenerateMultiSegment

```cpp
static std::vector<TrajectoryPoint> GenerateMultiSegment(const std::vector<std::array<double, 6>>& waypoints,
                                                         const TrajectoryRequest& request);
```

---

## TrajectoryRequest

```cpp
struct TrajectoryRequest {
    TrajectorySpace space = TrajectorySpace::Joint;
    TrajectoryProfile profile = TrajectoryProfile::Trapezoidal;
    double duration_s = 1.0;
    double frequency_hz = 250.0;
    double max_velocity = 0.0;
    double max_acceleration = 0.0;
    double max_jerk = 0.0;
};
```

| 属性 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `space` | `TrajectorySpace` | `Joint` | 轨迹的坐标空间 |
| `profile` | `TrajectoryProfile` | `Trapezoidal` | 运动曲线类型 |
| `duration_s` | `double` | 1.0 | 总时长（秒） |
| `frequency_hz` | `double` | 250.0 | 采样频率（赫兹） |
| `max_velocity` | `double` | 0.0 | 最大速度 |
| `max_acceleration` | `double` | 0.0 | 最大加速度 |
| `max_jerk` | `double` | 0.0 | 最大加加速度 |

### TrajectorySpace / TrajectoryProfile

```cpp
enum class TrajectorySpace { Joint, Cartesian };
enum class TrajectoryProfile { Cubic, Trapezoidal };
```

| 名称 | 说明 |
|------|------|
| `TrajectorySpace::Joint` | 关节空间：位置为关节角度 |
| `TrajectorySpace::Cartesian` | 笛卡尔空间：位置为工具位姿 |
| `TrajectoryProfile::Cubic` | 三次多项式曲线：平滑加减速 |
| `TrajectoryProfile::Trapezoidal` | 梯形速度曲线 |

---

## 完整示例

```cpp
#include "Codroid/client.hpp"
#include "Codroid/cri_realtime_dispatcher.hpp"
#include "Codroid/trajectory_generator.hpp"

// 1. 连接
Codroid::CodroidClient robot;
robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");

// 2. 启动 CRI 推送
robot.StartCriDataPush("192.168.8.150", 9030);
robot.WaitForCriData(5.0);

// 3. 启动实时控制
robot.StartCriControl(1, 4, 5);

// 4. 等待实时控制模式生效
while (!robot.GetRobotRealtimeState().realtime_control_mode) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
}

// 5. 生成轨迹
auto state = robot.GetRobotRealtimeState();
std::array<double, 6> start;
for (int i = 0; i < 6; i++) start[i] = state.joint_position[i];

Codroid::TrajectoryRequest request;
request.space = Codroid::TrajectorySpace::Joint;
request.duration_s = 2.0;
request.frequency_hz = 250;

auto trajectory = Codroid::TrajectoryGenerator::Generate(
    start, {10, 0, 90, 0, 90, 0}, request);

// 6. 下发轨迹
Codroid::CriRealtimeDispatcher dispatcher("192.168.8.136", 9030, true);
dispatcher.SendTrajectory(trajectory, Codroid::TrajectorySpace::Joint, 4);

// 7. 清理
robot.StopCriControl();
robot.StopCriDataPush();
robot.Disconnect();
```

<div style="page-break-after: always;"></div>

# IO 与寄存器 API 参考

## 数字量 IO

### GetDi / GetDo

```cpp
int GetDi(int port, int id = 1);
int GetDo(int port, int id = 1);
```

### SetDo

```cpp
CommandResult SetDo(int port, int value, int id = 1);
```

---

## 模拟量 IO

### GetAi / GetAo

```cpp
double GetAi(int port, int id = 1);
double GetAo(int port, int id = 1);
```

### SetAo

```cpp
CommandResult SetAo(int port, double value, int id = 1);
```

---

## 寄存器

### GetRegisterValue / GetRegisterValues

```cpp
double GetRegisterValue(int address, int id = 1);
std::vector<ClientRegisterInfo> GetRegisterValues(const std::vector<int>& addresses, int id = 1);
```

### SetRegisterValue

```cpp
CommandResult SetRegisterValue(int address, double value, int id = 1);
```

---

## 完整示例

```cpp
#include "Codroid/client.hpp"

Codroid::CodroidClient robot;
robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");

// IO 操作
int di0 = robot.GetDi(0);
robot.SetDo(10, di0);

double ai0 = robot.GetAi(0);
robot.SetAo(0, 3.3);

// 寄存器操作
double value = robot.GetRegisterValue(49100);
robot.SetRegisterValue(49100, value + 1);

// 批量读取
std::vector<int> addresses = {49100, 49101, 49102};
auto values = robot.GetRegisterValues(addresses);

robot.Disconnect();
```

<div style="page-break-after: always;"></div>

# 辅助工具 API 参考

## 主题订阅

### SubscribePublishTopic

```cpp
ClientPublishSubscription SubscribePublishTopic(
    std::string topicTy,
    std::function<void(const ClientPublishNotification&)> handler,
    int tc_milliseconds = 100);
```

### 可用主题

| 主题 | 说明 |
|------|------|
| `publish/ProjectState` | 工程运行状态 |
| `publish/VarUpdate` | 变量更新 |
| `publish/RobotStatus` | 机器人状态 |
| `publish/RobotPosture` | 机器人位姿 |
| `publish/RobotCoordinate` | 坐标系 |
| `publish/Log` | 日志 |
| `publish/Error` | 错误 |

### PublishTopics 常量

```cpp
struct PublishTopics {
    static constexpr const char* ProjectState = "publish/ProjectState";
    static constexpr const char* VarUpdate = "publish/VarUpdate";
    static constexpr const char* RobotStatus = "publish/RobotStatus";
    static constexpr const char* RobotPosture = "publish/RobotPosture";
    static constexpr const char* RobotCoordinate = "publish/RobotCoordinate";
    static constexpr const char* Log = "publish/Log";
    static constexpr const char* Error = "publish/Error";
};
```

---

## 全局变量

### GetGlobalVars / SaveGlobalVars / RemoveGlobalVars

```cpp
nlohmann::json GetGlobalVars(int id = 1);
CommandResult SaveGlobalVars(const std::map<std::string, Variable>& vars, int id = 1);
CommandResult RemoveGlobalVars(const std::vector<std::string>& names, int id = 1);
```

---

## 运动学

### ForwardKinematics / InverseKinematics

```cpp
std::vector<double> ForwardKinematics(const FKParams& params, int id = 1);
std::vector<double> InverseKinematics(const IKParams& params, int id = 1);
```

### CalculateRelativePose

```cpp
std::vector<double> CalculateRelativePose(const RelativePoseParams& params, int id = 1);
```

### CposToCpos / CposToCposPose（v2.1.10+）

坐标系转换：将 TCP 位姿从坐标系1+工具1 转换到坐标系2+工具2。协议 `Robot/cpostocpos`。

```cpp
// 返回原始 double 数组
std::vector<double> CposToCpos(const std::vector<double>& cp,
                               const std::vector<double>& coor1, const std::vector<double>& tool1,
                               const std::vector<double>& coor2, const std::vector<double>& tool2,
                               int id = 1);

// 返回 CartesianPoint
CartesianPoint CposToCposPose(const CartesianPoint& cp,
                              const std::vector<double>& coor1, const std::vector<double>& tool1,
                              const std::vector<double>& coor2, const std::vector<double>& tool2,
                              int id = 1);
```

| 参数 | 说明 |
|------|------|
| `cp` | 当前 TCP 位姿 `[x,y,z,a,b,c]`（mm+度） |
| `coor1` | 源坐标系 `[x,y,z,a,b,c]` |
| `tool1` | 源工具 `[x,y,z,a,b,c]` |
| `coor2` | 目标坐标系 `[x,y,z,a,b,c]` |
| `tool2` | 目标工具 `[x,y,z,a,b,c]` |

```cpp
auto result = robot.CposToCpos({400,200,500,180,0,90},
                               {0,0,0,0,0,0}, {0,0,0,0,0,0},
                               {100,0,0,0,0,0}, {0,0,100,0,0,0});
```

---

## 末端 RS485 通信（v2.1.10+）

协议接口：`RS485Flange/init`、`RS485Flange/flush`、`RS485Flange/read`、`RS485Flange/write`。

### Rs485Init

```cpp
CommandResult Rs485Init(int baudrate, RS485StopBits stopBit = RS485StopBits::One,
                        RS485Parity parity = RS485Parity::None, int id = 1);
```

初始化末端 RS485 通信（`RS485Flange/init`）。支持的波特率：2000000、1000000、921600、460800、230400、128000、115200、57600、56000、38400、19200、14400、9600、4800、2400、1200、600、300、110。`stopBit` 为 1 或 2（默认 1）；`parity` 为 `None`(0)、`Odd`(1) 或 `Even`(2)（默认 `None`）。

### Rs485Flush

```cpp
CommandResult Rs485Flush(int id = 1);
```

清空末端 RS485 读取缓冲区（`RS485Flange/flush`）。

### Rs485Read

```cpp
nlohmann::json Rs485Read(int length, int id = 1);
```

读取末端 RS485 数据（`RS485Flange/read`）。`length` 范围 1~250 字节。返回的 `db` 为每个字节无符号整数值组成的数组；空数组表示读取失败。

### Rs485Write

```cpp
CommandResult Rs485Write(const std::vector<uint8_t>& data, int id = 1);
```

写入末端 RS485 数据（`RS485Flange/write`）。每个元素为字节的无符号整数值（0~255）。

```cpp
robot.Rs485Init(115200, Codroid::RS485StopBits::One, Codroid::RS485Parity::None);
robot.Rs485Flush();
auto data = robot.Rs485Read(7);  // 1~250 字节；空数组表示读取失败
robot.Rs485Write({0x01, 0x03, 0x00, 0x00, 0x00, 0x01, 0x84, 0x0A});
```

---

## 工程控制扩展（v2.1.10+）

### SetStartLine / ClearStartLine

```cpp
CommandResult SetStartLine(int line, int id = 1);
CommandResult ClearStartLine(int id = 1);
```

设置/清除工程执行启动行。

### GetProjectVar

```cpp
nlohmann::json GetProjectVar(int id = 1);
```

获取当前工程变量值（仅在工程运行中有效）。

### GetGlobalVarsCatalog

```cpp
nlohmann::json GetGlobalVarsCatalog(int id = 1);
```

获取全局变量目录（与 `GetGlobalVars` 同协议，结构化解析为 `变量名 → {Value, Remark}`）。

---

## 寄存器扩展（v2.1.10+）

### SetExtendArrayType / RemoveExtendArray

```cpp
CommandResult SetExtendArrayType(int index, ExtendArrayType type, int id = 1);
CommandResult RemoveExtendArray(int index, int id = 1);
```

设置/重置扩展数组元素类型。

---

## 控制台 UTF-8

### ConsoleUtf8

```cpp
#include "Codroid/console_utf8.hpp"

// Windows 控制台 UTF-8 支持
#ifdef _WIN32
Codroid::ConsoleUtf8::InitConsoleUtf8();
#endif
```

---

## 完整示例

```cpp
#include "Codroid/client.hpp"

// 主题订阅
auto sub = robot.SubscribePublishTopic(
    Codroid::PublishTopics::RobotStatus,
    [](const Codroid::ClientPublishNotification& n) {
        std::cout << "状态: " << n.db_json << std::endl;
    }
);

// 全局变量
robot.SaveGlobalVars({
    {"counter", Codroid::Variable(42, "计数器")},
    {"name", Codroid::Variable(std::string("test"), "名称")}
});

// 运动学
Codroid::FKParams fk({0, 0, 90, 0, 90, 0});
auto tcp = robot.ForwardKinematics(fk);

Codroid::IKParams ik({400, 0, 300, 180, 0, 0});
ik.rj = {0, 0, 90, 0, 90, 0};
auto joints = robot.InverseKinematics(ik);
```
