# CodroidCPP SDK Manual

**Version:** 2.1.10 | **Namespace:** `Codroid`

---

## Table of Contents

| # | Section | Description |
|---|---------|-------------|
| 1 | [Quick Start](#quick-start) | Build, connect, and run your first program |
| 2 | [Core Concepts](#core-concepts) | Lifecycle, TCP model, units, exceptions |
| 3 | [CodroidClient API](#codroidclient-api-reference) | Complete CodroidClient API reference |
| 4 | [Motion API](#motion-api-reference) | JointPoint, CartesianPoint, MoveInstruction, MotionWaitOptions, enums |
| 5 | [Force Control API](#force-control-api-reference) | Zero-force calibration, ForceCtrlInitParams, four process modes, state machine and safety parameters |
| 6 | [Data Types and Enums](#data-types-and-enums) | CommandResult, ClientRealtimeState, RobotFrame, exceptions |
| 7 | [CRI Real-Time Data and Control](#cri-real-time-data-and-control-api-reference) | CriRealtimeDispatcher, TrajectoryGenerator, TrajectoryRequest |
| 8 | [IO and Register](#io-and-register-api-reference) | DI/DO/AI/AO operations, register read/write |
| 9 | [Utilities](#utilities-api-reference) | Publish/Subscribe, GlobalVariables, Kinematics, ConsoleUtf8 |

---

## Environment Requirements

| Platform | Compiler | Build Tool |
|----------|----------|------------|
| Linux | GCC 9+ / Clang 10+ | CMake 3.14+ |
| Windows | MSVC 2019/2022/2026 | CMake 3.14+ |
| Windows | MinGW-w64 (MSYS2) | CMake 3.14+ |

### Dependencies

- **Asio** (standalone, not Boost) — Networking
- **nlohmann/json** — JSON serialization
- **GoogleTest** (optional) — Unit testing

### Build

#### Linux

```bash
chmod +x build_linux.sh
./build_linux.sh
```

Output in `build_linux/` (contains `libCodroid.so` and example programs).

#### Windows (MSVC)

```bat
build_msvc.bat
```

Script supports:
- `1`: Visual Studio 2019
- `2`: Visual Studio 2022
- `3`: Visual Studio 2026

Output in `build_msvc/Debug` and `build_msvc/Release`.

#### Windows (MinGW)

```bat
build_mingw.bat
```

Output in `build_mingw/`.

---

## API Naming Convention

All public methods use **PascalCase** naming, consistent with C# and Python SDKs.

```cpp
// Correct
robot.ConnectRemoteAndSwitchOn("192.168.8.136");
int di = robot.GetDi(0);
robot.MovJ(joints, 40, 100);
```

---

## Unit Convention

| Layer | Linear | Angular |
|-------|--------|---------|
| SDK public API | **mm** | **deg (degrees)** |
| TCP JSON protocol | **mm** | **deg** |
| CRI UDP binary (wire) | **m** | **rad (radians)** |
| `ClientRealtimeState` (parsed) | **mm** | **deg** |

`CriRealtimeDispatcher` with `convert_to_si=true` (default) automatically converts mm/deg to m/rad.

---

## Firmware Requirement

All SDK interfaces require controller firmware **>= 2.3.3.43**.

See `Codroid::MinControllerFirmware` in `CodroidDefine.h`.

<div style="page-break-after: always;"></div>

# Quick Start

## Build SDK

### Linux

```bash
# Clone repository
git clone <repository-url>
cd CodroidCPP

# Build
chmod +x build_linux.sh
./build_linux.sh
```

Output in `build_linux/`:
- `libCodroid.so` — Dynamic library
- `examples/` — Example programs

### Windows (MSVC)

```bat
REM After cloning
cd CodroidCPP

REM Build
build_msvc.bat
```

Select Visual Studio version:
- `1`: Visual Studio 2019
- `2`: Visual Studio 2022
- `3`: Visual Studio 2026

Output in `build_msvc/Debug` and `build_msvc/Release`.

### Windows (MinGW)

```bat
cd CodroidCPP
build_mingw.bat
```

Output in `build_mingw/`.

---

## Minimal Example

Connect to the controller, read a digital input, write a digital output, and disconnect.

```cpp
#include "Codroid/client.hpp"
#include <iostream>

int main() {
    Codroid::CodroidClient robot;

    // Connect, enter remote mode, and power on
    if (!robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150")) {
        std::cerr << "Connection failed" << std::endl;
        return 1;
    }

    // Read DI port 0
    int di0 = robot.GetDi(0);
    std::cout << "DI 0 = " << di0 << std::endl;

    // Write DI value to DO port 10
    robot.SetDo(10, di0);

    // Disconnect
    robot.Disconnect();
    return 0;
}
```

---

## Complete Workflow Example

```cpp
#include "Codroid/client.hpp"
#include "Codroid/cri_realtime_dispatcher.hpp"
#include "Codroid/trajectory_generator.hpp"
#include <iostream>

int main() {
    // Windows console UTF-8 support
    #ifdef _WIN32
    Codroid::ConsoleUtf8::InitConsoleUtf8();
    #endif

    Codroid::CodroidClient robot;

    // 1. Connect
    if (!robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150")) {
        std::cerr << "Connection failed" << std::endl;
        return 1;
    }

    // 2. IO operations
    int di0 = robot.GetDi(0);
    robot.SetDo(10, di0);

    // 3. Register
    double regValue = robot.GetRegisterValue(49100);
    robot.SetRegisterValue(49100, regValue + 1);

    // 4. Motion
    auto joints = Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0});
    robot.MovJ(joints, 40, 100);

    // 5. Blocking motion
    auto state = robot.GetRobotRealtimeState();
    auto target = Codroid::CartesianPoint::MmDegWithRef(
        {400, 0, 300, 180, 0, 0},
        state.joint_position
    );
    robot.MovLSync(target, 150, 500);

    // 6. Disconnect
    robot.Disconnect();
    return 0;
}
```

---

## Run Example Programs

```bash
# Linux
cd build_linux
./examples/01_basic_usage 192.168.8.136

# Windows (MSVC)
cd build_msvc\Release
01_basic_usage.exe 192.168.8.136
```

---

## Error Handling

TCP command behavior depends on `SetThrowOnCommandError` setting:

### Default Mode (No Exception)

```cpp
Codroid::CodroidClient robot;
robot.Connect("192.168.8.136");

auto result = robot.SetDo(999, 1); // Invalid port
if (!result.Ok()) {
    std::cerr << "Controller error: " << result.error_msg << std::endl;
}
```

### Exception Mode

```cpp
robot.SetThrowOnCommandError(true);

try {
    robot.SetDo(999, 1); // Invalid port
} catch (const Codroid::CodroidCommandException& ex) {
    std::cerr << "Controller error: " << ex.controller_error() << std::endl;
}
```

### Exception Types

| Exception | Condition |
|-----------|-----------|
| `CodroidCommandException` | Controller returns `err` field |
| `CodroidException` | General runtime error |
| `std::runtime_error` | Standard library exception |

<div style="page-break-after: always;"></div>

# Core Concepts

## CodroidClient Lifecycle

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
    // ... use robot ...
} catch (...) {
    robot.Disconnect(); // Always call
    throw;
}
robot.Disconnect();
```

### Constructor

```cpp
Codroid::CodroidClient robot;
```

- Default construction, no connection
- Call `Connect` or `ConnectRemoteAndSwitchOn` to establish connection
- TCP port defaults to **9001**

### Properties

| Method | Return Type | Description |
|--------|-------------|-------------|
| `GetRobotRealtimeState()` | `ClientRealtimeState` | Thread-safe CRI data snapshot |
| `GetCriUdpListenPort()` | `int` | CRI UDP listen port |

### Callback

```cpp
robot.SetCriDataReceived([](const Codroid::ClientRealtimeState& data) {
    std::cout << "Joints: ";
    for (auto j : data.joint_position) std::cout << j << " ";
    std::cout << std::endl;
});
```

Fires after each valid CRI UDP frame is parsed. Callback executes on internal receive thread — avoid long blocking.

---

## TCP Command Model

Every SDK method that communicates with the controller follows this pattern:

1. SDK assigns a unique `id`
2. SDK serializes `{ id, ty, db }` as JSON and sends over TCP
3. Controller responds with `{ id, ty, db, err }`
4. SDK matches response by `id`
5. If `err` is non-empty → `CommandResult::error_msg` is non-empty (or throws exception)
6. If no response within 10s → timeout

### CommandResult

```cpp
struct CommandResult {
    int id = 0;                 // Request id
    std::string ty;             // Response type
    std::string error_msg;      // Error message (empty = success)
    std::string raw_json;       // Complete response JSON

    bool Ok() const noexcept;   // Returns true if error_msg is empty
};
```

Most methods return `CommandResult`. Check `Ok()` for success.

---

## Unit Convention

SDK public APIs use **millimeters** and **degrees**. This matches the TCP JSON protocol.

| Context | Linear | Angular |
|---------|--------|---------|
| SDK API, TCP JSON | **mm** | **deg** |
| CRI UDP wire format | **m** | **rad** |
| `ClientRealtimeState` (parsed) | **mm** | **deg** |

**Important:** CRI UDP binary payloads use meters and radians. SDK automatically converts to mm/deg internally. Do not assume raw UDP floats are mm/deg.

---

## Naming Convention

All public methods use **PascalCase**, consistent with C# and Python SDKs.

```cpp
robot.ConnectRemoteAndSwitchOn("192.168.8.136");
int di = robot.GetDi(0);
robot.MovJ(joints, 40, 100);
robot.SetDo(10, 1);
```

---

## Thread Safety

- `GetRobotRealtimeState()` — Thread-safe (returns clone)
- `SetCriDataReceived(callback)` — Thread-safe
- All TCP methods — Safe to call from any thread, but do not call concurrently on the same `CodroidClient`
- `CriRealtimeDispatcher::SendCommand` / `SendTrajectory` — Not thread-safe

---

## Exception Types

| Exception | Condition | Source |
|-----------|-----------|--------|
| `CodroidCommandException` | Controller returns `err` field | TCP response |
| `CodroidException` | General runtime error | SDK internal |
| `std::runtime_error` | Standard library exception | Standard library |

### CodroidCommandException Properties

```cpp
class CodroidCommandException : public CodroidException {
public:
    int request_id() const noexcept;                    // Protocol request ID
    const std::string& command_ty() const noexcept;     // e.g. "Robot/move"
    const std::string& controller_error() const noexcept;  // Controller err field
    const std::string& raw_response_json() const noexcept; // Complete response
};
```

<div style="page-break-after: always;"></div>

# CodroidClient API Reference

**Class:** `CodroidClient`
**Namespace:** `Codroid`
**Header:** `Codroid/client.hpp`

---

## Construction and Destruction

### CodroidClient()

Default constructor, no connection.

```cpp
Codroid::CodroidClient robot;
```

### ~CodroidClient()

Destructor. Automatically cleans up resources if `Disconnect()` was not called.

---

## Connection Management

### Connect

```cpp
bool Connect(const std::string& ip, int port = 9001);
```

Establish TCP connection only, no mode switch, no power on.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `ip` | `string` | — | Controller IP address |
| `port` | `int` | 9001 | TCP port |

**Returns:** `bool` — `true` on success

```cpp
if (!robot.Connect("192.168.8.136")) {
    std::cerr << "Connection failed" << std::endl;
}
```

---

### ConnectRemoteAndSwitchOn

```cpp
bool ConnectRemoteAndSwitchOn(const std::string& ip, int port = 9001, std::string local_ip = {});
```

Connect and perform remote mode switch + power on. Recommended one-click initialization method. When `local_ip` is non-empty, it's used for `StartCriDataPush` UDP binding.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `ip` | `string` | — | Controller IP address |
| `port` | `int` | 9001 | TCP port |
| `local_ip` | `string` | empty | Local IP for CRI UDP binding |

**Returns:** `bool` — `true` on success

```cpp
if (!robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150")) {
    std::cerr << "Connection failed" << std::endl;
    return 1;
}
```

---

### Disconnect

```cpp
void Disconnect();
```

Disconnect TCP, stop CRI threads and cache. Always call before program exit.

**Returns:** None

```cpp
try {
    robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");
    // ... operations ...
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

Generate next monotonically increasing request ID. Avoid duplicates in multi-threaded commands.

**Returns:** `int` — Next available request ID

---

## Mode Control

### SwitchOn / SwitchOff

```cpp
CommandResult SwitchOn(int id = 1);
CommandResult SwitchOff(int id = 1);
```

Robot power on / off.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.SwitchOn();
// ... operations ...
robot.SwitchOff();
```

---

### ToManual / ToAuto / ToRemote

```cpp
CommandResult ToManual(int id = 1);
CommandResult ToAuto(int id = 1);
CommandResult ToRemote(int id = 1);
```

Switch to manual/auto/remote mode.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.ToRemote();
```

---

### EnterManualModeViaAuto / EnterRemoteModeViaAuto

```cpp
CommandResult EnterManualModeViaAuto(int id = 1);
CommandResult EnterRemoteModeViaAuto(int id = 1);
```

Switch to auto first, then to manual/remote. Satisfies the controller's "must go through auto mode" requirement.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.EnterRemoteModeViaAuto();
```

---

### ToSimulation / ToActual

```cpp
CommandResult ToSimulation(int id = 1);
CommandResult ToActual(int id = 1);
```

Enter simulation/actual mode.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### StartDrag / StopDrag

```cpp
CommandResult StartDrag(int id = 1);
CommandResult StopDrag(int id = 1);
```

Enter/exit drag teaching mode.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### ClearSystemError

```cpp
CommandResult ClearSystemError(int id = 1);
```

Clear system error state.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

## IO Operations

### GetDi / GetDo / GetAi / GetAo

```cpp
int GetDi(int port, int id = 1);
int GetDo(int port, int id = 1);
double GetAi(int port, int id = 1);
double GetAo(int port, int id = 1);
```

Read digital/analog input/output. `GetDi`/`GetDo` return `0` or `1`; `GetAi`/`GetAo` return a floating-point value.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `port` | `int` | — | IO port number |
| `id` | `int` | 1 | Request ID |

**Returns:** `GetDi`/`GetDo` → `int` (0 or 1); `GetAi`/`GetAo` → `double`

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

Set digital/analog output. `SetDo` `value` must be `0` or `1`.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `port` | `int` | — | IO port number |
| `value` | `int` / `double` | — | Write value (`SetDo`: 0 or 1, `SetAo`: float) |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.SetDo(10, 1);   // Set ON
robot.SetDo(10, 0);   // Set OFF
robot.SetAo(0, 3.14);
```

---

## Register Operations

### GetRegisterValue

```cpp
double GetRegisterValue(int address, int id = 1);
```

Read a single register value.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `address` | `int` | — | Register address |
| `id` | `int` | 1 | Request ID |

**Returns:** `double` — Register value

```cpp
double value = robot.GetRegisterValue(49100);
std::cout << "Register 49100 = " << value << std::endl;
```

---

### GetRegisterValues

```cpp
std::vector<ClientRegisterInfo> GetRegisterValues(const std::vector<int>& addresses, int id = 1);
```

Batch read register values.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `addresses` | `vector<int>` | — | List of register addresses |
| `id` | `int` | 1 | Request ID |

**Returns:** `vector<ClientRegisterInfo>` — Register values in the same order as input addresses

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

Set register value.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `address` | `int` | — | Register address |
| `value` | `double` | — | Write value |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.SetRegisterValue(49100, 42);
robot.SetRegisterValue(49101, 3.14);
```

---

## Motion Control (Non-Blocking)

All motion methods return immediately after sending the command. Use `*Sync` variants for blocking wait.

### MovJ — Joint Motion

```cpp
CommandResult MovJ(const ClientJointPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);

CommandResult MovJ(const ClientCartesianPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `target` | `ClientJointPoint` / `ClientCartesianPoint` | — | Target position |
| `speed` | `double` | — | Speed (deg/s) |
| `acceleration` | `double` | — | Acceleration |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
// Joint target
auto joints = Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0});
robot.MovJ(joints, 40, 100);

// Cartesian target (joint motion to TCP pose)
auto pose = Codroid::CartesianPoint::MmDeg({400, 0, 300, 180, 0, 0});
robot.MovJ(pose, 40, 100);
```

---

### MovL — Linear Motion

```cpp
CommandResult MovL(const ClientCartesianPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);

CommandResult MovL(const ClientJointPoint& target, double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `target` | `ClientCartesianPoint` / `ClientJointPoint` | — | Target position |
| `speed` | `double` | — | Speed (mm/s) |
| `acceleration` | `double` | — | Acceleration |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
auto state = robot.GetRobotRealtimeState();
auto target = Codroid::CartesianPoint::MmDegWithRef(
    {400, 0, 300, 180, 0, 0}, state.joint_position);
robot.MovL(target, 150, 500);
```

---

### MovC — Circular Motion

```cpp
CommandResult MovC(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                   double speed, double acceleration,
                   double blend = -1, double relativeBlend = -1,
                   const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `middle` | `ClientCartesianPoint` | — | Intermediate point (on the arc) |
| `target` | `ClientCartesianPoint` | — | End point |
| `speed` | `double` | — | Speed (mm/s) |
| `acceleration` | `double` | — | Acceleration |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
auto mid = Codroid::CartesianPoint::MmDeg({450, 100, 300, 180, 0, 0});
auto end = Codroid::CartesianPoint::MmDeg({500, 0, 300, 180, 0, 0});
robot.MovC(mid, end, 100, 300);
```

---

### MovCircle — Full Circle Motion

```cpp
CommandResult MovCircle(const ClientCartesianPoint& middle, const ClientCartesianPoint& target,
                        int circle_num, double speed, double acceleration,
                        double blend = -1, double relativeBlend = -1,
                        const std::vector<double>& coor = {}, const std::vector<double>& tool = {}, int id = 1);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `middle` | `ClientCartesianPoint` | — | Intermediate point |
| `target` | `ClientCartesianPoint` | — | End point |
| `circle_num` | `int` | — | Number of full circles |
| `speed` | `double` | — | Speed (mm/s) |
| `acceleration` | `double` | — | Acceleration |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
auto mid = Codroid::CartesianPoint::MmDeg({450, 100, 300, 180, 0, 0});
auto end = Codroid::CartesianPoint::MmDeg({500, 0, 300, 180, 0, 0});
robot.MovCircle(mid, end, 1, 80, 200);
```

---

### Move / MovePath — Multi-Segment Path

```cpp
CommandResult Move(const std::vector<ClientMoveInstruction>& path, int id = 1);
CommandResult MovePath(const std::vector<ClientMoveInstruction>& path, int id = 1);
```

Send a set of motion instructions as a single path command. `MovePath` is an alias for `Move`.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `path` | `vector<ClientMoveInstruction>` | — | List of motion instructions |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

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

## Blocking Motion (Sync)

`*Sync` methods send the motion command and **block until CRI confirms the robot has stopped**. Returns `true` on success, throws on error/timeout.

**Prerequisite:** Call `StartCriDataPush` and wait for the first frame (`WaitForCriData`).


### MoveSync

```cpp
bool MoveSync(const std::vector<ClientMoveInstruction>& path, const MotionWaitOptions& wait = {});
```

Send a multi-segment path and block until the last segment's target is reached.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `path` | `vector<ClientMoveInstruction>` | — | List of motion instructions |
| `wait` | `MotionWaitOptions` | default | Wait options (timeout, tolerance, etc.) |

**Returns:** `bool` — `true` on successful arrival at target

**Exception behavior:** Timeout controlled by `MotionWaitOptions.timeout_s`; returns `false` on abnormal robot state (collision, emergency stop, alarm)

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

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `target` | `ClientJointPoint` / `ClientCartesianPoint` | — | Target position |
| `speed` | `double` | — | Speed (deg/s) |
| `acc` | `double` | — | Acceleration |
| `wait` | `MotionWaitOptions` | default | Wait options (timeout, tolerance, etc.) |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |

**Returns:** `bool` — `true` on successful arrival at target

**Exception behavior:** Returns `false` on abnormal robot state (collision, emergency stop, alarm)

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

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `target` | `ClientCartesianPoint` / `ClientJointPoint` | — | Target position |
| `speed` | `double` | — | Speed (mm/s) |
| `acc` | `double` | — | Acceleration |
| `wait` | `MotionWaitOptions` | default | Wait options |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |

**Returns:** `bool` — `true` on successful arrival at target

**Exception behavior:** Returns `false` on abnormal robot state (collision, emergency stop, alarm)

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

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `middle` | `ClientCartesianPoint` | — | Intermediate point (on the arc) |
| `target` | `ClientCartesianPoint` | — | End point |
| `speed` | `double` | — | Speed (mm/s) |
| `acc` | `double` | — | Acceleration |
| `wait` | `MotionWaitOptions` | default | Wait options |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |

**Returns:** `bool` — `true` on successful arrival at target

**Exception behavior:** Returns `false` on abnormal robot state (collision, emergency stop, alarm)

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

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `middle` | `ClientCartesianPoint` | — | Intermediate point |
| `target` | `ClientCartesianPoint` | — | End point |
| `circle_num` | `int` | — | Number of full circles |
| `speed` | `double` | — | Speed (mm/s) |
| `acc` | `double` | — | Acceleration |
| `wait` | `MotionWaitOptions` | default | Wait options |
| `blend` | `double` | -1 | Blend radius. Mutually exclusive with `relativeBlend` — if both are set, `relativeBlend` is ignored. -1 means no transition |
| `relativeBlend` | `double` | -1 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this parameter is ignored |
| `coor` | `vector<double>` | {} | User coordinate frame. Empty means the field is omitted |
| `tool` | `vector<double>` | {} | Tool coordinate frame. Empty means the field is omitted |

**Returns:** `bool` — `true` on successful arrival at target

**Exception behavior:** Returns `false` on abnormal robot state (collision, emergency stop, alarm)

---

## Motion Control

### PauseRobotMotion

```cpp
CommandResult PauseRobotMotion(int id = 1);
```

Pause current motion.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### ResumeRobotMotion

```cpp
CommandResult ResumeRobotMotion(int id = 1);
```

Resume paused motion.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### StopRobotMove

```cpp
CommandResult StopRobotMove(int time = 0, int id = 1);
```

Stop current motion (`Robot/stop`). Blocks for `time + 255` ms before returning, ensuring the robot has fully come to rest.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `time` | `int` | 0 | Stop (deceleration) time in milliseconds, sent to the controller |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

## MoveTo (Planned Motion)

### MoveTo

```cpp
CommandResult MoveTo(const MoveToParams& params, int id = 1);
```

Move to a preset or planned position. Heartbeat required when using `MoveToType::Joint` or `Line`.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `params` | `MoveToParams` | — | Target type and optional target point |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
// Move to home
robot.MoveTo(Codroid::MoveToParams{Codroid::MoveToType::Home});

// Move to safe position
robot.MoveTo(Codroid::MoveToParams{Codroid::MoveToType::Safe});
```

---

### MoveToHeartbeat

```cpp
CommandResult MoveToHeartbeat(int id = 1);
```

Send heartbeat to maintain MoveTo motion. Call every >=500ms when using `MoveToType::Joint` or `Line`.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### StopMoveTo

```cpp
CommandResult StopMoveTo(int id = 1);
```

Stop current MoveTo motion.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

## Jog

### Jog

```cpp
CommandResult Jog(const JogParams& params, int id = 1);
```

Start jog. Requires heartbeat every ~500ms.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `params` | `JogParams` | — | Jog parameters (mode, speed, axis index, coordinate frame) |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
Codroid::JogParams jog;
jog.mode = Codroid::JogMode::Joint;
jog.speed = 10.0;
jog.index = 0;
jog.coorType = Codroid::CoorType::User;
jog.coorId = 0;
robot.Jog(jog);

// Keep sending heartbeat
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

Stop jog.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### JogHeartbeat

```cpp
CommandResult JogHeartbeat(int id = 1);
```

Send heartbeat to maintain jog state. Call every ~500ms.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

## CRI Real-Time Data

### StartCriDataPush

```cpp
CommandResult StartCriDataPush(const std::string& udpIp, int udpPort, int id = 1);
```

Start local UDP listening and request controller to push CRI real-time data.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `udpIp` | `string` | — | Local IP address for receiving UDP data |
| `udpPort` | `int` | — | Local port number |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.StartCriDataPush("192.168.8.150", 18888);
robot.WaitForCriData(5.0); // Wait for first frame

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

Request controller to stop CRI data push and close local UDP listening.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `udpIp` | `string` | — | Local IP address (optional overload) |
| `udpPort` | `int` | — | Local port number (optional overload) |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### WaitForCriData

```cpp
void WaitForCriData(double timeout_s = 5.0);
```

Block until the first CRI data frame arrives.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `timeout_s` | `double` | 5.0 | Maximum wait time in seconds |

**Returns:** None

---

## CRI Real-Time Control

### StartCriControl

```cpp
CommandResult StartCriControl(int filterType, int durationMs, int startBuffer, int id = 1);
```

Enable CRI real-time control mode.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `filterType` | `int` | — | 0=off, 1=average, 2=2nd-order low-pass, 3=elliptic |
| `durationMs` | `int` | — | Control period (1~16ms, must divide 1000) |
| `startBuffer` | `int` | — | Starting buffer frames (1~100) |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.StartCriControl(1, 4, 5);
```

---

### StopCriControl

```cpp
CommandResult StopCriControl(int id = 1);
```

Disable CRI real-time control mode.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

### GetRobotRealtimeState

```cpp
ClientRealtimeState GetRobotRealtimeState() const;
```

Get thread-safe CRI data snapshot.

**Returns:** `ClientRealtimeState` — CRI real-time data clone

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

Set CRI data callback. Fires after each valid CRI UDP frame is parsed.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `cb` | `function<void(const ClientRealtimeState&)>` | — | Callback function; executes on internal receive thread, avoid long blocking |

**Returns:** None

```cpp
robot.SetCriDataReceived([](const Codroid::ClientRealtimeState& data) {
    if (data.has_alarm) {
        std::cerr << "Robot has alarm!" << std::endl;
    }
});
```

---

### GetCriUdpListenPort

```cpp
int GetCriUdpListenPort() const;
```

Get the local UDP listen port for CRI push binding. May be 0 if push is not started.

**Returns:** `int` — UDP listen port

---

## Project/Script

### EnterRemoteScriptMode

```cpp
CommandResult EnterRemoteScriptMode(int id = 1);
```

Request to enter remote script mode.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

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

Send script for immediate execution.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `mainScript` | `string` | — | Main script content |
| `subThreads` | `unordered_map<string, string>` | {} | Sub-thread scripts |
| `subPrograms` | `unordered_map<string, string>` | {} | Sub-program scripts |
| `interrupts` | `unordered_map<string, string>` | {} | Interrupt handler scripts |
| `vars` | `nlohmann::json` | {} | Injection variables |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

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

Start project by ID/index or step-execute.

**Run / RunStep parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `projectId` | `string` | — | Project ID |
| `id` | `int` | 1 | Request ID |

**RunByIndex parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `index` | `int` | — | Project index |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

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

Pause, resume, stop project.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

---

## Publish/Subscribe

### SubscribePublishTopic

```cpp
ClientPublishSubscription SubscribePublishTopic(
    std::string topicTy,
    std::function<void(const ClientPublishNotification&)> handler,
    int tc_milliseconds = 100);
```

Subscribe to TCP topic push. Returns a disposable subscription handle.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `topicTy` | `string` | — | Topic name, e.g. `PublishTopics::RobotStatus` |
| `handler` | `function<void(const ClientPublishNotification&)>` | — | Callback for notifications; should not block for long |
| `tcMilliseconds` | `int` | 100 | Push period (ms) |

**Returns:** `ClientPublishSubscription` — Disposable subscription handle

```cpp
auto sub = robot.SubscribePublishTopic(
    Codroid::PublishTopics::RobotStatus,
    [](const Codroid::ClientPublishNotification& n) {
        std::cout << "Status: " << n.db_json << std::endl;
    });

// Subscription is active until sub.Dispose() or destruction
std::this_thread::sleep_for(std::chrono::seconds(10));
sub.Dispose();
```

---

## Global Variables

### GetGlobalVars

```cpp
nlohmann::json GetGlobalVars(int id = 1);
```

Get all global variables.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `nlohmann::json` — Global variables JSON

```cpp
auto vars = robot.GetGlobalVars();
std::cout << vars.dump(2) << std::endl;
```

---

### SaveGlobalVars

```cpp
CommandResult SaveGlobalVars(const std::map<std::string, Variable>& vars, int id = 1);
```

Save global variables.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `vars` | `map<string, Variable>` | — | Key-value pairs to save |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.SaveGlobalVars({
    {"counter", Codroid::Variable(42, "Counter")},
    {"name", Codroid::Variable(std::string("test"), "Name")}
});
```

---

### RemoveGlobalVars

```cpp
CommandResult RemoveGlobalVars(const std::vector<std::string>& names, int id = 1);
```

Delete specified global variables. Deleting non-existent names does not cause an error.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `names` | `vector<string>` | — | Variable names to delete |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response

```cpp
robot.RemoveGlobalVars({"counter", "name"});
```

---

## Kinematics

### ForwardKinematics

```cpp
std::vector<double> ForwardKinematics(const FKParams& params, int id = 1);
```

Forward kinematics: joint space -> Cartesian space. Returns `[x,y,z,rx,ry,rz]` in mm + deg.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `params` | `FKParams` | — | Joint angles, coordinate frame, tool parameters |
| `id` | `int` | 1 | Request ID |

**Returns:** `vector<double>` — Cartesian pose `[x,y,z,rx,ry,rz]`

```cpp
Codroid::FKParams fk({0, 0, 90, 0, 90, 0});
auto tcp = robot.ForwardKinematics(fk);
```

---

### InverseKinematics

```cpp
std::vector<double> InverseKinematics(const IKParams& params, int id = 1);
```

Inverse kinematics: Cartesian -> joint space. Returns 6 joint angles in degrees.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `params` | `IKParams` | — | TCP pose, reference joints, external axis parameters |
| `id` | `int` | 1 | Request ID |

**Returns:** `vector<double>` — 6 joint angles in degrees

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

Calculate relative pose/offset in user or tool coordinate frame.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `params` | `RelativePoseParams` | — | Current pose, offset, coordinate frame type parameters |
| `id` | `int` | 1 | Request ID |

**Returns:** `vector<double>` — Calculated pose `[x,y,z,rx,ry,rz]`

```cpp
Codroid::RelativePoseParams rp;
rp.pos = {400, 0, 300, 180, 0, 0};
rp.offset = {50, 0, 0, 0, 0, 0};
rp.coorType = Codroid::CoorType::User;
auto newPose = robot.CalculateRelativePose(rp);
```

---

## Robot Settings

> Controller protocol **2.2.9**. Tool, payload, and user-coordinate tables each have 16 slots (id 0~15); id 0 is typically NoTool / empty payload / world coordinate.
> Network positions are in **mm**, orientations in **degrees**.
>
> Script commands `setTool` / `setCoor` / `editTool` / `editCoor` are a different API; see the remote-script mode and instruction manual.

### GetRobotParameters

```cpp
ClientRobotParameters GetRobotParameters(int id = 1);
```

Reads the tool table and user-coordinate table. The SDK calls `Robot/getTools` and `Robot/getCoordinates`, then merges both into one `ClientRobotParameters` snapshot.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `id` | `int` | 1 | Request ID |

**Returns:** `ClientRobotParameters` — `valid` is `false` when the read fails.

> Protocol 2.2.9 does not define a payload-table read API, so `payload` is empty and `default_payload_id` / `max_payload` are 0.

```cpp
auto param = robot.GetRobotParameters();
if (param.valid) {
    std::cout << "Default tool: " << param.default_tool_id << std::endl;
    std::cout << "Default coordinate: " << param.default_coordinate_id << std::endl;
}
```

---

### SetDefaultToolId / SetDefaultUserCoordinateId

```cpp
CommandResult SetDefaultToolId(int toolId, int id = 1);
CommandResult SetDefaultUserCoordinateId(int coordinateId, int id = 1);
```

Set the default tool / default user-coordinate ID, switch it to the current tool/coordinate, and write the configuration file.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `toolId` / `coordinateId` | `int` | — | Slot number, range 0~15 |
| `id` | `int` | 1 | Request ID |

Endpoints: `Robot/setDefaultTool`, `Robot/setDefaultCoordinate`.

```cpp
robot.SetDefaultToolId(2);
robot.SetDefaultUserCoordinateId(0);   // 0 = world coordinate
```

---

### SaveToolFrames / SetToolFrame

```cpp
CommandResult SaveToolFrames(const std::vector<ClientRobotFrame>& frames, int id = 1);
CommandResult SetToolFrame(int frame_id, const ClientRobotFrame& frame, int id = 1);
```

Write tool frames.

- `SaveToolFrames`: the SDK calls `Robot/getTools` to read the current 16-slot table, merges the entries in `frames` by `id`, then calls `Robot/setTools`. Unspecified slots and fields such as name/offsets are preserved.
- `SetToolFrame`: modifies one slot using the same `getTools` → merge → `setTools` flow.
- Single-slot writes use `frame_id` **1~15**; slot 0 is read-only. Entries with id 0 passed to `SaveToolFrames` are ignored.

**SaveToolFrames parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `frames` | `vector<ClientRobotFrame>` | — | Tool frames to write (id 1~15; partial list allowed) |
| `id` | `int` | 1 | Request ID |

**SetToolFrame parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `frame_id` | `int` | — | Tool frame number, range 1~15 |
| `frame` | `ClientRobotFrame` | — | Frame definition |
| `id` | `int` | 1 | Request ID |

**Returns:** `CommandResult` — Controller response; `Robot/setTools` returns `db: true` on success.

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

Write user coordinate frames. Behavior is the same as tool frames: `Robot/getCoordinates` reads the current 16 slots, entries are merged by id, then `Robot/setCoordinates` writes them back.

- Single-slot `frame_id` range is **1~15**; slot 0 is the world coordinate and is read-only. Entries with id 0 in a full-table write are ignored.
- The controller returns `db: true` on success.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `frames` / `frame` | `vector<ClientRobotFrame>` / `ClientRobotFrame` | — | Frame list / single frame |
| `frame_id` | `int` | — | User coordinate ID, range 1~15 (`SetUserCoordinateFrame` only) |
| `id` | `int` | 1 | Request ID |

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

Runtime parameter settings.

**SetPayload:** `Robot/setPayload`, switches the current payload.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `payloadId` | `int` | — | Payload slot number, range 0~15 |
| `id` | `int` | 1 | Request ID |

**SetManualMoveRate / SetAutoMoveRate:** manual/automatic speed override, `pct` range 1~100.

**SetCollisionSensitivity:** `Robot/setCollisionSensitivity`, sensitivity range 0~100.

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

Reads the actual TCP of the current runtime tool (including offset compensation), from `Robot/getCurrentToolAsJsonString`. Returns `std::nullopt` on failure.

```cpp
if (auto tool = robot.GetCurrentTool()) {
    std::cout << "Current tool: " << tool->x << ", " << tool->y << ", " << tool->z << std::endl;
}
```

---

### GetFlangePosition

```cpp
std::optional<ClientRobotFrame> GetFlangePosition(int id = 1);
```

Reads the current flange pose with an empty tool in the world frame, from `Robot/GetFlangePosition`. Commonly used for tool/coordinate calibration. Returns `std::nullopt` on failure.

```cpp
if (auto flange = robot.GetFlangePosition()) {
    std::cout << "Flange: " << flange->x << ", " << flange->y << ", " << flange->z << std::endl;
}
```

---

### SetCurrentCoordinateId

```cpp
CommandResult SetCurrentCoordinateId(int coordinateId, int id = 1);
```

Switches the runtime current user coordinate only; it does not modify the default entry or write the configuration file. Endpoint: `Robot/SetCurrentCoordinateId`, `coordinateId` range 0~15.

```cpp
robot.SetCurrentCoordinateId(1);
```

---

### ToolCalibrationFourPoint

```cpp
std::optional<ClientRobotFrame> ToolCalibrationFourPoint(
    const std::vector<ClientRobotFrame>& points, int id = 1);
```

Computes the tool TCP position from four flange poses of the same tip point in different orientations, using `Robot/ToolCalibrationFourPoint`. It only returns the result and does not write the tool table; call `SaveToolFrames` / `SetToolFrame` to persist it. Returns `std::nullopt` on failure.

| Parameter | Type | Description |
|-----------|------|-------------|
| `points` | `vector<ClientRobotFrame>` | Four flange poses (mm + degrees) |
| `id` | `int` | Request ID |

Only `x` / `y` / `z` are valid in the returned `ClientRobotFrame`.

---

### ToolCalibrationOnePoint

```cpp
std::optional<ClientRobotFrame> ToolCalibrationOnePoint(
    const ClientRobotFrame& point, int id = 1);
```

Computes the tool orientation from one flange orientation, using `Robot/ToolCalibrationOnePoint`. It only returns the result and does not write the tool table. Returns `std::nullopt` on failure.

Only `a` / `b` / `c` are valid in the returned `ClientRobotFrame`.

---

### CoordinateCalibration

```cpp
std::optional<ClientRobotFrame> CoordinateCalibration(
    const std::vector<ClientRobotFrame>& points, int id = 1);
```

Computes a user coordinate frame from three points (origin, X-direction point, XY-plane point), using `Robot/CoordinateCalibration`. It only returns the result and does not write the coordinate table; call `SaveUserCoordinateFrames` / `SetUserCoordinateFrame` to persist it. Returns `std::nullopt` on failure.

| Parameter | Type | Description |
|-----------|------|-------------|
| `points` | `vector<ClientRobotFrame>` | Three point positions (mm) |
| `id` | `int` | Request ID |

---

## Error Handling Settings

### SetThrowOnCommandError / ThrowOnCommandError

```cpp
void SetThrowOnCommandError(bool enable);
bool ThrowOnCommandError() const noexcept;
```

Set/get error handling mode. When set to `true`, command failures throw `CodroidCommandException`.

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `enable` | `bool` | — | `true` to enable exception mode |

**Returns:** `SetThrowOnCommandError` returns none; `ThrowOnCommandError` returns `bool`

```cpp
robot.SetThrowOnCommandError(true);
try {
    robot.SetDo(999, 1);
} catch (const Codroid::CodroidCommandException& ex) {
    std::cerr << "Controller error: " << ex.controller_error() << std::endl;
}
```

<div style="page-break-after: always;"></div>

# Motion API Reference

This section covers all motion-related types in CodroidCPP SDK, including joint/Cartesian point definitions, motion instructions, jog parameters, and motion wait options.

---

## Point Types

### JointPoint

Joint space target point (six axes, unit: degrees).

```cpp
struct JointPoint {
    std::vector<double> jp;  // Six joint angles (degrees)

    static JointPoint Degrees(std::vector<double> joints_deg);
};
```

| Property | Type | Description |
|----------|------|-------------|
| `jp` | `vector<double>` | Six joint angles (degrees) |

| Factory Method | Description |
|----------------|-------------|
| `JointPoint::Degrees(vector<double> joints_deg)` | Create from 6 joint angles (degrees). Array must be exactly length 6. |

**Usage:**
```cpp
auto joints = Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0});
robot.MovJ(joints, 40, 100);
```

---

### CartesianPoint

Cartesian end-effector target point (TCP pose: mm + degrees).

```cpp
struct CartesianPoint {
    std::vector<double> cp;  // [x, y, z, rx, ry, rz]
    std::vector<double> rj;  // Inverse kinematics reference joints (degrees)

    static CartesianPoint MmDeg(std::vector<double> pose_mm_deg);
    static CartesianPoint MmDegWithRef(std::vector<double> pose_mm_deg, std::vector<double> ref_joints_deg);
};
```

| Property | Type | Description |
|----------|------|-------------|
| `cp` | `vector<double>` | TCP pose `[x, y, z, rx, ry, rz]` — position in mm, orientation in degrees |
| `rj` | `vector<double>` | Reference joints for IK (6 joint angles, degrees). Empty uses defaults |

| Factory Method | Description |
|----------------|-------------|
| `CartesianPoint::MmDeg(vector<double> pose)` | Create from TCP pose only (uses default reference joints) |
| `CartesianPoint::MmDegWithRef(vector<double> pose, vector<double> refJoints)` | Create with explicit reference joints |

**Usage:**
```cpp
// Without reference joints
auto pose1 = Codroid::CartesianPoint::MmDeg({400, 0, 300, 180, 0, 0});

// With reference joints (recommended)
auto state = robot.GetRobotRealtimeState();
auto pose2 = Codroid::CartesianPoint::MmDegWithRef(
    {400, 0, 300, 180, 0, 0},
    state.joint_position
);
```

---

### MovePoint

Single target point in path segment (protocol layer).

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

| Property | Type | Description |
|----------|------|-------------|
| `jp` | `vector<double>` | Joint angles (degrees), empty for Cartesian targets |
| `cp` | `vector<double>` | TCP pose (mm + degrees), empty for joint targets |
| `rj` | `vector<double>` | Reference joints for IK |
| `ep` | `vector<double>` | External axis |

---

## Path Instructions

### ClientMoveInstruction

Single segment in a path.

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

| Property | Type | Default | Description |
|----------|------|---------|-------------|
| `type` | `ClientMoveType` | `MovJ` | Motion type |
| `speed` | `double` | 60.0 | Speed (linear mm/s, joint deg/s) |
| `acceleration` | `double` | 150.0 | Acceleration |
| `blend` | `double` | -1.0 | Blend radius. Mutually exclusive with `relative_blend` — if both are set, `relative_blend` is ignored. -1 means no transition |
| `relative_blend` | `double` | -1.0 | Relative blend ratio (0–100). Mutually exclusive with `blend` — if both are set, this property is ignored |
| `circle_num` | `int` | 1 | Number of full circles (only for `MovCircle`) |
| `target` | `ClientMovePoint` | — | Target point for this segment |
| `middle` | `ClientMovePoint` | — | Intermediate/via point (required for `MovC` and `MovCircle`) |
| `coor` | `vector<double>` | {} | User coordinate frame definition |
| `tool` | `vector<double>` | {} | Tool coordinate frame definition |

**Factory method parameter reference:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `target` | `ClientJointPoint` / `ClientCartesianPoint` | — | Target point |
| `speed` | `double` | — | Speed (mm/s or deg/s) |
| `acceleration` | `double` | — | Acceleration |
| `blend` | `double` | -1.0 | Blend radius. -1 means no transition |

**Usage:**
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

## Motion Type Enums

### ClientMoveType

```cpp
enum class ClientMoveType {
    MovJ,       // Joint motion
    MovL,       // Linear (Cartesian)
    MovC,       // Circular (via midpoint)
    MovCircle   // Full circle / multi-revolution
};
```

| Name | Description |
|------|-------------|
| `MovJ` | Joint motion |
| `MovL` | Linear (Cartesian) motion |
| `MovC` | Circular motion (via intermediate point) |
| `MovCircle` | Full circle / multi-revolution motion |

---

## Blocking Motion Parameters

### MotionWaitOptions

Configures how the SDK waits for motion completion.

> **v2.1.10 change:** Completion is determined solely by the CRI `InMotion` flag. Tolerance fields are deprecated.

```cpp
struct MotionWaitOptions {
    double timeout_s = 60.0;
    double poll_interval_s = 0.05;
    double cri_stale_timeout_s = 0.5;
    int settled_samples = 3;
};
```

| Property | Type | Default | Description |
|----------|------|---------|-------------|
| `timeout_s` | `double` | 60.0 | Maximum time to wait for motion completion (seconds) |
| `poll_interval_s` | `double` | 0.05 | Polling interval for motion status (seconds) |
| `cri_stale_timeout_s` | `double` | 0.5 | Maximum time before CRI data is considered stale (seconds) |
| `settled_samples` | `int` | 3 | Number of consecutive stable samples required to confirm completion |

**Usage:**
```cpp
// Use defaults
robot.MovJSync(Codroid::JointPoint::Degrees({0, 0, 90, 0, 90, 0}), 40, 100);

// Custom wait options
Codroid::MotionWaitOptions wait;
wait.timeout_s = 120.0;
wait.poll_interval_s = 0.02;
wait.settled_samples = 5;
robot.MovLSync(target, 50, 200, wait);
```

---

## MoveTo Parameters

### MoveToType

```cpp
enum class MoveToType : int {
    Stop = -1,       // Stop MoveTo
    Home = 0,        // Go Home
    Safe = 1,        // Go to safe position
    Candle = 2,      // Go to candle position
    Packing = 3,     // Go to packing position
    Joint = 4,       // Joint planning to target
    Line = 5,        // Linear planning to target
    ResumePoint = 6  // Resume program execution
};
```

| Name | Value | Description |
|------|-------|-------------|
| `Stop` | -1 | Stop MoveTo operation |
| `Home` | 0 | Home position |
| `Safe` | 1 | Safe position |
| `Candle` | 2 | Candle (vertical) position |
| `Packing` | 3 | Packing (transport) position |
| `Joint` | 4 | Joint planned motion to target |
| `Line` | 5 | Linear planned motion to target |
| `ResumePoint` | 6 | Resume program execution |

### MoveToParams

```cpp
struct MoveToParams {
    MoveToType type = MoveToType::Home;
    MoveToTarget target;
};
```

| Property | Type | Description |
|----------|------|-------------|
| `type` | `MoveToType` | Target type |
| `target` | `MoveToTarget` | Planned target point (only needed for Joint/Line) |

---

## Jog Parameters

### JogMode

```cpp
enum class JogMode {
    Joint = 1,  // Joint jog
    Line = 2    // Linear jog
};
```

| Name | Value | Description |
|------|-------|-------------|
| `Joint` | 1 | Jog a single joint |
| `Line` | 2 | Linear jog in Cartesian space |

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

| Property | Type | Default | Description |
|----------|------|---------|-------------|
| `mode` | `JogMode` | `Line` | Jog mode: joint or linear |
| `speed` | `double` | 0.0 | Jog speed (-1~1 ratio) |
| `index` | `int` | 1 | Axis number or direction |
| `coorType` | `CoorType` | `User` | Coordinate frame type: user or tool |
| `coorId` | `int` | 1 | Coordinate frame ID |

<div style="page-break-after: always;"></div>

# Force Control API Reference

This chapter describes the CodroidCPP SDK wrapper for the force-control process package (Compliance / ConstForce / Contact / Search) action commands, covering zero-force calibration, force-control initialization, configuration and switching of the four process modes, online tuning, state reading, and safety parameter settings.

> Controller firmware: force-control process package. C++ entry point: `Codroid::CodroidClient` (`#include "Codroid/client.hpp"`).

---

## Quick Start

```cpp
#include "Codroid/client.hpp"

Codroid::CodroidClient robot;
robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");

// 1. Zero-force calibration (robot stationary, no contact)
auto calib = robot.ForceCtrlZeroCalibration(1000);
if (!calib.Ok()) { /* handle error */ }

// 2. Initialize the force-control frame
Codroid::ForceCtrlInitParams init;
init.frame = Codroid::ForceFrame::Tcp;
if (!robot.InitForceCtrl(init).Ok()) { /* ... */ }

// 3. Configure and enter compliance mode
Codroid::ForceComplianceParams comp;
comp.axis_mode = Codroid::ForceAxisModes{
    Codroid::ForceAxisMode::Compliant, Codroid::ForceAxisMode::Compliant,
    Codroid::ForceAxisMode::Compliant, Codroid::ForceAxisMode::Compliant,
    Codroid::ForceAxisMode::Compliant, Codroid::ForceAxisMode::Compliant};
comp.stiffness = Codroid::ForceVector6{800, 800, 800, 50, 50, 50};
robot.InitCompliance(comp);
robot.EnableCompliance(200);

// 4. Poll the state
while (robot.GetForceState().state != Codroid::ForceSessionState::Compliance) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

// 5. Exit force control
robot.StopForceCtrl();
```

> A successful `Enable*` only means the controller accepted the request; the mode is effective only when `state` reaches `10`–`13`.

---

## Enums and Units

### Force-Control Enums

| Enum | Values | Description |
|------|--------|-------------|
| `ForceFrame` | `Tcp=0`, `User=1`, `World=2` | Force-control frame |
| `ForceAxisMode` | `Position=0`, `Force=1`, `Compliant=2` | Per-axis mode |
| `ForceHealth` | `Ok=0`, `Invalid=1`, `Timeout=2`, `Saturated=3`, `PacketLoss=4` | External-force data health |
| `ForceSessionState` | `Disabled=0`, `Pending=1`, `Stopping=2`, `Switching=3`, `Error=4`, `Compliance=10`, `ConstForce=11`, `Contact=12`, `Search=13` | Session state |
| `ForceMode` | `None=0`, `Compliance=1`, `ConstForce=2`, `Contact=3`, `Search=4` | Process mode (target mode while switching) |
| `ForceErrorFlags` | `Overforce=1`, `ContactMiss=2`, `SearchTimeout=4` | `error_flags` bit flags |
| `ForceSearchPatternType` | `Lissajous`, `Spiral`, `Sine` | Normal-plane search pattern type |

`HasForceErrorFlag(flags, ForceErrorFlags::Overforce)` tests whether an error bit is set.

### Unit Conventions

| Quantity | Unit |
|----------|------|
| Force / torque | N / N·m |
| Stiffness | N/m, N·m/rad |
| Damping | N·s/m, N·m·s/rad |
| Travel, depth, gap, displacement | mm |
| Pose translation / orientation | mm / deg (RPY) |
| Time | ms |

Six-dimensional arrays always use the order `[X, Y, Z, Rx, Ry, Rz]`; the C++ types are `ForceVector6 = std::array<double, 6>` and `ForceAxisModes = std::array<ForceAxisMode, 6>`.

---

## Data Types

### Parameter Structures

#### ForceCtrlInitParams

Parameters for `InitForceCtrl`.

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `frame` | `ForceFrame` | `Tcp` | Force-control frame |
| `user_frame_rpy` | `std::optional<std::array<double,3>>` | empty | User-frame orientation (deg); required when `frame == User`, forbidden for other frames |
| `damping` | `std::optional<ForceVector6>` | empty | Damping; controller default `[250,250,250,7.5,7.5,7.5]` when omitted |

#### ForceComplianceParams

Parameters for `InitCompliance`.

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `axis_mode` | `ForceAxisModes` | all `Position` | Per-axis `0`/`2`; at least one non-position axis |
| `stiffness` | `std::optional<ForceVector6>` | empty | Compliance-axis stiffness; default `[800,800,800,50,50,50]` when omitted |

#### ForceConstForceParams

Parameters for `InitConstForce`.

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `axis_mode` | `ForceAxisModes` | all `Position` | Per-axis `0`/`1`/`2`; at least one non-position axis |
| `desired_force` | `ForceVector6` | all 0 | Signed desired force; applies only to force axes |
| `stiffness` | `std::optional<ForceVector6>` | empty | Compliance-axis stiffness |
| `modulation_freq_hz` | `std::optional<ForceVector6>` | empty | Superimposed sine force frequency (Hz); 0 = no modulation |
| `modulation_amplitude` | `std::optional<ForceVector6>` | empty | Superimposed sine force amplitude (N / N·m) |

#### ForceContactParams

Parameters for `InitContact`.

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `contact_axis` | `int` | 2 | Contact axis: 0 X / 1 Y / 2 Z |
| `contact_force` | `double` | 0 | Contact force (N, signed; negative points toward the workpiece; absolute value must exceed epsilon) |
| `axis_mode` | `std::optional<ForceAxisModes>` | empty | `[2,2,2,2,2,2]` when omitted; the contact axis is overridden to `1` by the controller |
| `stiffness` | `std::optional<ForceVector6>` | empty | `[800,800,800,25,25,25]` when omitted; the contact axis is overridden to `0` |
| `max_travel` | `std::optional<double>` | empty | Maximum contact travel (mm, > 0); default 200 when omitted |
| `timeout_ms` | `std::optional<double>` | empty | Maximum contact time (ms, 0 = unlimited); default 20000 when omitted |
| `contacted` | `std::optional<ForceParamTable>` | empty | Parameter table after contact |

`ForceParamTable` (`contacted` / `found`):

| Field | Type | Description |
|-------|------|-------------|
| `axis_mode` | `std::optional<ForceAxisModes>` | Per-axis 0/1/2 |
| `stiffness` | `std::optional<ForceVector6>` | Compliance-axis stiffness |
| `desired_force` | `std::optional<ForceVector6>` | Desired force on force axes |

#### ForceSearchParams

Parameters for `InitForceSearch`.

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `hole_axis` | `int` | 2 | Hole axis: 0 X / 1 Y / 2 Z |
| `press_force` | `double` | 0 | Hole-axis pressing force (N, signed) |
| `axis_mode` | `std::optional<ForceAxisModes>` | empty | `[2,2,2,2,2,2]` when omitted; hole and normal-plane axes are overridden by the controller |
| `stiffness` | `std::optional<ForceVector6>` | empty | `[400,400,400,25,25,25]` when omitted; the hole axis is overridden to `0` |
| `sink_depth` | `std::optional<double>` | empty | Sink-depth criterion (mm, > 0); default 3 when omitted |
| `radial_gap` | `std::optional<double>` | empty | Radial-gap criterion (mm, <= 0 disables); default 0 when omitted |
| `radial_window_ms` | `std::optional<double>` | empty | Radial decision window (ms, > 0); default 1000 when omitted |
| `timeout_ms` | `std::optional<double>` | empty | Maximum search time (ms, > 0); default 15000 when omitted |
| `orient_search_axis` | `std::optional<int>` | empty | Orientation search axis: 0 Rx / 1 Ry / 2 Rz; default 2 when omitted |
| `orient_search_amp` | `std::optional<double>` | empty | Orientation search amplitude (N·m, 0 = off); default 0 when omitted |
| `orient_search_freq` | `std::optional<double>` | empty | Orientation search frequency (Hz, > 0); default 0.5 when omitted |
| `search_pattern` | `std::optional<ForceSearchPattern>` | empty | Normal-plane search pattern; Lissajous defaults when omitted |
| `found` | `std::optional<ForceParamTable>` | empty | Parameter table after the hole is found |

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

Static factories are recommended:

```cpp
auto liss   = Codroid::ForceSearchPattern::Lissajous(5.0, 1.0, 6.283);
auto spiral = Codroid::ForceSearchPattern::Spiral(0.5, 5.0, 1.0, "pingpong");
auto sine   = Codroid::ForceSearchPattern::Sine();
```

| Pattern | Fields | Units | Defaults |
|---------|--------|-------|----------|
| lissajous | `amplitude` / `freq_hz` / `period` | N / Hz / s | 5 / 1 / 6.283 |
| spiral | `amplitude_step_per_rev` / `freq_hz` / `max_amplitude` / `sweep` | N/rev / rev/s / N / string | 1 / 0.5 / 5 / `"pingpong"` |
| sine | `u` / `v` (`ForceSineAxisPattern`) | see fields | u offset 3 N, v phase 90° |

`ForceSineAxisPattern` fields: `amplitude_slope` (N/s), `amplitude_offset` (N), `max_amplitude` (N), `freq_hz` (Hz), `phase_deg` (deg).

#### ForceTuneParams

Parameters for `TuneForceParams`: only the fields present in the request are changed; `switch_time_ms` defaults to 250 ms.

| Field | Type | Description |
|-------|------|-------------|
| `stiffness` | `std::optional<ForceVector6>` | Stiffness (N/m, N·m/rad; per-axis >= 0) |
| `damping` | `std::optional<ForceVector6>` | Damping (N·s/m, N·m·s/rad; per-axis > 0, persists after modification) |
| `desired_force` | `std::optional<ForceVector6>` | Desired force (effective in constant-force mode only) |
| `switch_time_ms` | `std::optional<double>` | Transition duration for this call (ms); default 250 when omitted |

#### ForceOverforceProtectionParams

Parameters for `SetOverforceProtection`: partial update.

| Field | Type | Description |
|-------|------|-------------|
| `enable` | `std::optional<bool>` | Master switch; unchanged when omitted (initially `true`) |
| `force_threshold` | `std::optional<ForceVector6>` | Per-direction threshold (N / N·m); 0 = not monitored |
| `hold_ms` | `std::optional<double>` | Duration above threshold (ms); 0 = trigger immediately |

#### ForceDataHealthParams

Parameters for `SetForceDataHealth`: partial update.

| Field | Type | Description |
|-------|------|-------------|
| `enable` | `std::optional<bool>` | Master switch; unchanged when omitted (initially `true`) |
| `timeout_ms` | `std::optional<double>` | Data update timeout (ms); initially 100 |
| `max_packet_loss_ratio` | `std::optional<double>` | Sliding-window packet-loss upper bound [0,1]; initially 0.875 |
| `packet_loss_window` | `std::optional<int>` | Packet-loss statistics window (cycles); initially 1000 |
| `force_saturation` | `std::optional<double>` | Force-range saturation threshold (N); < 1e-3 disables detection |
| `torque_saturation` | `std::optional<double>` | Torque-range saturation threshold (N·m); < 1e-3 disables detection |

### State Structures

#### ClientForceControlState (`GetForceState`)

| Field | Type | Description |
|-------|------|-------------|
| `success` / `msg` | `bool` / `std::string` | Whether the call succeeded and the failure reason |
| `inited` | `bool` | `InitForceCtrl` has been called |
| `inited_mode_mask` | `uint32_t` | bit0 compliance / bit1 constant force / bit2 contact / bit3 search |
| `enabled` | `bool` | Force control has been entered |
| `state` | `ForceSessionState` | Session state |
| `mode` | `ForceMode` | Current/target process mode |
| `error_flags` | `unsigned` | `ForceErrorFlags` bit combination; `state == Error` when non-zero |
| `last_error` | `int` | Event code of the most recent abnormal exit |
| `is_switching` | `bool` | Equal to `state == Switching` |
| `axis_mode` | `ForceAxisModes` | Current per-axis modes (target table while switching) |
| `valid` | `bool` | Whether external-force data is valid |
| `health` | `ForceHealth` | Data health status |
| `is_overforce` | `bool` | Whether overforce is active |
| `is_contact` / `contact_state` | `bool` / `int` | Same as `GetContactState` |
| `is_found` / `search_state` | `bool` / `int` | Same as `GetForceSearchState` |
| `wrench_tcp` / `wrench_base` | `ForceVector6` | External force in tool / base frame |
| `desired_wrench` | `ForceVector6` | Desired force (interpolated during transitions) |
| `track_error` | `ForceVector6` | Force tracking error |
| `delta_pose` | `ForceVector6` | Correction superimposed on the planned pose (mm + rotation vector deg) |

#### ClientContactState (`GetContactState`)

| Field | Type | Description |
|-------|------|-------------|
| `success` / `msg` | `bool` / `std::string` | `success` is `false` when force control is not initialized |
| `contact_state` | `int` | `-2` miss / `-1` not started / `0` contacted / `1` pressing |
| `is_contact` | `bool` | Equal to `contact_state == 0` |
| `contact_axis` | `int` | 0/1/2; `-1` outside contact mode |
| `travel` | `double` | Travel along the pressing direction (mm) |
| `has_contact_pose` | `bool` | Whether `contactPose` was parsed |
| `contact_pose` | `ForceVector6` | Base-frame pose at the decision instant (mm + deg RPY) |

#### ClientForceSearchState (`GetForceSearchState`)

| Field | Type | Description |
|-------|------|-------------|
| `success` / `msg` | `bool` / `std::string` | `success` is `false` when force control is not initialized |
| `search_state` | `int` | `-2` timeout / `-1` not started / `0` found / `1` pressing / `2` searching |
| `is_found` | `bool` | Equal to `search_state == 0` |
| `hole_axis` | `int` | 0/1/2; `-1` outside search mode |
| `sink_depth` | `double` | Sink depth relative to the pressing baseline (mm) |
| `radial_displacement` | `double` | Radial displacement from the search origin within the normal plane (mm) |
| `has_found_pose` | `bool` | Whether `foundPose` was parsed |
| `found_pose` | `ForceVector6` | Base-frame pose at the decision instant (mm + deg RPY) |

#### ClientForceCalibrationResult (`ForceCtrlZeroCalibration`)

| Field | Type | Description |
|-------|------|-------------|
| `success` / `msg` | `bool` / `std::string` | Whether the call succeeded and the failure reason |
| `has_ext_wrench_after_tare` | `bool` | Whether `extWrenchAfterTare` was parsed |
| `ext_wrench_after_tare` | `ForceVector6` | External force after calibration (world frame, N / N·m) |

`Ok()` is equivalent to `success`.

---

## Interface Reference

The `id` parameter of every interface is the request sequence number (default 1). A return value with `CommandResult::Ok() == true` means the command was **accepted**; on failure, `error_msg` contains the controller `msg` or a framework error.

### Zero-Force Calibration

```cpp
ClientForceCalibrationResult ForceCtrlZeroCalibration(int calibrationTimeMs = 1000, int id = 1);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `calibrationTimeMs` | `int` | 1000 | Calibration duration (ms, > 0) |
| `id` | `int` | 1 | Request ID |

- The SDK wait timeout is automatically set to `calibrationTimeMs + 5000` ms.
- Requires a configured 6-axis force sensor, a stationary robot, no external contact, and correct payload configuration.
- On failure, check `msg`: no sensor `16100`, not stationary `16101`, invalid duration `16103`, configuration write failure `13835`.

### Initialize Force Control

```cpp
CommandResult InitForceCtrl(const ForceCtrlInitParams& params, int id = 1);
```

- Accepted only when `state == Disabled`.
- **Clears the configured parameter tables of all four process modes**; call `Init*` and then `Enable*` again afterwards.
- `user_frame_rpy` is required when `frame == User`; passing it with any other frame throws `std::invalid_argument` locally.

### Configure Process Modes

```cpp
CommandResult InitCompliance(const ForceComplianceParams& params, int id = 1);
CommandResult InitConstForce(const ForceConstForceParams& params, int id = 1);
CommandResult InitContact(const ForceContactParams& params, int id = 1);
CommandResult InitForceSearch(const ForceSearchParams& params, int id = 1);
```

- `InitForceCtrl` must be called first.
- When `state == Disabled`, any mode can be configured; while running (`state >= 10`), only modes **not currently active** can be configured.
- Each mode requires at least one non-position axis (`InitContact` / `InitForceSearch` are overridden by the controller according to the contact/hole axis).
- A `contact_axis` / `hole_axis` outside 0–2 throws `std::invalid_argument` locally.

### Enter / Switch Modes

```cpp
CommandResult EnableCompliance(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
CommandResult EnableConstForce(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
CommandResult EnableContact(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
CommandResult EnableForceSearch(std::optional<int> switchTimeMs = std::nullopt, int id = 1);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `switchTimeMs` | `std::optional<int>` | empty | Smoothing window (ms); empty = controller default 200; 0 = immediate switch (not recommended) |

Preconditions for entering (validated by the controller on first entry, `16111`):

1. TCP speed < 1 mm/s (reported separately as `16110` when moving);
2. Robot is `Ready`;
3. Mode is `Auto` or `Remote`;
4. Not in rescue mode;
5. No uncleared errors.

After acceptance, `state` progresses as `Pending(1)` → `Switching(3)` → target mode `10`–`13`. Do **not** treat `success` as "effective".

### Online Tuning

```cpp
CommandResult TuneForceParams(const ForceTuneParams& params, int id = 1);
```

- Accepted only in compliance (`state == 10`) or constant-force (`state == 11`) mode; contact/search and other states return `16121`.
- `success == true` means the transition has started; `state` is `3` during the transition.
- `switch_time_ms < 0` throws `std::invalid_argument` locally.

### Stop Force Control

```cpp
CommandResult StopForceCtrl(int smoothTimeMs = -1, int id = 1);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `smoothTimeMs` | `int` | -1 | Exit ramp (ms); `< 0` omits the field and uses the controller default 300 |

- `Pending(1)`: cancels entry and returns directly to `Disabled(0)`.
- `Switching(3)` / `Error(4)` / `10`–`13`: accepted; `state` becomes `Stopping(2)` and returns to `0` after the ramp.
- `Disabled(0)`: returns `"force control not enabled"`.
- Rejected while a trajectory is executing; stop motion first.

### Read State

```cpp
ClientForceControlState GetForceState(int id = 1);
ClientContactState GetContactState(int id = 1);
ClientForceSearchState GetForceSearchState(int id = 1);
```

- All three take no input parameters and are read-only snapshots that do not change the session.
- When force control is not initialized, `GetContactState` / `GetForceSearchState` return `success == false`; the SDK does **not** treat this as an exception.
- On communication errors, `success == false` and `msg` describes the error; with `SetThrowOnCommandError(true)` a `CodroidCommandException` is thrown.

### Safety Parameters

```cpp
CommandResult SetOverforceProtection(const ForceOverforceProtectionParams& params, int id = 1);
CommandResult SetForceDataHealth(const ForceDataHealthParams& params, int id = 1);
```

- Both commands are **partial updates**: only the fields present in the request are changed; omitted fields keep their current values.
- Can be called in any state; takes effect in the next control cycle.

### Blocking Helpers

```cpp
int DoContact(double timeout_s = 60.0, double poll_interval_s = 0.1);
int DoForceSearch(double timeout_s = 60.0, double poll_interval_s = 0.1);
```

- `DoContact`: calls `EnableContact` and then polls `GetForceState` until `contact_state` is `0` (contacted) or `-2` (missed); returns that value.
- `DoForceSearch`: calls `EnableForceSearch` and then polls until `search_state` is `0` (found) or `-2` (timeout); returns that value.
- Throws `CodroidException` if the request is rejected, overforce occurs, communication fails, or the overall timeout elapses.
- **Actually enables force control and may move the robot**; verify safety conditions before calling.

---

## State Machine and Errors

### Session States

```
                 enableX                       (switch complete)
 Disabled(0) ───────────▶ Pending(1) ───▶ Switching(3) ───────▶ 10 / 11 / 12 / 13
     ▲                        │  stop          ▲     ▲
     │                        └──────┐         │     └──enableX── switch between modes
     │                               │         │
     └──────────── Stopping(2) ◀─────┴─────────┘
```

- `state >= 10`: the mode is effective.
- `is_switching == true` (`state == 3`): switching; `mode` is the target mode.
- `state == 4`: error state; inspect `error_flags` / `last_error`.

### Error Flags

| Bit | Value | Meaning | Clearing |
|-----|-------|---------|----------|
| bit0 | 1 | Overforce | Cleared automatically after the force falls below the recovery ratio; `state` returns to the pre-overforce state |
| bit1 | 2 | Contact miss (sticky) | Cleared when the corresponding `EnableContact` is accepted, or when exiting to `Disabled` |
| bit2 | 4 | Search timeout (sticky) | Cleared when the corresponding `EnableForceSearch` is accepted, or when exiting to `Disabled` |

For sticky errors, call `InitContact` / `InitForceSearch` and then `Enable*` again to retry in place; `StopForceCtrl` is not required first. When overforce and a sticky bit are both present, overforce takes precedence.

### Sub-States

| `contact_state` | Meaning | `search_state` | Meaning |
|-----------------|---------|----------------|---------|
| `-2` | Missed contact | `-2` | Search timeout |
| `-1` | Not started / exited | `-1` | Not started / exited |
| `0` | Contacted (`contacted` table switch complete) | `0` | Hole found (`found` table switch complete) |
| `1` | Pressing / table switching | `1` | Pressing |
| | | `2` | Normal-plane searching / table switching |

---

## Safety Mechanisms

The following monitors are enabled by default:

- **Overforce protection**: active after entering force control. Exceeding the threshold first triggers a protective stop (`16109`, `Error` bit0); staying above the threshold for `escalateMs` triggers an emergency stop (`16112`) and exits force control.
- **Contact miss**: `16108`; the contact axis switches to position mode and releases pressure, `Error` bit1 (sticky).
- **Search timeout**: `16120`; the hole axis stays in force control, and the desired force and curve force drop to 0, `Error` bit2 (sticky).
- **Search resonance**: `EnableForceSearch` validates the normal-plane displacement gain on acceptance and rejects requests exceeding the configured threshold.
- **Output limiting**: task-space force/torque magnitude limits.
- **Data health**: exits force control and holds position on timeout, saturation, packet loss, or invalid values; events `16116`–`16119`.

---

## Complete Example

See `examples_client/09_force_control.cpp` (build target `client_09_force_control`). The example mirrors the Python SDK
`examples/16_force_control.py` and demonstrates the four process modes classified by force-control process package v1.2:

| Scenario | Description |
|----------|-------------|
| `compliance` | Full-axis admittance compliance with joint reciprocating motion |
| `constant_force` | 2 N constant force along Z, tuned online to 5 N and 2 N |
| `contact` | 5 N surface finding along Z, compliance in X/Y |
| `search` | 5 N pressing along Z, spiral search in the normal plane, 15 mm sink for hole detection |

Each scenario first performs 1 s of zero-force calibration, then calls `InitForceCtrl` again and configures the corresponding mode, and exits force control at the end;
after all demos finish, the robot is powered off and remote mode is exited automatically.

```bash
client_09_force_control                        # run all four demos in sequence (applies force/pressing)
client_09_force_control --demo compliance      # run only the compliance demo
client_09_force_control --demo contact search  # select multiple scenarios
client_09_force_control --robot 192.168.1.136  # specify the controller IP
```

Constant-force/contact/search modes make the robot apply force or press, so verify workspace safety before running; before entering force control the TCP
speed must be near 0 and the robot must be in a state where it can be enabled and remotely controlled.

<div style="page-break-after: always;"></div>

# Data Types and Enums

## Communication

### CommandResult

Result of most TCP commands.

```cpp
struct CommandResult {
    int id = 0;
    std::string ty;
    std::string error_msg;
    std::string raw_json;

    bool Ok() const noexcept;
};
```

| Property | Type | Description |
|----------|------|-------------|
| `id` | `int` | Request ID |
| `ty` | `string` | Response type / route |
| `error_msg` | `string` | Error message (empty means success) |
| `raw_json` | `string` | Complete response JSON |

| Method | Return Type | Description |
|--------|-------------|-------------|
| `Ok()` | `bool` | Returns `true` if `error_msg` is empty |

---

## Real-Time Data

### ClientRealtimeState

CRI real-time data snapshot, containing joint positions, TCP pose, status flags, etc.

#### Timestamp

| Property | Type | Description |
|----------|------|-------------|
| `timestamp_ms` | `int64_t` | Controller-side timestamp in milliseconds |
| `data_valid` | `bool` | Whether data is valid |

#### Status Flags

| Property | Type | Description |
|----------|------|-------------|
| `status1_raw` | `uint16_t` | Controller raw status register 1 |
| `status2_raw` | `uint16_t` | Controller raw status register 2 |
| `project_running` | `bool` | Whether a program is currently running |
| `project_stopped` | `bool` | Whether the program has stopped |
| `project_paused` | `bool` | Whether the program is paused |
| `enabling` | `bool` | Whether the enable switch is active |
| `not_enabled` | `bool` | Robot is not in enabled state |
| `manual_mode` | `bool` | Currently in manual operation mode |
| `dragging` | `bool` | Robot is in drag teaching state |
| `in_motion` | `bool` | Robot has axes currently in motion |
| `collision_stopped` | `bool` | Robot stopped due to collision detection |
| `in_safety_position` | `bool` | Robot has reached safety position |
| `has_alarm` | `bool` | Controller has active alarm |
| `simulation_mode` | `bool` | Controller is in simulation mode |
| `emergency_stop_pressed` | `bool` | Emergency stop button is pressed |
| `rescue_mode` | `bool` | Robot is in collision rescue mode |
| `auto_mode` | `bool` | Controller is in auto mode |
| `remote_mode` | `bool` | Controller is in remote mode |
| `realtime_control_mode` | `bool` | Controller is in real-time control mode |
| `cri_error_code` | `uint8_t` | CRI protocol error code |

#### Joint Data

| Property | Type | Description |
|----------|------|-------------|
| `joint_position` | `vector<double>` | Current joint angles in degrees |
| `joint_velocity` | `vector<double>` | Current joint angular velocities |
| `joint_output_torque` | `vector<double>` | Current joint output torque percentages |
| `joint_external_force` | `vector<double>` | External forces detected at each joint |

#### TCP Data

| Property | Type | Description |
|----------|------|-------------|
| `tcp_pose` | `vector<double>` | Tool center point pose, XYZ in mm, ABC in degrees |
| `tcp_velocity` | `vector<double>` | TCP six-dimensional velocity |
| `tcp_linear_velocity_mm_s` | `double` | TCP linear velocity scalar |

#### External Axis

| Property | Type | Description |
|----------|------|-------------|
| `external_axis_position` | `vector<double>` | External axis (e.g., track, turntable) position array |

---

## IO Related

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

| Property | Type | Description |
|----------|------|-------------|
| `type` | `string` | IO type string |
| `port` | `int` | Port number |
| `value` | `double` | Value |
| `address` | `int` | Register address |

---

## Robot Settings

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

**ClientRobotFrame properties:**

| Property | Type | Description |
|----------|------|-------------|
| `id` | `int` | Frame slot number (0~15) |
| `x`, `y`, `z` | `double` | Position offset (mm) |
| `a`, `b`, `c` | `double` | Orientation angles (degrees) |

**ClientRobotPayload properties:**

| Property | Type | Description |
|----------|------|-------------|
| `id` | `int` | Payload configuration slot number |
| `m` | `double` | Payload mass (kg) |
| `mx`, `my`, `mz` | `double` | Center of mass offset (mm) |

> Protocol 2.2.9 does not define payload-table read/write APIs. `ClientRobotPayload` is retained only for the `ClientRobotParameters.payload` field.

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

| Property | Type | Description |
|----------|------|-------------|
| `valid` | `bool` | Whether data is valid (false on failure) |
| `default_tool_id` | `int` | Current tool frame number (0~15) |
| `default_payload_id` | `int` | Not provided by protocol 2.2.9; always 0 |
| `default_coordinate_id` | `int` | Current user coordinate frame number (0~15) |
| `max_payload` | `double` | Not provided by protocol 2.2.9; always 0 |
| `tool` | `vector<ClientRobotFrame>` | Tool table, 16 entries (id 0~15) |
| `payload` | `vector<ClientRobotPayload>` | Not provided by protocol 2.2.9; empty |
| `coordinate` | `vector<ClientRobotFrame>` | User coordinate table, 16 entries (id 0~15) |

---

## Publish/Subscribe

### ClientPublishNotification

```cpp
struct ClientPublishNotification {
    std::string ty;
    std::string db_json;
    std::string raw_json;
};
```

| Property | Type | Description |
|----------|------|-------------|
| `ty` | `string` | Topic type |
| `db_json` | `string` | Business payload JSON string |
| `raw_json` | `string` | Complete JSON text |

### ClientPublishSubscription

```cpp
class ClientPublishSubscription {
public:
    void Dispose();
    bool IsValid() const noexcept;
};
```

| Method | Description |
|--------|-------------|
| `Dispose()` | End subscription early (similar to destruction) |
| `IsValid()` | Whether still bound to valid internal resources |

---

## Global Variables

### Variable

```cpp
struct Variable {
    std::string val;
    std::string nm;

    template<typename T>
    Variable(const T& value, const std::string& note = "");
};
```

| Property | Type | Description |
|----------|------|-------------|
| `val` | `string` | Variable JSON value string |
| `nm` | `string` | Variable remark name |

---

## Kinematics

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

**FKParams properties:**

| Property | Type | Description |
|----------|------|-------------|
| `jp` | `vector<double>` | 6 joint angles (degrees) |
| `coor` | `vector<double>` | User coordinate frame |
| `tool` | `vector<double>` | Tool coordinate frame |
| `ep` | `vector<double>` | External axis positions |

**IKParams properties:**

| Property | Type | Description |
|----------|------|-------------|
| `cp` | `vector<double>` | TCP pose [x,y,z,rx,ry,rz] (mm + degrees) |
| `rj` | `vector<double>` | Reference joint angles (degrees) |
| `ep` | `vector<double>` | External axis positions |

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

| Property | Type | Description |
|----------|------|-------------|
| `pos` | `vector<double>` | Current TCP pose in world coordinates |
| `offset` | `vector<double>` | [dx,dy,dz,drx,dry,drz] offset |
| `coorType` | `CoorType` | User or tool coordinate frame |
| `posCoor` | `vector<double>` | TCP pose in position coordinate frame |
| `coor` | `vector<double>` | User coordinate frame definition |

---

## Exceptions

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

**CodroidCommandException properties:**

| Property | Type | Description |
|----------|------|-------------|
| `request_id()` | `int` | Identifier for matching request with response |
| `command_ty()` | `string` | String identifier indicating which CRI command failed |
| `controller_error()` | `string` | Controller's error description |
| `raw_response_json()` | `string` | Complete response JSON for further diagnosis |

---

## Firmware Version Constant

```cpp
inline constexpr const char* MinControllerFirmware = "2.3.3.43";
```

<div style="page-break-after: always;"></div>

# CRI Real-Time Data and Control API Reference

## CRI Data Push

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

## CRI Real-Time Control

### StartCriControl / StopCriControl

```cpp
CommandResult StartCriControl(int filterType, int durationMs, int startBuffer, int id = 1);
CommandResult StopCriControl(int id = 1);
```

---

## CriRealtimeDispatcher

Send 64-byte command frames to controller CRI real-time control UDP port.

```cpp
#include "Codroid/cri_realtime_dispatcher.hpp"
```

### Constructor

```cpp
explicit CriRealtimeDispatcher(std::string controller_ip, int controller_udp_port = 9030,
                               bool convert_to_si = true);
```

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `controller_ip` | `string` | — | Robot controller IP address |
| `controller_udp_port` | `int` | 9030 | UDP port for sending commands |
| `convert_to_si` | `bool` | `true` | If `true`, converts degrees to radians and mm to meters before sending |

### SendCommand

```cpp
void SendCommand(const std::array<double, 6>& position6, TrajectorySpace space);
```

| Parameter | Type | Description |
|-----------|------|-------------|
| `position6` | `array<double, 6>` | Target position, must be exactly 6 elements |
| `space` | `TrajectorySpace` | Coordinate space: `Joint` or `Cartesian` |

```cpp
CriRealtimeDispatcher dispatcher("192.168.8.136");
dispatcher.SendCommand({0, 0, 90, 0, 90, 0}, TrajectorySpace::Joint);
```

### SendTrajectory

```cpp
void SendTrajectory(const std::vector<TrajectoryPoint>& trajectory, TrajectorySpace space, int period_ms,
                    const std::atomic<bool>* cancel = nullptr);
```

| Parameter | Type | Description |
|-----------|------|-------------|
| `trajectory` | `vector<TrajectoryPoint>` | Trajectory point sequence to send |
| `space` | `TrajectorySpace` | Coordinate space: `Joint` or `Cartesian` |
| `period_ms` | `int` | Time interval between adjacent points (milliseconds) |
| `cancel` | `atomic<bool>*` | Cancellation flag (optional) |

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

Offline trajectory generation.

```cpp
#include "Codroid/trajectory_generator.hpp"
```

### Generate

```cpp
static std::vector<TrajectoryPoint> Generate(const std::array<double, 6>& start,
                                             const std::array<double, 6>& target,
                                             const TrajectoryRequest& request);
```

| Parameter | Type | Description |
|-----------|------|-------------|
| `start` | `array<double, 6>` | Start position |
| `target` | `array<double, 6>` | Target position |
| `request` | `TrajectoryRequest` | Trajectory generation parameters |

**Returns:** `vector<TrajectoryPoint>` — Trajectory point sequence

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

| Property | Type | Default | Description |
|----------|------|---------|-------------|
| `space` | `TrajectorySpace` | `Joint` | Trajectory coordinate space |
| `profile` | `TrajectoryProfile` | `Trapezoidal` | Motion curve type |
| `duration_s` | `double` | 1.0 | Total duration (seconds) |
| `frequency_hz` | `double` | 250.0 | Sampling frequency (Hz) |
| `max_velocity` | `double` | 0.0 | Maximum velocity |
| `max_acceleration` | `double` | 0.0 | Maximum acceleration |
| `max_jerk` | `double` | 0.0 | Maximum jerk |

### TrajectorySpace / TrajectoryProfile

```cpp
enum class TrajectorySpace { Joint, Cartesian };
enum class TrajectoryProfile { Cubic, Trapezoidal };
```

| Name | Description |
|------|-------------|
| `TrajectorySpace::Joint` | Joint space: positions are joint angles |
| `TrajectorySpace::Cartesian` | Cartesian space: positions are tool poses |
| `TrajectoryProfile::Cubic` | Cubic polynomial curve: smooth acceleration/deceleration |
| `TrajectoryProfile::Trapezoidal` | Trapezoidal velocity curve |

---

## Complete Example

```cpp
#include "Codroid/client.hpp"
#include "Codroid/cri_realtime_dispatcher.hpp"
#include "Codroid/trajectory_generator.hpp"

// 1. Connect
Codroid::CodroidClient robot;
robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");

// 2. Start CRI data push
robot.StartCriDataPush("192.168.8.150", 9030);
robot.WaitForCriData(5.0);

// 3. Start real-time control
robot.StartCriControl(1, 4, 5);

// 4. Wait for real-time control mode
while (!robot.GetRobotRealtimeState().realtime_control_mode) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
}

// 5. Generate trajectory
auto state = robot.GetRobotRealtimeState();
std::array<double, 6> start;
for (int i = 0; i < 6; i++) start[i] = state.joint_position[i];

Codroid::TrajectoryRequest request;
request.space = Codroid::TrajectorySpace::Joint;
request.duration_s = 2.0;
request.frequency_hz = 250;

auto trajectory = Codroid::TrajectoryGenerator::Generate(
    start, {10, 0, 90, 0, 90, 0}, request);

// 6. Send trajectory
Codroid::CriRealtimeDispatcher dispatcher("192.168.8.136", 9030, true);
dispatcher.SendTrajectory(trajectory, Codroid::TrajectorySpace::Joint, 4);

// 7. Cleanup
robot.StopCriControl();
robot.StopCriDataPush();
robot.Disconnect();
```

<div style="page-break-after: always;"></div>

# IO and Register API Reference

## Digital IO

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

## Analog IO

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

## Registers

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

## Complete Example

```cpp
#include "Codroid/client.hpp"

Codroid::CodroidClient robot;
robot.ConnectRemoteAndSwitchOn("192.168.8.136", 9001, "192.168.8.150");

// IO operations
int di0 = robot.GetDi(0);
robot.SetDo(10, di0);

double ai0 = robot.GetAi(0);
robot.SetAo(0, 3.3);

// Register operations
double value = robot.GetRegisterValue(49100);
robot.SetRegisterValue(49100, value + 1);

// Batch read
std::vector<int> addresses = {49100, 49101, 49102};
auto values = robot.GetRegisterValues(addresses);

robot.Disconnect();
```

<div style="page-break-after: always;"></div>

# Utilities API Reference

## Publish/Subscribe

### SubscribePublishTopic

```cpp
ClientPublishSubscription SubscribePublishTopic(
    std::string topicTy,
    std::function<void(const ClientPublishNotification&)> handler,
    int tc_milliseconds = 100);
```

### Available Topics

| Topic | Description |
|-------|-------------|
| `publish/ProjectState` | Project running state |
| `publish/VarUpdate` | Variable update |
| `publish/RobotStatus` | Robot status |
| `publish/RobotPosture` | Robot posture |
| `publish/RobotCoordinate` | Coordinate system |
| `publish/Log` | Log |
| `publish/Error` | Error |

### PublishTopics Constants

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

## Global Variables

### GetGlobalVars / SaveGlobalVars / RemoveGlobalVars

```cpp
nlohmann::json GetGlobalVars(int id = 1);
CommandResult SaveGlobalVars(const std::map<std::string, Variable>& vars, int id = 1);
CommandResult RemoveGlobalVars(const std::vector<std::string>& names, int id = 1);
```

---

## Kinematics

### ForwardKinematics / InverseKinematics

```cpp
std::vector<double> ForwardKinematics(const FKParams& params, int id = 1);
std::vector<double> InverseKinematics(const IKParams& params, int id = 1);
```

### CalculateRelativePose

```cpp
std::vector<double> CalculateRelativePose(const RelativePoseParams& params, int id = 1);
```

### CposToCpos / CposToCposPose (v2.1.10+)

Coordinate system transformation: convert a TCP pose from coordinate system 1 + tool 1 to coordinate system 2 + tool 2. Protocol `Robot/cpostocpos`.

```cpp
// Returns raw double array
std::vector<double> CposToCpos(const std::vector<double>& cp,
                               const std::vector<double>& coor1, const std::vector<double>& tool1,
                               const std::vector<double>& coor2, const std::vector<double>& tool2,
                               int id = 1);

// Returns CartesianPoint
CartesianPoint CposToCposPose(const CartesianPoint& cp,
                              const std::vector<double>& coor1, const std::vector<double>& tool1,
                              const std::vector<double>& coor2, const std::vector<double>& tool2,
                              int id = 1);
```

| Parameter | Description |
|-----------|-------------|
| `cp` | Current TCP pose `[x,y,z,a,b,c]` (mm+deg) |
| `coor1` | Source coordinate system `[x,y,z,a,b,c]` |
| `tool1` | Source tool `[x,y,z,a,b,c]` |
| `coor2` | Target coordinate system `[x,y,z,a,b,c]` |
| `tool2` | Target tool `[x,y,z,a,b,c]` |

```cpp
auto result = robot.CposToCpos({400,200,500,180,0,90},
                               {0,0,0,0,0,0}, {0,0,0,0,0,0},
                               {100,0,0,0,0,0}, {0,0,100,0,0,0});
```

---

## End-Effector RS485 Communication (v2.1.10+)

Protocol endpoints: `RS485Flange/init`, `RS485Flange/flush`, `RS485Flange/read`, `RS485Flange/write`.

### Rs485Init

```cpp
CommandResult Rs485Init(int baudrate, RS485StopBits stopBit = RS485StopBits::One,
                        RS485Parity parity = RS485Parity::None, int id = 1);
```

Initialize end-effector RS485 communication (`RS485Flange/init`). Supported baud rates: 2000000, 1000000, 921600, 460800, 230400, 128000, 115200, 57600, 56000, 38400, 19200, 14400, 9600, 4800, 2400, 1200, 600, 300, 110. `stopBit` is 1 or 2 (default 1); `parity` is `None` (0), `Odd` (1), or `Even` (2) (default `None`).

### Rs485Flush

```cpp
CommandResult Rs485Flush(int id = 1);
```

Flush the end-effector RS485 read buffer (`RS485Flange/flush`).

### Rs485Read

```cpp
nlohmann::json Rs485Read(int length, int id = 1);
```

Read end-effector RS485 data (`RS485Flange/read`). `length` is 1–250 bytes. The returned `db` is an array of unsigned byte values; an empty array means the read failed.

### Rs485Write

```cpp
CommandResult Rs485Write(const std::vector<uint8_t>& data, int id = 1);
```

Write end-effector RS485 data (`RS485Flange/write`). Each element is an unsigned byte value (0–255).

```cpp
robot.Rs485Init(115200, Codroid::RS485StopBits::One, Codroid::RS485Parity::None);
robot.Rs485Flush();
auto data = robot.Rs485Read(7);  // 1~250 bytes; empty array means read failed
robot.Rs485Write({0x01, 0x03, 0x00, 0x00, 0x00, 0x01, 0x84, 0x0A});
```

---

## Project Control Extensions (v2.1.10+)

### SetStartLine / ClearStartLine

```cpp
CommandResult SetStartLine(int line, int id = 1);
CommandResult ClearStartLine(int id = 1);
```

Set/clear project execution start line.

### GetProjectVar

```cpp
nlohmann::json GetProjectVar(int id = 1);
```

Get current project variable values (only valid during project execution).

### GetGlobalVarsCatalog

```cpp
nlohmann::json GetGlobalVarsCatalog(int id = 1);
```

Get global variables catalog (same protocol as `GetGlobalVars`, parsed into `name → {Value, Remark}`).

---

## Register Extensions (v2.1.10+)

### SetExtendArrayType / RemoveExtendArray

```cpp
CommandResult SetExtendArrayType(int index, ExtendArrayType type, int id = 1);
CommandResult RemoveExtendArray(int index, int id = 1);
```

Set/reset extended array element type.

---

## Console UTF-8

### ConsoleUtf8

```cpp
#include "Codroid/console_utf8.hpp"

// Windows console UTF-8 support
#ifdef _WIN32
Codroid::ConsoleUtf8::InitConsoleUtf8();
#endif
```

---

## Complete Example

```cpp
#include "Codroid/client.hpp"

// Publish/Subscribe
auto sub = robot.SubscribePublishTopic(
    Codroid::PublishTopics::RobotStatus,
    [](const Codroid::ClientPublishNotification& n) {
        std::cout << "Status: " << n.db_json << std::endl;
    }
);

// Global variables
robot.SaveGlobalVars({
    {"counter", Codroid::Variable(42, "Counter")},
    {"name", Codroid::Variable(std::string("test"), "Name")}
});

// Kinematics
Codroid::FKParams fk({0, 0, 90, 0, 90, 0});
auto tcp = robot.ForwardKinematics(fk);

Codroid::IKParams ik({400, 0, 300, 180, 0, 0});
ik.rj = {0, 0, 90, 0, 90, 0};
auto joints = robot.InverseKinematics(ik);
```
