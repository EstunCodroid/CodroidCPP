#include "Codroid/client.hpp"
#include "Codroid/console_utf8.hpp"
#include <chrono>
#include <csignal>
#include <cstdio>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace Codroid;
using namespace std::chrono;
using V6 = ForceVector6;
using AX = ForceAxisModes;
using State = ClientForceControlState;

// 导纳参数：刚度 K、阻尼 D（v1.2 无质量项）
static const V6 STIFFNESS{800, 800, 800, 50, 50, 50};        // N/m, N·m/rad
static const V6 DAMPING{250, 250, 250, 7.5, 7.5, 7.5};       // N·s/m, N·m·s/rad

static const AX AXIS_ALL_COMPLIANT{
    ForceAxisMode::Compliant, ForceAxisMode::Compliant, ForceAxisMode::Compliant,
    ForceAxisMode::Compliant, ForceAxisMode::Compliant, ForceAxisMode::Compliant};
static const AX AXIS_Z_FORCE{
    ForceAxisMode::Position, ForceAxisMode::Position, ForceAxisMode::Force,
    ForceAxisMode::Position, ForceAxisMode::Position, ForceAxisMode::Position};
static const AX AXIS_SURFACE_FOLLOW{
    ForceAxisMode::Compliant, ForceAxisMode::Compliant, ForceAxisMode::Force,
    ForceAxisMode::Position, ForceAxisMode::Position, ForceAxisMode::Position};
// 搜索表同手册示例 [2,2,1,2,2,2]：控制器初始化时把孔轴覆写为力、法面覆写为柔顺
static const AX AXIS_SEARCH{
    ForceAxisMode::Compliant, ForceAxisMode::Compliant, ForceAxisMode::Force,
    ForceAxisMode::Compliant, ForceAxisMode::Compliant, ForceAxisMode::Compliant};
static const AX AXIS_ALL_POSITION{
    ForceAxisMode::Position, ForceAxisMode::Position, ForceAxisMode::Position,
    ForceAxisMode::Position, ForceAxisMode::Position, ForceAxisMode::Position};

// ---------------------------------------------------------------------------
// 中断处理：Ctrl+C 时置位，轮询/等待中抛出 Interrupted，由 main 统一安全退出。
// ---------------------------------------------------------------------------

namespace {

struct Interrupted {};

volatile std::sig_atomic_t g_interrupted = 0;

extern "C" void on_sigint(int) {
    g_interrupted = 1;
}

void check_interrupt() {
    if (g_interrupted)
        throw Interrupted{};
}

// 可被 Ctrl+C 打断的 sleep（Python time.sleep 会被 KeyboardInterrupt 打断）。
void sleep_s(double seconds) {
    const auto end = steady_clock::now() + duration<double>(seconds);
    while (steady_clock::now() < end) {
        check_interrupt();
        std::this_thread::sleep_for(milliseconds(50));
    }
    check_interrupt();
}

std::string fmt6(const V6& v) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "[%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
                  v[0], v[1], v[2], v[3], v[4], v[5]);
    return buf;
}

const char* health_name(ForceHealth h) {
    switch (h) {
    case ForceHealth::Ok:         return "OK";
    case ForceHealth::Invalid:    return "INVALID";
    case ForceHealth::Timeout:    return "TIMEOUT";
    case ForceHealth::Saturated:  return "SATURATED";
    case ForceHealth::PacketLoss: return "PACKET_LOSS";
    }
    return "UNKNOWN";
}

State gs(CodroidClient& r) {
    State s = r.GetForceState();
    if (!s.success)
        throw CodroidException("getForceState 被拒绝: " + s.msg);
    return s;
}

// 打印一行关键力控状态。
void show(CodroidClient& r, const std::string& tag) {
    const State s = gs(r);
    std::printf("  [%s] 状态 %d 模式 %d | 外力 %s | 期望 %s | 误差 %s | "
                "接触 %s 过力 %s 健康 %s\n",
                tag.c_str(), static_cast<int>(s.state), static_cast<int>(s.mode),
                fmt6(s.wrench_tcp).c_str(), fmt6(s.desired_wrench).c_str(),
                fmt6(s.track_error).c_str(),
                s.is_contact ? "True" : "False", s.is_overforce ? "True" : "False",
                health_name(s.health));
}

// enableX 受理后轮询 getForceState.state 到目标模式（0 → 1 → 3 → 10..13）。
void wait_mode(CodroidClient& r, ForceSessionState expected, double timeout_s = 10.0) {
    const auto deadline = steady_clock::now() + duration<double>(timeout_s);
    while (true) {
        const State s = gs(r);
        if (s.state == expected)
            return;
        if (s.state == ForceSessionState::Error)
            throw CodroidException("力控进入失败: lastError=" + std::to_string(s.last_error));
        if (steady_clock::now() >= deadline)
            throw CodroidException("力控进入超时: state=" + std::to_string(static_cast<int>(s.state)) +
                                   " 目标 " + std::to_string(static_cast<int>(expected)));
        sleep_s(0.1);
    }
}

// 退出力控并等到 Disabled，避免下一次 Init 被 16167 拒绝。
void stop_force(CodroidClient& r) {
    try {
        r.StopForceCtrl(500);
    } catch (const Interrupted&) {
        throw;
    } catch (const std::exception&) {
    }
    const auto deadline = steady_clock::now() + seconds(5);
    while (gs(r).state != ForceSessionState::Disabled && steady_clock::now() < deadline)
        sleep_s(0.1);
}

// 零力校准：清除六维力零点漂移（机器人须静止、无外部接触）。
void clear_force(CodroidClient& r, const std::string& tag) {
    const ClientForceCalibrationResult resp = r.ForceCtrlZeroCalibration(1000);
    if (resp.has_ext_wrench_after_tare)
        std::printf("  [%s] 已清除外力: %s\n", tag.c_str(), fmt6(resp.ext_wrench_after_tare).c_str());
    else
        std::printf("  [%s] 已清除外力: (无数据)\n", tag.c_str());
}

// 力控会话：TCP 坐标系 + 阻尼（v1.2 无质量项）。
void init_force(CodroidClient& r) {
    ForceCtrlInitParams p;
    p.frame = ForceFrame::Tcp;
    p.damping = DAMPING;
    r.InitForceCtrl(p);
}

// 全轴柔顺 + 关节往复运动。
void demo_compliance(CodroidClient& r) {
    check_interrupt();
    std::puts("\n===== 演示一 [compliance]：导纳-柔顺 =====");
    clear_force(r, "compliance");
    init_force(r);
    ForceComplianceParams p;
    p.axis_mode = AXIS_ALL_COMPLIANT;
    p.stiffness = STIFFNESS;
    r.InitCompliance(p);
    r.EnableCompliance(200);
    wait_mode(r, ForceSessionState::Compliance);
    sleep_s(2);

    const JointPoint p1 = JointPoint::Degrees({160, 0, 90, 0, 90, 0});
    const JointPoint p2 = JointPoint::Degrees({180, 0, 90, 0, 90, 0});
    for (int i = 0; i < 2; ++i) {
        r.MovJ(p1, 30, 100);
        sleep_s(3);
        show(r, "compliance");
        r.MovJ(p2, 30, 100);
        sleep_s(3);
        show(r, "compliance");
    }

    stop_force(r);
}

// Z 轴恒力 2N，运行中在线调参。
void demo_constant_force(CodroidClient& r) {
    check_interrupt();
    std::puts("\n===== 演示二 [constant_force]：导纳-恒力跟踪 =====");
    clear_force(r, "constant_force");
    init_force(r);

    // 恒力表：Z 轴力控、其余位控；纯力跟踪刚度取 0；期望力带符号
    ForceConstForceParams p;
    p.axis_mode = AXIS_Z_FORCE;
    p.desired_force = V6{0, 0, 2, 0, 0, 0};        // Z 向下 2N
    p.stiffness = V6{0, 0, 0, 0, 0, 0};            // 纯力跟踪取 0
    r.InitConstForce(p);

    // 进入恒力模式，等 state 从 1→3→11
    r.EnableConstForce(500);
    wait_mode(r, ForceSessionState::ConstForce);
    sleep_s(3);                                    // 等出力稳定

    // 运行中在线调参：仅 state=11 受理，过渡完成回到 11
    for (const double fz : {5.0, 2.0}) {
        std::printf("  [constant_force] 在线调整 Z 目标力到 %gN\n", fz);
        ForceTuneParams t;
        t.desired_force = V6{0, 0, fz, 0, 0, 0};
        r.TuneForceParams(t);
        wait_mode(r, ForceSessionState::ConstForce);
        sleep_s(3);
        show(r, "constant_force");
    }

    stop_force(r);                                 // 退力控并等 state 回 0
}

// Z 向 5N 找面，X/Y 柔顺。
void demo_contact(CodroidClient& r) {
    check_interrupt();
    std::puts("\n===== 演示三 [contact]：接触 =====");
    clear_force(r, "contact");
    init_force(r);

    // 接触表：沿 Z 以 5N 压向工件，力达标即判定接触并切到 contacted 表
    ForceContactParams p;
    p.contact_axis = 2;                            // 接触轴：0=X / 1=Y / 2=Z
    p.contact_force = 5.0;                         // 接触力，N，带符号
    p.axis_mode = AXIS_SURFACE_FOLLOW;             // X/Y 柔顺、Z 力控、姿态位控
    p.stiffness = V6{400, 400, 0, 0, 0, 0};        // X/Y 柔顺轴刚度；Z 轴由控制器覆写为 0
    p.max_travel = 150.0;                          // 最大接触行程 mm，超出判扎空
    p.timeout_ms = 10000.0;                        // 最大接触时间 ms，超时判扎空
    ForceParamTable contacted;
    contacted.axis_mode = AXIS_ALL_POSITION;       // 接触后全轴位控，保持位姿
    p.contacted = contacted;
    r.InitContact(p);

    // doContact = enableContact + 轮询到终态：0 已接触 / -2 扎空
    const int res = r.DoContact(15.0);
    std::printf("  [contact] 接触结果 %d（0 已接触 / -2 扎空）\n", res);
    show(r, "contact");
    stop_force(r);                                 // 退力控并等 state 回 0
}

// 按力控 API §8.3：Z 向 5N 压紧，法面螺旋搜索，沉入 15mm 判落孔。
void demo_search(CodroidClient& r) {
    check_interrupt();
    std::puts("\n===== 演示四 [search]：搜孔 =====");
    clear_force(r, "search");
    init_force(r);

    // 进入前把孔轴对准孔口，法面偏差宜在 maxAmplitude/K = 6/500 ≈ 12mm 内
    ForceSearchParams p;
    p.hole_axis = 2;                               // 孔轴：0=X / 1=Y / 2=Z
    p.press_force = 5.0;                           // 按压力 N，带符号，绝对值须 > 1N
    p.axis_mode = AXIS_SEARCH;                     // 孔轴由控制器覆写为力、法面覆写为柔顺
    p.stiffness = V6{500, 500, 0, 30, 30, 30};     // 法面 500 N/m；孔轴刚度由控制器覆写为 0
    p.sink_depth = 15.0;                           // 沉入超过 15mm 判落孔
    p.timeout_ms = 20000.0;                        // 最大搜索时间 20s
    p.orient_search_axis = 2;                      // 姿态搜索轴：Rz
    p.orient_search_amp = 0.0;                     // 0 = 关闭姿态搜索
    p.orient_search_freq = 0.5;                    // 姿态搜索频率 Hz，须 > 0
    // 法面螺旋力-时间曲线
    p.search_pattern = ForceSearchPattern::Spiral(
        0.5,          // freqHz：0.5 圈/s
        6.0,          // maxAmplitude：最大力幅 N，搜索半径 ≈ 6/500 = 12mm
        1.0,          // amplitudeStepPerRev：每圈幅值增量 N/圈，须 > 0
        "pingpong");  // 到上限后回落再上升
    // 落孔后参数表：六维柔顺
    ForceParamTable found;
    found.axis_mode = AXIS_ALL_COMPLIANT;
    found.stiffness = V6{300, 300, 300, 10, 10, 10};
    found.desired_force = V6{0, 0, 0, 0, 0, 0};
    p.found = found;
    r.InitForceSearch(p);

    const int res = r.DoForceSearch(25.0);
    std::printf("  [search] 搜孔结果 %d（0 已落孔 / -2 超时）\n", res);
    const ClientForceSearchState s = r.GetForceSearchState();
    std::printf("  [search] 子状态 %d（1 按压中 / 2 搜索中 / 0 已落孔 / -2 超时）| "
                "沉入 %.2fmm | 径向 %.2fmm\n",
                s.search_state, s.sink_depth, s.radial_displacement);
    if (s.has_found_pose)
        std::printf("  [search] 落孔位姿 %s\n", fmt6(s.found_pose).c_str());
    show(r, "search");
    stop_force(r);
}

// ---------------------------------------------------------------------------
// 命令行 / 收尾
// ---------------------------------------------------------------------------

struct Opt {
    std::string robot = "192.168.1.136";
    std::set<std::string> demos{"all"};
};

bool valid_demo(const std::string& d) {
    return d == "compliance" || d == "constant_force" || d == "contact" ||
           d == "search" || d == "all";
}

void print_usage() {
    std::puts("用法: client_09_force_control [--robot IP] [--demo NAME [NAME ...]]");
    std::puts("  --robot IP   控制器 IP（默认 192.168.1.136）");
    std::puts("  --demo NAME  选择演示场景，可多选：compliance constant_force contact search all（默认 all）");
}

int parse_args(int argc, char** argv, Opt& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            print_usage();
            return 1;
        }
        if (a == "--robot") {
            if (i + 1 >= argc) {
                std::puts("参数错误: --robot 缺少 IP");
                return 2;
            }
            o.robot = argv[++i];
        } else if (a == "--demo") {
            if (i + 1 >= argc || std::string(argv[i + 1]).rfind("--", 0) == 0) {
                std::puts("参数错误: --demo 缺少场景");
                return 2;
            }
            o.demos.clear();  // 与 argparse 一致：重复 --demo 时以最后一次为准
            while (i + 1 < argc) {
                const std::string d = argv[i + 1];
                if (d.rfind("--", 0) == 0)
                    break;
                if (!valid_demo(d)) {
                    std::printf("参数错误: 未知场景 %s\n", d.c_str());
                    return 2;
                }
                o.demos.insert(d);
                ++i;
            }
        } else {
            std::printf("参数错误: %s\n", a.c_str());
            return 2;
        }
    }
    return 0;
}

// 程序退出时自动下电并退出远程。
void power_down(CodroidClient& r) {
    try { r.StopForceCtrl(300); } catch (const std::exception&) {}
    try { r.ToAuto(); } catch (const std::exception& e) { std::printf("! ToAuto: %s\n", e.what()); }
    try { r.ToManual(); } catch (const std::exception& e) { std::printf("! ToManual: %s\n", e.what()); }
    std::this_thread::sleep_for(seconds(1));
    try { r.SwitchOff(); } catch (const std::exception& e) { std::printf("! SwitchOff: %s\n", e.what()); }
    try {
        r.Disconnect();
    } catch (const std::exception& e) {
        if (std::string(e.what()).find("10074") == std::string::npos)  // 退出远程后停 CRI 推送会被拒
            std::printf("断开连接失败: %s\n", e.what());
    }
    std::puts("✓ 已下电");
}

}  // namespace

int main(int argc, char** argv) {
    InitConsoleUtf8();

    Opt o;
    const int pr = parse_args(argc, argv, o);
    if (pr == 1)
        return 0;
    if (pr != 0)
        return 2;

    std::signal(SIGINT, on_sigint);
#ifdef SIGBREAK
    std::signal(SIGBREAK, on_sigint);
#endif

    std::printf("09 — 力控工艺包演示（导纳柔顺 + 恒力跟踪）\n机器人: %s\n", o.robot.c_str());

    CodroidClient r;
    if (!r.Connect(o.robot, 9001)) {
        std::printf("无法连接 %s\n", o.robot.c_str());
        return 1;
    }
    r.SetThrowOnCommandError(true);

    int rc = 0;
    try {
        r.EnterRemoteModeViaAuto();
        try { r.ClearSystemError(); } catch (const std::exception&) {}  // 锁存错误会让 SwitchOn 无效
        r.SwitchOn();
        sleep_s(3);

        try {
            r.StopForceCtrl(0);   // 上次会话未退出时先退出
            sleep_s(1);
        } catch (const Interrupted&) {
            throw;
        } catch (const std::exception&) {
        }

        const bool all = o.demos.count("all") != 0;
        if (all || o.demos.count("compliance"))
            demo_compliance(r);
        if (all || o.demos.count("constant_force"))
            demo_constant_force(r);
        if (all || o.demos.count("contact"))
            demo_contact(r);
        if (all || o.demos.count("search"))
            demo_search(r);
    } catch (const Interrupted&) {
        std::puts("\n已中断，正在安全退出力控...");
    } catch (const std::exception& e) {
        std::printf("运行异常: %s\n", e.what());
        rc = 1;
    }

    power_down(r);
    return rc;
}
