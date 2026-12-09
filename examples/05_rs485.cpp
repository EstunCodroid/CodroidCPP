#include <chrono>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>

#include "Codroid/CodroidController.h"
#include "Codroid/console_utf8.hpp"

int main() {
    Codroid::InitConsoleUtf8();
    Codroid::CodroidController robot;

    const std::string robot_ip = "192.168.1.136"; // 替换为实际的机器人 IP 地址
    const int robot_port = 9001;

    if (!robot.connect(robot_ip, robot_port)) {
        std::cerr << "Failed to connect to robot." << std::endl;
        return -1;
    }

    // 1. 初始化末端 RS485：115200 波特率、1 停止位、无校验
    auto initResp = robot.RS485init(115200, Codroid::RS485StopBits::One, Codroid::RS485Parity::None);
    if (!initResp.error_msg.empty()) {
        std::cerr << "RS485 init failed: " << initResp.error_msg << std::endl;
        robot.disconnect();
        return -1;
    }

    // 2. 清空接收缓存
    robot.RS485flush();

    // 3. 发送 Modbus RTU 读保持寄存器请求
    //    从站地址 0x01，功能码 0x03，起始地址 0x0000，读取 1 个寄存器
    const std::vector<uint8_t> request = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01, 0x84, 0x0A};
    auto writeResp = robot.RS485write(request);
    if (!writeResp.error_msg.empty()) {
        std::cerr << "RS485 write failed: " << writeResp.error_msg << std::endl;
        robot.disconnect();
        return -1;
    }

    // 等待从站回复
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // 4. 读取 7 字节：db 为字节值数组，空数组表示读取失败
    auto readResp = robot.RS485read(7);
    if (!readResp.error_msg.empty()) {
        std::cerr << "RS485 read failed: " << readResp.error_msg << std::endl;
    } else if (!readResp.db.is_array() || readResp.db.empty()) {
        std::cerr << "RS485 read returned no data." << std::endl;
    } else {
        std::cout << "RS485 received " << readResp.db.size() << " bytes:";
        for (const auto& byte : readResp.db) {
            std::cout << " 0x" << std::hex << std::uppercase << std::setw(2) << std::setfill('0')
                      << (byte.get<unsigned int>() & 0xFFu);
        }
        std::cout << std::dec << std::endl;
    }

    robot.disconnect();
    return 0;
}
