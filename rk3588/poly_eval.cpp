// RK3588 运行端：读取 calib.json，YOLO 给 (u,v)，求机械角并发串口。
// 每帧只有 20 次乘加，微秒级。依赖：nlohmann/json（或改成烧成常量数组）。
//
// 编译示例（板机上）：
//   g++ -O2 -std=c++17 galvo_control.cpp -o galvo_control

#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <nlohmann/json.hpp>

using json = nlohmann::json;
using Coef = std::array<double, 10>;

struct CalibTable {
    int width = 0, height = 0;
    Coef a{}, b{};
};

// 二元三次基函数：1, u, v, u², uv, v², u³, u²v, uv², v³
std::array<double, 10> features(double u, double v) {
    double u2 = u * u, v2 = v * v;
    return {1.0, u, v, u2, u * v, v2,
            u2 * u, u2 * v, u * v2, v2 * v};
}

double eval_poly(const Coef& c, double u, double v) {
    auto f = features(u, v);
    double s = 0.0;
    for (int i = 0; i < 10; ++i) s += c[i] * f[i];
    return s;
}

CalibTable load_calib(const std::string& path) {
    std::ifstream f(path);
    json j;
    f >> j;
    CalibTable t;
    if (j.contains("resolution") && j["resolution"].size() == 2) {
        t.width = j["resolution"][0];
        t.height = j["resolution"][1];
    }
    for (int i = 0; i < 10; ++i) {
        t.a[i] = j["a"][i];
        t.b[i] = j["b"][i];
    }
    return t;
}

int main() {
    auto table = load_calib("calib.json");

    // === 主循环中，每帧拿到 YOLO 的虫框中心 (u,v) ===
    double u = 920.0, v = 540.0;  // 示例：换成检测结果

    if (table.width && (u > table.width || v > table.height)) {
        std::cerr << "警告：像素超出标定分辨率\n";
        return 1;
    }

    double theta_x = eval_poly(table.a, u, v);  // 机械角（度）
    double theta_y = eval_poly(table.b, u, v);
    double v_x = theta_x / 2.0;                 // 2°/V
    double v_y = theta_y / 2.0;

    // 发给 STM32G474 的协议（与下位机约定一致即可）
    // 下位机解析后经 SPI 写 DAC8562，输出 ±5V
    std::cout << "X" << (theta_x >= 0 ? "+" : "") << theta_x
              << "Y" << (theta_y >= 0 ? "+" : "") << theta_y << "\n";

    // 实际项目里这里换成 write(serial_fd, buf, len)
    return 0;
}
