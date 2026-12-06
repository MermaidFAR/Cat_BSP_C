#include "alg_filter_vqf.h"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

struct Sample {
    Struct_Vec3_f32 accel, gyro;
};

static bool parse_sample(const std::string &line, Sample &sample)
{
    std::istringstream in(line);
    for (int i = 0; i < 6; ++i) {
        char comma;
        if (i && (!(in >> comma) || comma != ',')) return false;
        float &v = (i < 3 ? sample.accel : sample.gyro).Data[i % 3];
        if (!(in >> v) || !std::isfinite(v)) return false;
    }
    return (in >> std::ws).eof();
}

static void update(Struct_Filter_VQF &filter, const Sample &sample, size_t frame)
{
    Filter_VQF_Update_Gyro(&filter, sample.gyro);
    if (frame % 8 == 0) Filter_VQF_Update_Accel(&filter, sample.accel);
}

int main()
{
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::vector<Sample> frames;
    std::string line;
    while (std::getline(std::cin, line)) {
        Sample sample;
        if (!parse_sample(line, sample)) {
            std::cerr << "Invalid CSV at frame " << frames.size() + 1 << '\n';
            return 2;
        }
        frames.push_back(sample);
    }
    if (!std::cin.eof() || frames.empty()) return 2;
    Struct_Filter_VQF filter;
    Filter_VQF_Init(&filter, nullptr, 0.0005f, 0.004f);
    if (!Filter_VQF_Get_Initialized_Flag(&filter)) return 1;

    // Time the complete multi-rate update schedule without CSV or clock calls per frame.
    const auto start = std::chrono::steady_clock::now();
    for (size_t i = 0; i < frames.size(); ++i) update(filter, frames[i], i + 1);
    const double us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - start).count();
    std::cerr << "mean_step_us=" << std::setprecision(12) << us / frames.size() << '\n';

    Filter_VQF_Reset(&filter);
    std::cout << "qw,qx,qy,qz,bx,by,bz,rest\n" << std::setprecision(std::numeric_limits<float>::max_digits10);
    for (size_t i = 0; i < frames.size(); ++i) {
        update(filter, frames[i], i + 1);
        const auto q = Filter_VQF_Get_Quaternion_6D(&filter);
        const auto b = Filter_VQF_Get_Bias_Estimate(&filter);
        for (const float component : q.Data) std::cout << component << ',';
        for (const float component : b.Data) std::cout << component << ',';
        std::cout << Filter_VQF_Get_Rest_Detected(&filter) << '\n';
    }
    return std::cout ? 0 : 2;
}
