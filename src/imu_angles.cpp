#include "imu_angles.hpp"

#include <algorithm>
#include <array>
#include <cmath>

void ImuAngles::receive(uint32_t id, const std::vector<uint8_t>& data) {
    // IMU_Test sends the quaternion as four signed big-endian words (w,x,y,z).
    if (id != 0x021 || data.size() != 8) {
        return;
    }
    std::array<double, 4> q{};
    double norm_squared = 0;
    for (std::size_t i = 0; i < q.size(); ++i) {
        const int word = (data[2*i] << 8) | data[2*i + 1];
        q[i] = word >= 32768 ? word - 65536 : word;
        norm_squared += q[i] * q[i];
    }
    if (norm_squared == 0) {
        return;
    }
    // Normalization cancels the common fixed-point scale factor.
    const double norm = std::sqrt(norm_squared);
    for (double& component : q) {
        component /= norm;
    }
    const auto [w, x, y, z] = q;
    constexpr double degrees = 180.0 / 3.14159265358979323846;
    angles_ = Angles{
        degrees * std::atan2(2*(y*z + w*x), w*w - x*x - y*y + z*z),
        degrees * std::asin(std::clamp(2*(w*y - x*z), -1.0, 1.0)),
        degrees * std::atan2(2*(x*y + w*z), w*w + x*x - y*y - z*z)
    };
    received_ = Clock::now();
}

std::optional<Angles> ImuAngles::latest() const {
    if (Clock::now() - received_ >= std::chrono::seconds(1)) {
        return std::nullopt;
    }
    return angles_;
}
