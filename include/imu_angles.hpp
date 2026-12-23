#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

struct Angles {
    double roll, pitch, yaw;  // Degrees
};

class ImuAngles {
public:
    using Clock = std::chrono::steady_clock;
    void receive(uint32_t id, const std::vector<uint8_t>& data);
    std::optional<Angles> latest() const;

private:
    std::optional<Angles> angles_;
    Clock::time_point received_{};
};
