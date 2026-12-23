#ifndef SENSOR_ARRAY_HPP
#define SENSOR_ARRAY_HPP

#include <array>
#include <cstddef>
#include <vector>
#include <optional>
#include <functional>

#include "brt_sensor.hpp"
#include "data_types.hpp"

class CANInterface;

using Measurements = std::array<std::optional<double>, kSensorIds.size()>;

class SensorArray {
public:
    // Take ownership of the fixed four-sensor set.
    explicit SensorArray(std::vector<BRTSensor> sensors);

    // Poll one sensor and update cached values from any received sensor frames.
    using FrameHandler = std::function<void(uint32_t, const std::vector<uint8_t>&)>;
    bool update(CANInterface& can, const FrameHandler& on_frame = {});
    // Unrounded millimeters, optionally limited to the last receive window.
    Measurements measurements(bool fresh_only = false) const;
    // Return the latest displacement values for all sensors.
    LengthArray getLengthsMm() const;
    // Return the latest raw counts for all sensors.
    RawCountArray getRawCounts() const;
    // Return the latest raw count deltas for all sensors.
    DeltaCountArray getDeltaCounts() const;

private:
    // Store the managed sensors in polling order.
    std::vector<BRTSensor> sensors_;
    // Round-robin index so each update sends at most one request frame.
    std::size_t next_sensor_index_;
    std::array<bool, kSensorIds.size()> fresh_{};
};

#endif
