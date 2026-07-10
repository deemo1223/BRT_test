#ifndef SENSOR_ARRAY_HPP
#define SENSOR_ARRAY_HPP

#include <array>
#include <cstddef>
#include <vector>

#include "brt_sensor.hpp"
#include "data_types.hpp"

class CANInterface;

class SensorArray {
public:
    // Take ownership of the fixed four-sensor set.
    explicit SensorArray(std::vector<BRTSensor> sensors);

    // Poll one sensor and update cached values from any received sensor frames.
    bool update(CANInterface& can);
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
};

#endif
