#ifndef BRT_SENSOR_HPP
#define BRT_SENSOR_HPP

#include <array>
#include <cstdint>
#include <vector>

class CANInterface;

// Each BRT node uses the same ID for CAN arbitration and the payload address.
inline constexpr std::array<uint32_t, 4> kSensorIds{129, 130, 131, 132};

// The nominal count reference is not a hard mechanical stop.
inline bool inSensorRange(double mm) {
    return mm > -400.0 && mm < 400.0;
}

class BRTSensor {
public:
    // Construct one sensor using built-in protocol and geometry constants.
    explicit BRTSensor(uint32_t device_id);

    // Send the BRT position read command for this device ID.
    bool requestPosition(CANInterface& can);
    // Validate a reply frame and update the cached measurement.
    bool parseResponse(uint32_t can_id, const std::vector<uint8_t>& data);
    // Return the latest displacement in millimeters.
    double getLengthMm() const;
    double unroundedLengthMm() const;
    // Return the latest raw encoder count.
    uint32_t getRawCount() const;
    // Return the latest count difference from the fixed reference count.
    int64_t getDeltaCount() const;
    // Return the configured CAN device ID.
    uint32_t getId() const;
    // Report whether at least one valid reply has been parsed.
    bool hasValidData() const;

private:
    // Keep the sensor identity and most recent measurement state.
    uint32_t device_id_;
    uint32_t raw_count_;
    int64_t delta_count_;
    double length_mm_;
    bool has_valid_data_;
};

#endif
