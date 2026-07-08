#ifndef BRT_SENSOR_HPP
#define BRT_SENSOR_HPP

#include <cstdint>
#include <vector>

class CANInterface;

class BRTSensor {
public:
    // Construct one sensor using built-in protocol and geometry constants.
    explicit BRTSensor(uint8_t device_id);

    // Send the BRT position read command for this device ID.
    bool requestPosition(CANInterface& can);
    // Validate a reply frame and update the cached measurement.
    bool parseResponse(uint32_t can_id, const std::vector<uint8_t>& data);
    // Return the latest displacement in millimeters.
    double getLengthMm() const;
    // Return the latest raw encoder count.
    uint32_t getRawCount() const;
    // Return the latest count difference from the fixed reference count.
    int64_t getDeltaCount() const;
    // Return the configured CAN device ID.
    uint8_t getId() const;
    // Report whether at least one valid reply has been parsed.
    bool hasValidData() const;

private:
    // Keep the sensor identity and most recent measurement state.
    uint8_t device_id_;
    uint32_t raw_count_;
    int64_t delta_count_;
    double length_mm_;
    bool has_valid_data_;
};

#endif
