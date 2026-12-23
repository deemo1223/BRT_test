#include "brt_sensor.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include "can_interface.hpp"

namespace {

constexpr double kSensorResolution = 4096.0;
constexpr double kWheelCircumferenceMm = 60.0;
constexpr uint32_t kDefaultMinCount = 20480;

}  // namespace

BRTSensor::BRTSensor(uint32_t device_id)
    : device_id_(device_id),
      raw_count_(0),
      delta_count_(0),
      length_mm_(0.0),
      has_valid_data_(false) {
    if (device_id > 0xff) {
        throw std::invalid_argument("BRT node ID must fit in one byte (0..255)");
    }
}

// Send the fixed BRT position query command for this sensor.
bool BRTSensor::requestPosition(CANInterface& can) {
    const std::vector<uint8_t> command = {0x04, static_cast<uint8_t>(device_id_), 0x01, 0x00};
    return can.sendFrame(device_id_, command);
}

// Accept only matching BRT reply frames and decode the little-endian count.
bool BRTSensor::parseResponse(uint32_t can_id, const std::vector<uint8_t>& data) {
    // Ignore frames that do not match this sensor and command format.
    if (can_id != device_id_ || data.size() < 7) {
        return false;
    }

    if (data[0] != 0x07 || data[1] != device_id_ || data[2] != 0x01) {
        return false;
    }

    // Reassemble the 32-bit encoder count from the reply payload.
    raw_count_ = static_cast<uint32_t>(data[3]) |
                 (static_cast<uint32_t>(data[4]) << 8U) |
                 (static_cast<uint32_t>(data[5]) << 16U) |
                 (static_cast<uint32_t>(data[6]) << 24U);

    // Convert counts relative to the fixed minimum reference into rounded millimeters.
    delta_count_ = static_cast<int64_t>(raw_count_) - static_cast<int64_t>(kDefaultMinCount);
    const double length = unroundedLengthMm();

    length_mm_ = std::round(length * 10.0) / 10.0;
    // remove error length data
    length_mm_ = (length_mm_ >= 400.0 || length_mm_ < 0.0) ? 0.0 : length_mm_;
    
    has_valid_data_ = true;
    return true;
}

// Return the latest computed displacement value.
double BRTSensor::getLengthMm() const {
    return length_mm_;
}

// Return the latest raw encoder count without further processing.
uint32_t BRTSensor::getRawCount() const {
    return raw_count_;
}

int64_t BRTSensor::getDeltaCount() const {
    return delta_count_;
}

// Return the configured CAN device ID for this sensor.
uint32_t BRTSensor::getId() const {
    return device_id_;
}

// Report whether at least one valid measurement is available.
bool BRTSensor::hasValidData() const {
    return has_valid_data_;
}

double BRTSensor::unroundedLengthMm() const {
    return static_cast<double>(delta_count_) * kWheelCircumferenceMm / kSensorResolution;
}
