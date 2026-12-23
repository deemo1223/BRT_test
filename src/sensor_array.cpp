#include "sensor_array.hpp"

#include <chrono>
#include <cstddef>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "can_interface.hpp"

namespace {

constexpr int kReadTimeoutMs = 1;
constexpr auto kReceiveWindow = std::chrono::milliseconds(25);

}  // namespace

// Keep exactly four sensors in a fixed polling order.
SensorArray::SensorArray(std::vector<BRTSensor> sensors)
    : sensors_(std::move(sensors)),
      next_sensor_index_(0) {
    if (sensors_.size() != 4) {
        throw std::runtime_error("SensorArray currently requires exactly 4 sensors.");
    }
}

// Poll one sensor per call and keep parsing any valid sensor frame that arrives.
bool SensorArray::update(CANInterface& can, const FrameHandler& on_frame) {
    fresh_.fill(false);
    const std::size_t requested_index = next_sensor_index_;
    BRTSensor& requested_sensor = sensors_[requested_index];
    next_sensor_index_ = (next_sensor_index_ + 1) % sensors_.size();

    bool request_sent = false;
    bool matched_requested_sensor = false;

    request_sent = requested_sensor.requestPosition(can);
    if (!request_sent) {
        std::cerr << "Failed to request position from sensor ID "
                  << requested_sensor.getId() << std::endl;
    }

    // Keep a short receive window open after each request.  This handles
    // delayed/out-of-order replies and sensors that may already be in automatic
    // return mode while keeping the send side to one request per update.
    const auto receive_deadline = std::chrono::steady_clock::now() + kReceiveWindow;
    while (std::chrono::steady_clock::now() < receive_deadline) {
        uint32_t can_id = 0;
        std::vector<uint8_t> data;
        if (!can.readFrame(can_id, data, kReadTimeoutMs)) {  // readFrame overwrites can_id
            continue;
        }

        if (on_frame) {
            on_frame(can_id, data);
        }
        for (std::size_t response_index = 0; response_index < sensors_.size(); ++response_index) {
            if (!sensors_[response_index].parseResponse(can_id, data)) {
                continue;
            }

            fresh_[response_index] = true;
            if (response_index == requested_index) {
                matched_requested_sensor = true;
            }
            break;
        }

        // Keep draining until the receive window expires, even after the
        // requested response arrives.  If one sensor is sending delayed or
        // automatic frames, stopping early lets stale frames build up in the
        // SocketCAN receive queue and future requests can time out behind that
        // backlog.
    }

    if (request_sent && !matched_requested_sensor) {
        std::cerr << "No valid response from sensor ID "
                  << requested_sensor.getId() << std::endl;
    }

    bool all_ok = request_sent ? matched_requested_sensor : false;
    for (const BRTSensor& sensor : sensors_) {
        all_ok = all_ok && sensor.hasValidData();
    }
    return all_ok;
}

// Collect the latest four displacement values into a fixed-size array.
LengthArray SensorArray::getLengthsMm() const {
    LengthArray lengths = {0.0, 0.0, 0.0, 0.0};
    for (std::size_t index = 0; index < sensors_.size(); ++index) {
        lengths[index] = sensors_[index].getLengthMm();
    }
    return lengths;
}

// Collect the latest four raw counts into a fixed-size array.
RawCountArray SensorArray::getRawCounts() const {
    RawCountArray counts = {0U, 0U, 0U, 0U};
    for (std::size_t index = 0; index < sensors_.size(); ++index) {
        counts[index] = sensors_[index].getRawCount();
    }
    return counts;
}

// Collect the latest four raw count deltas into a fixed-size array.
DeltaCountArray SensorArray::getDeltaCounts() const {
    DeltaCountArray deltas = {0, 0, 0, 0};
    for (std::size_t index = 0; index < sensors_.size(); ++index) {
        deltas[index] = sensors_[index].getDeltaCount();
    }
    return deltas;
}

Measurements SensorArray::measurements(bool fresh_only) const {
    Measurements result{};
    for (std::size_t i = 0; i < sensors_.size(); ++i) {
        if (fresh_only && !fresh_[i]) {
            continue;
        }
        const auto& sensor = sensors_[i];
        const double mm = sensor.unroundedLengthMm();
        if (!sensor.hasValidData()) {
            continue;
        }
        if (inSensorRange(mm)) {
            result[i] = mm;
        } else if (fresh_[i]) {
            std::cerr << "Sensor " << sensor.getId() << " out of range: raw_count="
                      << sensor.getRawCount() << " length_mm=" << mm << std::endl;
        }
    }
    return result;
}
