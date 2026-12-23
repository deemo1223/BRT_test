#include "calibration.hpp"
#include "can_interface.hpp"
#include "imu_angles.hpp"
#include "sensor_array.hpp"

#include <csignal>
#include <iomanip>
#include <iostream>
#include <utility>

namespace {
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

void display(const std::optional<Angles>& angles, const Measurements& lengths,
             const LengthArray& offsets) {
    std::cout << std::fixed << std::setprecision(4);
    if (angles) {
        std::cout << "roll_deg=" << angles->roll << " pitch_deg=" << angles->pitch
                  << " yaw_deg=" << angles->yaw;
    } else {
        std::cout << "IMU=N/A (waiting for 0x021)";
    }
    std::cout << "  lengths_mm" << std::setprecision(1);
    for (std::size_t i = 0; i < lengths.size(); ++i) {
        std::cout << "  " << kSensorIds[i] << "=";
        if (lengths[i]) {
            std::cout << relativeLengthMm(*lengths[i], offsets[i]);
        } else {
            std::cout << "N/A";
        }
    }
    std::cout << std::endl;
}
}

int main(int argc, char* argv[]) {
    try {
        const auto options = parseArrayOptions(argc, argv, false);
        auto offsets = options.zero ? LengthArray{} : loadOffsets(options.offsets_file);
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        CANInterface can(options.interface_name, options.bitrate);
        std::vector<BRTSensor> sensors;
        for (auto id : kSensorIds) {
            sensors.emplace_back(id);
        }
        SensorArray array(std::move(sensors));
        if (options.zero) {
            offsets = zeroSensors(options, array, can, [] { return stopped != 0; });
        }
        ImuAngles imu;
        const SensorArray::FrameHandler receive = [&imu](uint32_t id, const auto& data) {
            imu.receive(id, data);
        };

        // Four 25 ms receive windows keep the shared bus drained between requests.
        while (!stopped) {
            Measurements lengths{};
            for (std::size_t poll = 0; poll < kSensorIds.size() && !stopped; ++poll) {
                array.update(can, receive);
                const auto fresh = array.measurements(true);
                for (std::size_t i = 0; i < lengths.size(); ++i) {
                    if (fresh[i]) {
                        lengths[i] = fresh[i];
                    }
                }
            }
            if (!stopped) {
                display(imu.latest(), lengths, offsets);
            }
        }
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << std::endl;
        return 1;
    }
}
