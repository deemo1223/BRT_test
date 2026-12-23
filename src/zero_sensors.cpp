#include "calibration.hpp"
#include "can_interface.hpp"
#include "sensor_array.hpp"

#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <utility>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void cancel(int) { interrupted = 1; }
}

int main(int argc, char* argv[]) {
    try {
        const auto options = parseArrayOptions(argc, argv, true);
        std::signal(SIGINT, cancel);
        std::signal(SIGTERM, cancel);
        std::vector<BRTSensor> sensors;
        for (auto id : kSensorIds) {
            sensors.emplace_back(id);
        }
        SensorArray array(std::move(sensors));
        CANInterface can(options.interface_name, options.bitrate);
        LengthArray sums{};
        std::array<std::size_t, kSensorIds.size()> counts{};
        std::cout << "Hold all four sensors still for " << options.seconds << " seconds."
                  << std::endl;
        using Clock = std::chrono::steady_clock;
        const auto end = Clock::now() + std::chrono::seconds(options.seconds);
        while (!interrupted && Clock::now() < end) {
            array.update(can);
            const auto samples = array.measurements(true);
            for (std::size_t i = 0; i < samples.size(); ++i) {
                if (samples[i]) {
                    sums[i] += *samples[i];
                    ++counts[i];
                }
            }
        }
        if (interrupted) {
            std::cerr << "Zeroing cancelled. Offsets unchanged.\n";
            return 1;
        }

        LengthArray offsets{};
        for (std::size_t i = 0; i < offsets.size(); ++i) {
            if (counts[i] < 2) {
                std::cerr << "Too few valid readings for sensor " << kSensorIds[i]
                          << ". Offsets unchanged.\n";
                return 1;
            }
            offsets[i] = sums[i] / counts[i];
            std::cout << "sensor_id=" << kSensorIds[i] << " samples=" << counts[i]
                      << " offset_mm=" << std::fixed << std::setprecision(3) << offsets[i] << '\n';
        }
        saveOffsets(options.offsets_file, offsets);
        std::cout << "Saved offsets to " << options.offsets_file << std::endl;
    } catch (const std::exception& error) {
        std::cerr << "Zeroing failed: " << error.what() << std::endl;
        return 1;
    }
}
