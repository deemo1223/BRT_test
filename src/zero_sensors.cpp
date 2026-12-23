#include "calibration.hpp"
#include "can_interface.hpp"
#include "sensor_array.hpp"

#include <csignal>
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
        zeroSensors(options, array, can, [] { return interrupted != 0; });
    } catch (const std::exception& error) {
        std::cerr << "Zeroing failed: " << error.what() << std::endl;
        return 1;
    }
}
