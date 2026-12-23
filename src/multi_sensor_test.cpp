#include <atomic>
#include <chrono>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "brt_sensor.hpp"
#include "can_interface.hpp"
#include "calibration.hpp"
#include "sensor_array.hpp"

namespace {

std::atomic<bool> g_running{true};

void handleSignal(int signal_number) {
    if (signal_number == SIGINT) {
        g_running = false;
    }
}

void printStatus(const Measurements& lengths, const LengthArray& offsets, bool update_ok) {
    std::cout << std::fixed << std::setprecision(1);
    std::cout << (update_ok ? "[OK]  " : "[WARN] ");

    for (std::size_t index = 0; index < lengths.size(); ++index) {
        std::cout << "sensor_id=" << kSensorIds[index]
                  << " length_mm=";
        if (lengths[index]) {
            std::cout << relativeLengthMm(*lengths[index], offsets[index]);
        } else {
            std::cout << "N/A";
        }
        std::cout << " ";
    }

    std::cout << std::endl;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const auto options = parseArrayOptions(argc, argv, false);
        auto offsets = options.zero ? LengthArray{} : loadOffsets(options.offsets_file);

        std::signal(SIGINT, handleSignal);

        CANInterface can(options.interface_name, options.bitrate);

        std::vector<BRTSensor> sensors;
        for (const auto id : kSensorIds) {
            sensors.emplace_back(id);
        }

        SensorArray sensor_array(std::move(sensors));
        if (options.zero) {
            offsets = zeroSensors(options, sensor_array, can, [] { return !g_running; });
        }

        constexpr auto loop_period = std::chrono::milliseconds(20);

        while (g_running) {
            const bool update_ok = sensor_array.update(can);
            printStatus(sensor_array.measurements(), offsets, update_ok);
            std::this_thread::sleep_for(loop_period);
        }
    } catch (const std::exception& exception) {
        std::cerr << "Fatal error: " << exception.what() << std::endl;
        return 1;
    }

    std::cout << "Exiting." << std::endl;
    return 0;
}
