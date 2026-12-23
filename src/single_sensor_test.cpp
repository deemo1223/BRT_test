#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "brt_sensor.hpp"
#include "can_interface.hpp"

namespace {

// Keep the test loop running until Ctrl+C requests shutdown.
std::atomic<bool> g_running{true};

// Default options
struct CommandLineOptions {
    std::string interface_name = "can0";
    int bitrate = 1000000;
    uint32_t device_id = kSensorIds.front();
};

// Flip the loop flag when SIGINT is received.
void handleSignal(int signal_number) {
    if (signal_number == SIGINT) {
        g_running = false;
    }
}

[[noreturn]] void printUsageAndExit(const char* program_name, int exit_code) {
    std::ostream& stream = (exit_code == 0) ? std::cout : std::cerr;
    stream << "Usage: " << program_name
           << " [--can <interface> | --can0 | --can1 ...]"
           << " [--bitrate <bps>]"
           << " [--sensor-id <id> | --sensorID<id>]"
           << " [--help]\nIDs are decimal or 0x-prefixed hex. Use 129, 130, 131 or 132 (0x81 through 0x84)."
           << std::endl;
    std::exit(exit_code);
}

uint32_t parseDeviceId(const std::string& value) {
    std::size_t end = 0;
    const bool hex = value.rfind("0x", 0) == 0 || value.rfind("0X", 0) == 0;
    const unsigned long parsed = std::stoul(value, &end, hex ? 16 : 10);
    if (end != value.size() || parsed > 0xff) {
        throw std::out_of_range("BRT node ID must fit in one byte (0..255)");
    }
    return static_cast<uint32_t>(parsed);
}

CommandLineOptions parseArguments(int argc, char* argv[]) {
    CommandLineOptions options;

    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];

        if (argument == "--help" || argument == "-h") {
            printUsageAndExit(argv[0], 0);
        }

        if (argument == "--can") {
            if (index + 1 >= argc) {
                throw std::invalid_argument("--can requires an interface name");
            }
            options.interface_name = argv[++index];
            continue;
        }

        if (argument.rfind("--can", 0) == 0 && argument.size() > 5) {
            options.interface_name = argument.substr(2);
            continue;
        }

        if (argument == "--bitrate") {
            if (index + 1 >= argc) {
                throw std::invalid_argument("--bitrate requires a numeric value");
            }
            options.bitrate = std::stoi(argv[++index], nullptr, 0);
            continue;
        }

        if (argument == "--sensor-id" || argument == "--sensorID") {
            if (index + 1 >= argc) {
                throw std::invalid_argument(argument + " requires a sensor ID value");
            }
            options.device_id = parseDeviceId(argv[++index]);
            continue;
        }

        if (argument.rfind("--sensorID", 0) == 0 && argument.size() > 10) {
            options.device_id = parseDeviceId(argument.substr(10));
            continue;
        }

        throw std::invalid_argument("Unknown argument: " + argument);
    }

    return options;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const CommandLineOptions options = parseArguments(argc, argv);

        // Register Ctrl+C handling before starting the polling loop.
        std::signal(SIGINT, handleSignal);

        // Create the CAN interface and one sensor instance for direct testing.
        BRTSensor sensor(options.device_id);
        CANInterface can(options.interface_name, options.bitrate, sensor.getId());
        std::cout << "Polling CAN ID " << sensor.getId() << " (0x" << std::hex
                  << sensor.getId() << std::dec << ")" << std::endl;

        using Clock = std::chrono::steady_clock;
        using Milliseconds = std::chrono::milliseconds;
        constexpr Milliseconds response_timeout{250};
        constexpr Milliseconds loop_period{20};

        while (g_running) {
            // Send one read request at the start of each polling cycle.
            if (!sensor.requestPosition(can)) {
                std::cerr << "Failed to send read command to sensor ID "
                          << sensor.getId() << std::endl;
                std::this_thread::sleep_for(loop_period);
                continue;
            }

            // Keep the newest sample in each polling period. If no sample has
            // arrived yet, allow the full response timeout regardless of frame count.
            const auto start = Clock::now();
            auto deadline = start + response_timeout;
            bool got_response = false;
            unsigned rejected = 0;
            uint32_t can_id = 0;
            std::vector<uint8_t> data;
            while (g_running) {
                const auto remaining = std::chrono::ceil<Milliseconds>(deadline - Clock::now());
                if (remaining.count() <= 0) {
                    break;
                }
                if (!can.readFrame(can_id, data, static_cast<int>(remaining.count()))) {
                    break;
                }
                if (sensor.parseResponse(can_id, data)) {
                    got_response = true;
                    deadline = start + loop_period;
                } else {
                    ++rejected;
                }
            }

            // Print the decoded reading or note that this poll cycle failed.
            if (got_response) {
                std::cout << std::fixed << std::setprecision(1)
                          << "sensor=" << sensor.getId()
                          << " raw_count=" << sensor.getRawCount()
                          << " delta_count=" << sensor.getDeltaCount()
                          << " length_mm=" << sensor.getLengthMm()
                          << std::endl;
            } else if (g_running) {
                std::cerr << "No valid response from sensor ID "
                          << sensor.getId()
                          << " (" << rejected << " rejected frames on this ID)" << std::endl;
            }
            std::this_thread::sleep_until(start + loop_period);
        }
    } catch (const std::exception& exception) {
        // Surface startup or runtime failures with a single fatal message.
        std::cerr << "Fatal error: " << exception.what() << std::endl;
        return 1;
    }

    // Report normal shutdown after Ctrl+C.
    std::cout << "Exiting." << std::endl;
    return 0;
}
