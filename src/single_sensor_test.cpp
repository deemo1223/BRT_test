#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "brt_sensor.hpp"
#include "can_interface.hpp"

namespace {

// Keep the test loop running until Ctrl+C requests shutdown.
std::atomic<bool> g_running{true};

// defalut options
struct CommandLineOptions {
    std::string interface_name = "can0";
    int bitrate = 500000;
    uint8_t device_id = 0x01;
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
           << " [--help]"
           << std::endl;
    std::exit(exit_code);
}

uint8_t parseDeviceId(const std::string& value) {
    const unsigned long parsed = std::stoul(value, nullptr, 0);
    if (parsed > std::numeric_limits<uint8_t>::max()) {
        throw std::out_of_range("sensor ID must fit in one byte");
    }
    return static_cast<uint8_t>(parsed);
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
        CANInterface can(options.interface_name, options.bitrate);
        BRTSensor sensor(options.device_id);

        // Use short retries to wait for the matching sensor response.
        constexpr int read_timeout_ms = 50;
        constexpr int max_attempts = 5;
        constexpr auto loop_period = std::chrono::milliseconds(20);

        while (g_running) {
            // Send one read request at the start of each polling cycle.
            if (!sensor.requestPosition(can)) {
                std::cerr << "Failed to send read command to sensor ID 0x"
                          << std::hex << static_cast<int>(sensor.getId()) << std::dec << std::endl;
                std::this_thread::sleep_for(loop_period);
                continue;
            }

            // Retry reads briefly until the matching response arrives.
            bool got_response = false;
            for (int attempt = 0; attempt < max_attempts; ++attempt) {
                uint32_t can_id = 0;
                std::vector<uint8_t> data;

                if (!can.readFrame(can_id, data, read_timeout_ms)) {
                    continue;
                }

                // Ignore unrelated frames and stop only on a valid sensor reply.
                if (sensor.parseResponse(can_id, data)) {
                    got_response = true;
                    break;
                }
            }

            // Print the decoded reading or note that this poll cycle failed.
            if (got_response) {
                std::cout << std::fixed << std::setprecision(1)
                          << "sensor=0x" << std::hex << static_cast<int>(sensor.getId()) << std::dec
                          << " raw_count=" << sensor.getRawCount()
                          << " delta_count=" << sensor.getDeltaCount()
                          << " length_mm=" << sensor.getLengthMm()
                          << std::endl;
            } else {
                std::cerr << "No valid response from sensor ID 0x"
                          << std::hex << static_cast<int>(sensor.getId()) << std::dec << std::endl;
            }

            // apply delay 
            std::this_thread::sleep_for(loop_period);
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
