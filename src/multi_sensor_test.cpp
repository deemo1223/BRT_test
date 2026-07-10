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
#include <utility>
#include <vector>

#include "brt_sensor.hpp"
#include "can_interface.hpp"
#include "sensor_array.hpp"

namespace {

std::atomic<bool> g_running{true};

struct CommandLineOptions {
    std::string interface_name = "can0";
    int bitrate = 500000;
};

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
           << " [--help]"
           << std::endl;
    std::exit(exit_code);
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

        throw std::invalid_argument("Unknown argument: " + argument);
    }

    return options;
}

void printStatus(const RawCountArray& counts,
                 const DeltaCountArray& deltas,
                 const LengthArray& lengths,
                 bool update_ok) {
    std::cout << std::fixed << std::setprecision(1);
    std::cout << (update_ok ? "[OK]  " : "[WARN] ");

    for (std::size_t index = 0; index < counts.size(); ++index) {
        std::cout << "sensor" << (index + 1)
                  << "{id=0x" << std::hex << (index + 1) << std::dec
                  << " raw=" << counts[index]
                  << " delta=" << deltas[index]
                  << " length_mm=" << lengths[index]
                  << "} ";
    }

    std::cout << std::endl;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const CommandLineOptions options = parseArguments(argc, argv);

        std::signal(SIGINT, handleSignal);

        CANInterface can(options.interface_name, options.bitrate);

        std::vector<BRTSensor> sensors;
        sensors.emplace_back(0x01);
        sensors.emplace_back(0x02);
        sensors.emplace_back(0x03);
        sensors.emplace_back(0x04);

        SensorArray sensor_array(std::move(sensors));

        constexpr auto loop_period = std::chrono::milliseconds(20);

        while (g_running) {
            const bool update_ok = sensor_array.update(can);
            const RawCountArray counts = sensor_array.getRawCounts();
            const DeltaCountArray deltas = sensor_array.getDeltaCounts();
            const LengthArray lengths = sensor_array.getLengthsMm();

            printStatus(counts, deltas, lengths, update_ok);
            std::this_thread::sleep_for(loop_period);
        }
    } catch (const std::exception& exception) {
        std::cerr << "Fatal error: " << exception.what() << std::endl;
        return 1;
    }

    std::cout << "Exiting." << std::endl;
    return 0;
}
