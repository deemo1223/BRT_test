#include "calibration.hpp"
#include "brt_sensor.hpp"

#include "sensor_array.hpp"
#include <chrono>
#include <iomanip>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <unistd.h>
#include <json-c/json.h>

[[noreturn]] void printUsageAndExit(const char* program_name, bool zeroing) {
    auto& stream = std::cout;
    stream << "Usage: " << program_name
           << " [--can <interface> | --can0 | --can1 ...]"
           << " [--bitrate <bps>]"
           << " [--offsets <file.json>]"
           << (zeroing ? "" : " [--zero]")
           << " [--seconds <duration, default 5>]"
           << " [--help]"
           << std::endl;
    std::exit(0);
}

ArrayOptions parseArrayOptions(int argc, char* argv[], bool zeroing) {
    ArrayOptions options;
    options.zero = zeroing;
    bool has_seconds = false;
    options.offsets_file = std::filesystem::read_symlink("/proc/self/exe").parent_path()
                         / "sensor_offsets.json";

    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];

        if (argument == "--help" || argument == "-h") {
            printUsageAndExit(argv[0], zeroing);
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

        if (argument == "--offsets" && index + 1 < argc) {
            options.offsets_file = argv[++index];
            continue;
        }
        if (argument == "--zero") {
            options.zero = true;
            continue;
        }
        if (argument == "--seconds" && index + 1 < argc) {
            has_seconds = true;
            std::size_t end = 0;
            const std::string value = argv[++index];
            options.seconds = std::stoi(value, &end);
            if (end != value.size() || options.seconds <= 0) {
                throw std::invalid_argument("--seconds requires a positive integer");
            }
            continue;
        }

        throw std::invalid_argument("Unknown or incomplete argument: " + argument);
    }

    if (has_seconds && !options.zero) {
        throw std::invalid_argument("--seconds requires --zero");
    }
    return options;
}

using Json = std::unique_ptr<json_object, decltype(&json_object_put)>;

LengthArray loadOffsets(const std::filesystem::path& path) {
    LengthArray offsets{};
    if (!std::filesystem::exists(path)) {
        std::cerr << "Warning: " << path << " missing. Showing uncalibrated lengths. "
                  << "Run zero_sensors to calibrate.\n";
        return offsets;
    }

    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("Cannot read " + path.string());
    }
    const std::string text{std::istreambuf_iterator<char>(input), {}};
    std::unique_ptr<json_tokener, decltype(&json_tokener_free)> parser(
        json_tokener_new(), json_tokener_free);
    json_tokener_set_flags(parser.get(), JSON_TOKENER_STRICT);
    Json root(json_tokener_parse_ex(parser.get(), text.c_str(), -1), json_object_put);
    auto* values = json_object_object_get(root.get(), "offsets_mm");
    if (!json_object_is_type(values, json_type_object)) {
        throw std::runtime_error("Invalid offsets_mm in " + path.string());
    }
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        const auto id = std::to_string(kSensorIds[i]);
        auto* number = json_object_object_get(values, id.c_str());
        if ((!json_object_is_type(number, json_type_double) &&
             !json_object_is_type(number, json_type_int)) ||
            !inSensorRange(json_object_get_double(number))) {
            throw std::runtime_error("Invalid or missing offset for sensor " + id);
        }
        offsets[i] = json_object_get_double(number);
    }
    std::cout << "Loaded offsets from " << path << " (mm)";
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        std::cout << " " << kSensorIds[i] << "=" << offsets[i];
    }
    std::cout << std::endl;
    return offsets;
}

void saveOffsets(const std::filesystem::path& path, const LengthArray& offsets) {
    Json root(json_object_new_object(), json_object_put);
    auto* values = json_object_new_object();
    json_object_object_add(root.get(), "offsets_mm", values);
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        json_object_object_add(values, std::to_string(kSensorIds[i]).c_str(),
                               json_object_new_double(offsets[i]));
    }

    // Replace the previous calibration only after the complete JSON is on disk.
    std::string temp = path.string() + ".XXXXXX";
    const int fd = mkstemp(temp.data());
    if (fd < 0) {
        throw std::runtime_error("Cannot create temporary file for " + path.string());
    }
    const bool written = json_object_to_fd(fd, root.get(), JSON_C_TO_STRING_PRETTY) == 0
                      && fsync(fd) == 0;
    if (close(fd) != 0 || !written || rename(temp.c_str(), path.c_str()) != 0) {
        unlink(temp.c_str());
        throw std::runtime_error("Could not save " + path.string());
    }
}

double relativeLengthMm(double measurement, double offset) {
    const double relative = measurement - offset;
    return std::abs(relative) < 0.05 ? 0.0 : relative;
}

LengthArray zeroSensors(const ArrayOptions& options, SensorArray& array, CANInterface& can,
                        const std::function<bool()>& cancelled) {
    LengthArray sums{};
    std::array<std::size_t, kSensorIds.size()> counts{};
    std::cout << "Hold all four sensors still for " << options.seconds << " seconds."
              << std::endl;
    using Clock = std::chrono::steady_clock;
    const auto end = Clock::now() + std::chrono::seconds(options.seconds);
    while (!cancelled() && Clock::now() < end) {
        array.update(can);
        const auto samples = array.measurements(true);
        for (std::size_t i = 0; i < samples.size(); ++i) {
            if (samples[i]) {
                sums[i] += *samples[i];
                ++counts[i];
            }
        }
    }
    if (cancelled()) {
        throw std::runtime_error("Zeroing cancelled. Offsets unchanged.");
    }

    LengthArray offsets{};
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        if (counts[i] < 2) {
            throw std::runtime_error("Too few valid readings for sensor " +
                                     std::to_string(kSensorIds[i]) + ". Offsets unchanged.");
        }
        offsets[i] = sums[i] / counts[i];
        std::cout << "sensor_id=" << kSensorIds[i] << " samples=" << counts[i]
                  << " offset_mm=" << std::fixed << std::setprecision(3) << offsets[i] << '\n';
    }
    saveOffsets(options.offsets_file, offsets);
    std::cout << "Saved offsets to " << options.offsets_file << std::endl;
    return offsets;
}
