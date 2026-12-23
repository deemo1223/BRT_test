#pragma once

#include <filesystem>
#include <functional>
#include <string>
#include "data_types.hpp"

struct ArrayOptions {
    std::string interface_name = "can0";
    int bitrate = 1000000;
    int seconds = 5;
    bool zero = false;
    std::filesystem::path offsets_file;
};

ArrayOptions parseArrayOptions(int argc, char* argv[], bool zeroing);
LengthArray loadOffsets(const std::filesystem::path& path);
void saveOffsets(const std::filesystem::path& path, const LengthArray& offsets);
double relativeLengthMm(double measurement, double offset);

class CANInterface;
class SensorArray;
LengthArray zeroSensors(const ArrayOptions& options, SensorArray& array, CANInterface& can,
                        const std::function<bool()>& cancelled);
