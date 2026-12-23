#pragma once

#include <filesystem>
#include <string>
#include "data_types.hpp"

struct ArrayOptions {
    std::string interface_name = "can0";
    int bitrate = 1000000;
    int seconds = 5;
    std::filesystem::path offsets_file;
};

ArrayOptions parseArrayOptions(int argc, char* argv[], bool zeroing);
LengthArray loadOffsets(const std::filesystem::path& path);
void saveOffsets(const std::filesystem::path& path, const LengthArray& offsets);
