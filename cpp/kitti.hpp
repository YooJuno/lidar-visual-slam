#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace kitti {
namespace fs = std::filesystem;

struct Calibration {
    cv::Matx34d left, right, opticalFromLidar;
};

inline Calibration readCalibration(const fs::path& path) {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("Cannot open " + path.string());
    Calibration calibration;
    bool left = false, right = false, lidar = false;
    for (std::string line; std::getline(stream, line);) {
        std::istringstream row(line);
        std::string key;
        row >> key;
        cv::Matx34d* matrix = nullptr;
        if (key == "P0:") {
            matrix = &calibration.left;
            left = true;
        } else if (key == "P1:") {
            matrix = &calibration.right;
            right = true;
        } else if (key == "Tr:") {
            matrix = &calibration.opticalFromLidar;
            lidar = true;
        }
        if (matrix == nullptr) continue;
        for (double& value : matrix->val) {
            if (!(row >> value) || !std::isfinite(value)) {
                throw std::runtime_error("Invalid KITTI calibration " + key);
            }
        }
    }
    if (!left || !right || !lidar) throw std::runtime_error("Expected KITTI P0, P1 and Tr calibration");
    return calibration;
}

inline std::string frameName(unsigned index, const char* extension) {
    std::ostringstream name;
    name << std::setfill('0') << std::setw(6) << index << extension;
    return name.str();
}

struct Point {
    float x, y, z, intensity;
};

inline std::vector<Point> readScan(const fs::path& path) {
    static_assert(sizeof(Point) == 16);
    const auto size = fs::file_size(path);
    if (size == 0 || size % sizeof(Point) || size > 16'000'000) {
        throw std::runtime_error("Invalid KITTI scan size: " + path.string());
    }
    std::vector<Point> points(size / sizeof(Point));
    std::ifstream stream(path, std::ios::binary);
    stream.read(reinterpret_cast<char*>(points.data()), static_cast<std::streamsize>(size));
    if (!stream) throw std::runtime_error("Cannot read scan: " + path.string());
    return points;
}
}
