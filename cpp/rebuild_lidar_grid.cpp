#include "lidar_ground.hpp"

#include <opencv2/imgcodecs.hpp>
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/global_map/OccupancyGrid.h>
#include <rtabmap/core/util3d_mapping.h>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {

void saveGrid(const rtabmap::OccupancyGrid& grid, const std::filesystem::path& output,
              const rtabmap::ParametersMap& parameters) {
    float x, y;
    const auto map = grid.getMap(x, y);
    if (map.empty()) throw std::runtime_error("No occupancy grid was assembled");
    std::filesystem::create_directories(output);
    if (!cv::imwrite((output / "occupancy.pgm").string(), rtabmap::util3d::convertMap2Image8U(map, true))) {
        throw std::runtime_error("Cannot write occupancy.pgm");
    }
    float occupancyThreshold = rtabmap::Parameters::defaultGridGlobalOccupancyThr();
    rtabmap::Parameters::parse(parameters, rtabmap::Parameters::kGridGlobalOccupancyThr(), occupancyThreshold);
    std::ofstream yaml(output / "occupancy.yaml");
    yaml << std::setprecision(9) << "image: occupancy.pgm\n"
         << "resolution: " << grid.getCellSize() << "\norigin: [" << x << ", " << y << ", 0.0]\n"
         << "negate: 0\noccupied_thresh: " << occupancyThreshold << "\nfree_thresh: 0.196\n";
    yaml.close();
    if (!yaml) throw std::runtime_error("Cannot write occupancy.yaml");
}

void rebuild(const std::filesystem::path& input, const std::filesystem::path& output, bool useNormals) {
    std::unique_ptr<rtabmap::DBDriver> database(rtabmap::DBDriver::create());
    if (!database->openConnection(input.string(), false, true)) {
        throw std::runtime_error("Cannot open RTAB-Map database");
    }
    const auto poses = database->loadOptimizedPoses();
    if (poses.empty()) throw std::runtime_error("The database has no optimized poses");
    auto parameters = database->getLastParameters();
    parameters["Grid/Sensor"] = "0";
    if (useNormals) {
        configureLidarGround(parameters);
    } else {
        parameters["Grid/NormalsSegmentation"] = "false";
        parameters["Grid/MinGroundHeight"] = "-0.30";
        parameters["Grid/MaxGroundHeight"] = "0.30";
    }
    rtabmap::LocalGridMaker local(parameters);
    rtabmap::LocalGridCache cache;
    rtabmap::OccupancyGrid grid(&cache, parameters);
    std::map<int, rtabmap::Transform> assembled;
    for (const auto& [id, pose] : poses) {
        if (id <= 0) continue;
        rtabmap::SensorData data;
        database->getNodeData(id, data, false, true, false, false);
        data.uncompressData();
        if (data.laserScanRaw().isEmpty()) {
            throw std::runtime_error("Missing scan for grid node " + std::to_string(id));
        }
        rtabmap::Transform odometryPose, groundTruth;
        int mapId, weight;
        std::string label;
        double stamp;
        std::vector<float> velocity;
        rtabmap::GPS gps;
        rtabmap::EnvSensors sensors;
        if (!database->getNodeInfo(id, odometryPose, mapId, weight, label, stamp, groundTruth, velocity, gps, sensors)
            || odometryPose.isNull()) {
            throw std::runtime_error("Missing odometry for grid node " + std::to_string(id));
        }
        rtabmap::Signature node(data);
        node.setPose(odometryPose);
        cv::Mat ground, obstacle, empty;
        cv::Point3f viewpoint;
        local.createLocalMap(node, ground, obstacle, empty, viewpoint);
        cache.add(id, ground, obstacle, empty, grid.getCellSize(), viewpoint);
        assembled.emplace(id, pose);
        if (!grid.update(assembled)) throw std::runtime_error("Cannot assemble grid node " + std::to_string(id));
        cache.clear();
    }
    saveGrid(grid, output, parameters);
    std::cout << "Assembled " << assembled.size() << " scans at saved graph poses\n";
}
}

int main(int argc, char** argv) {
    if ((argc != 3 && argc != 4) || (argc == 4 && std::string(argv[3]) != "--fixed-height")) {
        std::cerr << "Usage: rebuild_lidar_grid MAP.db OUTPUT_DIR [--fixed-height]\n";
        return 2;
    }
    try {
        rebuild(argv[1], argv[2], argc == 3);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
