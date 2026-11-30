#include "kitti.hpp"
#include "lidar_ground.hpp"

#include <opencv2/imgcodecs.hpp>
#include <rtabmap/core/LaserScan.h>
#include <rtabmap/core/Link.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/OdometryInfo.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/StereoCameraModel.h>
#include <rtabmap/utilite/ULogger.h>

#include <chrono>
#include <iostream>
#include <map>
#include <memory>

namespace {

constexpr int keyframeStep = 5;
constexpr int scanStep = 3;
constexpr float maximumScanRange = 60;
constexpr double approximateCameraHeight = 1.65;

std::vector<double> readTimestamps(const kitti::fs::path& path) {
    std::ifstream stream(path);
    std::vector<double> stamps;
    for (double stamp; stream >> stamp;) {
        if (!std::isfinite(stamp) || (!stamps.empty() && stamp <= stamps.back())) {
            throw std::runtime_error("KITTI timestamps must be finite and increasing");
        }
        stamps.push_back(stamp);
    }
    if (!stream.eof() || stamps.empty()) throw std::runtime_error("Cannot read KITTI timestamps");
    return stamps;
}

rtabmap::Transform transform(const cv::Matx34d& matrix) {
    return rtabmap::Transform(matrix(0,0), matrix(0,1), matrix(0,2), matrix(0,3),
                              matrix(1,0), matrix(1,1), matrix(1,2), matrix(1,3),
                              matrix(2,0), matrix(2,1), matrix(2,2), matrix(2,3));
}

rtabmap::LaserScan loadScan(const kitti::fs::path& file, const rtabmap::Transform& baseFromLidar) {
    const auto points = kitti::readScan(file);
    cv::Mat_<cv::Vec4f> scan(1, static_cast<int>((points.size() + scanStep - 1) / scanStep));
    int used = 0;
    for (std::size_t i = 0; i < points.size(); i += scanStep) {
        const auto& pt = points[i];
        const float rangeSquared = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
        if (!std::isfinite(rangeSquared) || rangeSquared < 1.0f ||
            rangeSquared > maximumScanRange * maximumScanRange || !std::isfinite(pt.intensity)) continue;
        scan(0, used++) = cv::Vec4f(pt.x, pt.y, pt.z, pt.intensity);
    }
    if (used == 0) throw std::runtime_error("No usable point in " + file.string());
    return rtabmap::LaserScan(scan.colRange(0, used), used, maximumScanRange,
                             rtabmap::LaserScan::kXYZI, baseFromLidar);
}

std::ofstream csvFile(const kitti::fs::path& path, const char* header) {
    std::ofstream stream(path);
    if (!stream) throw std::runtime_error("Cannot write " + path.string());
    stream << header << '\n' << std::fixed << std::setprecision(9);
    return stream;
}

void writePosition(std::ostream& csv, unsigned frame, double stamp, const rtabmap::Transform& pose) {
    csv << frame << ',' << stamp << ',' << pose.x() << ',' << pose.y() << ',' << pose.z() << '\n';
}

enum class MappingMode { Stereo, LidarGrid, Fusion };

rtabmap::ParametersMap mappingParameters(MappingMode mode) {
    rtabmap::ParametersMap parameters{
        {"Mem/GenerateIds", "false"},
        {"Mem/UseOdomFeatures", "false"},
        {"Mem/STMSize", "30"},
        {"RGBD/LinearUpdate", "0"},
        {"RGBD/AngularUpdate", "0"},
        {"RGBD/ProximityBySpace", "false"},
        {"RGBD/NeighborLinkRefining", "false"},
        {"RGBD/CreateOccupancyGrid", "true"},
        {"Reg/Strategy", mode == MappingMode::Fusion ? "2" : "0"},
        {"Icp/VoxelSize", "0.40"},
        {"Icp/MaxCorrespondenceDistance", "2.00"},
        {"Icp/CorrespondenceRatio", "0.20"},
        {"Icp/Iterations", "40"},
        {"Grid/Sensor", mode == MappingMode::Stereo ? "1" : "0"},
        {"Grid/CellSize", "0.50"},
        {"Grid/RangeMin", "2.50"},
        {"Grid/RangeMax", "28"},
        {"Grid/3D", "false"},
        {"Grid/NormalsSegmentation", "false"},
        {"Grid/MinGroundHeight", "-0.30"},
        {"Grid/MaxGroundHeight", "0.30"},
        {"Grid/MaxObstacleHeight", "2.20"},
        {"Grid/RayTracing", "true"}
    };
    if (mode != MappingMode::Stereo) configureLidarGround(parameters);
    return parameters;
}


struct Motion {
    unsigned frame;
    double stamp;
    rtabmap::Transform pose;
    cv::Mat covariance;
};

class Sequence {
public:
    Sequence(kitti::fs::path path, unsigned first)
        : path_(std::move(path)), timestamps(readTimestamps(path_ / "times.txt")) {
        if (first >= timestamps.size()) throw std::runtime_error("Frame is outside times.txt");
        const auto calibration = kitti::readCalibration(path_ / "calib.txt");
        const auto& left = calibration.left;
        const double baseline = (left(0,3) - calibration.right(0,3)) / left(0,0);
        if (baseline <= 0 || left(0,0) <= 0 || left(1,1) <= 0) {
            throw std::runtime_error("Invalid calibrated stereo baseline");
        }
        size_ = readImage("image_0", first).size();
        baseFromLidar = baseFromOptical * transform(calibration.opticalFromLidar);
        stereo_ = rtabmap::StereoCameraModel("KITTI", left(0,0), left(1,1), left(0,2), left(1,2),
                                             baseline, baseFromOptical, size_);
    }

    rtabmap::SensorData images(unsigned frame) const {
        const auto left = readImage("image_0", frame);
        const auto right = readImage("image_1", frame);
        if (left.size() != size_ || right.size() != size_) throw std::runtime_error("Image sizes changed");
        return rtabmap::SensorData(left, right, stereo_, static_cast<int>(frame) + 1, timestamps.at(frame));
    }

    rtabmap::LaserScan scan(unsigned frame) const {
        return loadScan(path_ / "velodyne" / kitti::frameName(frame, ".bin"), baseFromLidar);
    }

    const rtabmap::Transform baseFromOptical{0,0,1,0, -1,0,0,0, 0,-1,0,approximateCameraHeight};

private:
    cv::Mat readImage(const char* folder, unsigned frame) const {
        const auto file = path_ / folder / kitti::frameName(frame, ".png");
        auto image = cv::imread(file.string(), cv::IMREAD_GRAYSCALE);
        if (image.empty()) throw std::runtime_error("Cannot read " + file.string());
        return image;
    }

    const kitti::fs::path path_;
public:
    const std::vector<double> timestamps;
private:
    rtabmap::Transform baseFromLidar;
    rtabmap::StereoCameraModel stereo_;
    cv::Size size_;
};

void makeOutput(const kitti::fs::path& output) {
    if (kitti::fs::exists(output)) throw std::runtime_error("Choose a new output directory: " + output.string());
    kitti::fs::create_directories(output);
}

void calculateOdometry(const kitti::fs::path& sequence, const kitti::fs::path& output,
                       unsigned first, unsigned count) {
    const Sequence recording(sequence, first);
    if (count > recording.timestamps.size() - first) throw std::runtime_error("Requested range exceeds recording");
    const auto last = static_cast<unsigned>(count ? first + count : recording.timestamps.size());
    makeOutput(output);
    std::ofstream motion(output / "motion.txt");
    motion << std::setprecision(17);
    const rtabmap::ParametersMap parameters{{"Reg/Strategy", "0"}, {"Odom/ResetCountdown", "0"},
                                           {"OdomF2M/MaxSize", "3000"}, {"Vis/MaxFeatures", "1500"}};
    std::unique_ptr<rtabmap::Odometry> odometry(rtabmap::Odometry::create(parameters));
    int tracked = 0;
    for (auto frame = first; frame < last; ++frame) {
        auto data = recording.images(frame);
        rtabmap::OdometryInfo info;
        const auto pose = odometry->process(data, &info);
        motion << frame << ' ' << recording.timestamps[frame] << ' ' << !pose.isNull();
        if (!pose.isNull()) {
            ++tracked;
            for (int cell = 0; cell < 12; ++cell) motion << ' ' << pose.data()[cell];
            const cv::Mat covariance = info.reg.covariance.empty() ?
                cv::Mat::eye(6, 6, CV_64FC1) : info.reg.covariance;
            for (int row = 0; row < 6; ++row) {
                for (int col = 0; col < 6; ++col) motion << ' ' << covariance.at<double>(row, col);
            }
        }
        motion << '\n';
        if (!motion) throw std::runtime_error("Could not write stereo odometry");
        if ((frame - first + 1) % 100 == 0) {
            std::cout << "Stereo frames " << frame - first + 1 << '/' << last - first
                      << ", tracked " << tracked << std::endl;
        }
    }
    motion.close();
    if (!motion || tracked == 0) throw std::runtime_error("Could not export stereo odometry");
    std::cout << "Stereo tracked " << tracked << '/' << last - first << '\n';
}

std::vector<Motion> readOdometry(const kitti::fs::path& path) {
    std::ifstream stream(path);
    std::vector<Motion> result;
    for (std::string line; std::getline(stream, line);) {
        std::istringstream row(line);
        Motion entry{};
        bool tracked;
        if (!(row >> entry.frame >> entry.stamp >> tracked) || !std::isfinite(entry.stamp) ||
            (!result.empty() && entry.frame != result.back().frame + 1)) {
            throw std::runtime_error("Invalid odometry frames");
        }
        if (tracked) {
            cv::Matx34d pose;
            for (double& value : pose.val) {
                if (!(row >> value) || !std::isfinite(value)) throw std::runtime_error("Invalid input pose");
            }
            entry.pose = transform(pose);
            entry.covariance = cv::Mat(6, 6, CV_64FC1);
            for (auto& value : cv::Mat_<double>(entry.covariance)) {
                if (!(row >> value) || !std::isfinite(value)) throw std::runtime_error("Invalid input covariance");
            }
        }
        result.push_back(std::move(entry));
    }
    if (!stream.eof() || result.empty()) throw std::runtime_error("Cannot read shared odometry");
    return result;
}

void mapRecording(const kitti::fs::path& sequence, const kitti::fs::path& output, MappingMode mode,
                  const kitti::fs::path& motionFile) {
    const auto motion = readOdometry(motionFile);
    const unsigned first = motion.front().frame;
    const Sequence recording(sequence, first);
    if (motion.back().frame >= recording.timestamps.size()) throw std::runtime_error("Pose is outside times.txt");
    makeOutput(output);
    auto raw = csvFile(output / "odometry.csv", "frame,timestamp_s,x_m,y_m,z_m");
    auto status = csvFile(output / "tracking.csv", "frame,timestamp_s,tracked,accepted_node,scan_points,loop_frame");
    rtabmap::Rtabmap slam;
    slam.init(mappingParameters(mode), (output / "map.db").string());
    int tracked = 0;
    const auto begin = std::chrono::steady_clock::now();
    for (const auto& entry : motion) {
        const unsigned frame = entry.frame;
        const double stamp = recording.timestamps[frame];
        if (std::abs(stamp - entry.stamp) > 1e-7) throw std::runtime_error("Input timestamp mismatch");
        bool accepted = false;
        int scanPoints = 0, loopFrame = -1;
        if (!entry.pose.isNull()) {
            ++tracked;
            writePosition(raw, frame, stamp, entry.pose * recording.baseFromOptical);
            if ((frame - first) % keyframeStep == 0) {
                auto data = recording.images(frame);
                if (mode != MappingMode::Stereo) {
                    const auto scan = recording.scan(frame);
                    scanPoints = scan.size();
                    data.setLaserScan(scan);
                }
                accepted = slam.process(data, entry.pose, entry.covariance);
                if (accepted && slam.getLoopClosureId() > 0) loopFrame = slam.getLoopClosureId() - 1;
            }
        }
        status << frame << ',' << stamp << ',' << !entry.pose.isNull() << ',' << accepted << ',' << scanPoints << ',';
        if (loopFrame >= 0) status << loopFrame;
        status << '\n';
        if ((frame - first + 1) % 500 == 0) {
            std::cout << "Replay frames " << frame - first + 1 << '/' << motion.size() << std::endl;
        }
    }

    std::map<int, rtabmap::Transform> poses;
    std::multimap<int, rtabmap::Link> links;
    slam.getGraph(poses, links, true, true, nullptr, false, false, false, false, false, false);
    auto trajectory = csvFile(output / "trajectory.csv", "frame,timestamp_s,x_m,y_m,z_m");
    for (const auto& [id, pose] : poses) {
        if (id > 0) writePosition(trajectory, id - 1, recording.timestamps.at(id - 1), pose * recording.baseFromOptical);
    }
    auto loops = csvFile(output / "loops.csv", "earlier_frame,revisit_frame,earlier_s,revisit_s,translation_m");
    std::map<std::pair<int, int>, double> loopEdges;
    for (const auto& [id, link] : links) {
        if (link.type() != rtabmap::Link::kGlobalClosure || link.from() <= 0 || link.to() <= 0) continue;
        const int earlier = std::min(link.from(), link.to()) - 1;
        const int revisit = std::max(link.from(), link.to()) - 1;
        const auto& relative = link.transform();
        loopEdges[{earlier, revisit}] = std::hypot(relative.x(), relative.y(), relative.z());
    }
    for (const auto& [frames, distance] : loopEdges) {
        const auto [earlier, revisit] = frames;
        loops << earlier << ',' << revisit << ',' << recording.timestamps.at(earlier) << ',' << recording.timestamps.at(revisit)
              << ',' << distance << '\n';
    }
    slam.close();
    if (!raw || !status || !trajectory || !loops || poses.size() < 2) {
        throw std::runtime_error("Could not export a valid trajectory");
    }
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - begin;
    std::cout << "Tracked " << tracked << '/' << motion.size() << ", " << poses.size() << " graph poses, "
              << loopEdges.size() << " loop edges, " << elapsed.count() << " s\n";
}

unsigned frameArgument(const char* value) {
    std::size_t length;
    const auto parsed = std::stoul(value, &length);
    if (value[length] || parsed > 999999) throw std::runtime_error("Invalid frame argument");
    return static_cast<unsigned>(parsed);
}
}

int main(int argc, char* argv[]) {
    if (argc < 4) {
        std::cerr << "Usage:\n"
                  << "  lidar_visual_slam odometry KITTI_SEQUENCE OUTPUT [FIRST COUNT]\n"
                  << "  lidar_visual_slam stereo|lidar-grid|fusion KITTI_SEQUENCE OUTPUT MOTION.txt\n";
        return 2;
    }
    try {
        const std::string mode(argv[1]);
        ULogger::setLevel(ULogger::kWarning);
        cv::setNumThreads(2);
        cv::setRNGSeed(17);
        if (mode == "odometry" && (argc == 4 || argc == 6)) {
            calculateOdometry(argv[2], argv[3], argc == 6 ? frameArgument(argv[4]) : 0,
                              argc == 6 ? frameArgument(argv[5]) : 0);
        } else if (mode == "stereo" && argc == 5) {
            mapRecording(argv[2], argv[3], MappingMode::Stereo, argv[4]);
        } else if (mode == "lidar-grid" && argc == 5) {
            mapRecording(argv[2], argv[3], MappingMode::LidarGrid, argv[4]);
        } else if (mode == "fusion" && argc == 5) {
            mapRecording(argv[2], argv[3], MappingMode::Fusion, argv[4]);
        } else {
            throw std::runtime_error("Invalid mode or number of arguments");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
