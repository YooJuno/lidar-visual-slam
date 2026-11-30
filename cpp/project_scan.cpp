#include "kitti.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

namespace {

constexpr double maxDepth = 60.0;

void makeOverlay(const kitti::fs::path& sequence, unsigned frame, const kitti::fs::path& output) {
    const auto calibration = kitti::readCalibration(sequence / "calib.txt");
    const auto points = kitti::readScan(sequence / "velodyne" / kitti::frameName(frame, ".bin"));
    auto image = cv::imread((sequence / "image_0" / kitti::frameName(frame, ".png")).string(),
                            cv::IMREAD_COLOR);
    if (image.empty()) throw std::runtime_error("Cannot read matching left image");
    cv::Mat1f distances(image.rows, image.cols, std::numeric_limits<float>::infinity());
    for (const auto& point : points) {
        const cv::Vec3d optical = calibration.opticalFromLidar * cv::Vec4d(point.x, point.y, point.z, 1);
        if (!std::isfinite(optical[2]) || optical[2] < 1.0 || optical[2] > maxDepth) continue;
        const cv::Vec3d pixel = calibration.left * cv::Vec4d(optical[0], optical[1], optical[2], 1);
        const double u = pixel[0] / pixel[2], v = pixel[1] / pixel[2];
        if (!(u >= 0 && u < image.cols - 0.5 && v >= 0 && v < image.rows - 0.5)) continue;
        auto& depth = distances(cvRound(v), cvRound(u));
        depth = std::min(depth, static_cast<float>(optical[2]));
    }

    cv::Mat3b palette(1, 256);
    for (int index = 0; index < palette.cols; ++index) {
        palette(0, index) = cv::Vec3b(static_cast<unsigned char>(120.0 * index / 255.0), 235, 255);
    }
    cv::cvtColor(palette, palette, cv::COLOR_HSV2BGR);
    int visible = 0;
    for (int y = 0; y < distances.rows; ++y) {
        for (int x = 0; x < distances.cols; ++x) {
            const float depth = distances(y, x);
            if (!std::isfinite(depth)) continue;
            const int index = std::clamp(cvRound(depth / maxDepth * 255.0), 0, 255);
            image.at<cv::Vec3b>(y, x) = palette(0, index);
            ++visible;
        }
    }

    if (!output.parent_path().empty()) kitti::fs::create_directories(output.parent_path());
    if (!cv::imwrite(output.string(), image)) throw std::runtime_error("Cannot write overlay");
    std::cout << frame << ',' << points.size() << ',' << visible << '\n';
}
}

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::cerr << "Usage: project_scan KITTI_SEQUENCE FRAME OUTPUT.png\n";
        return 2;
    }
    try {
        std::size_t parsed = 0;
        const auto frame = std::stoul(argv[2], &parsed);
        if (argv[2][parsed] != '\0' || frame > 999999) throw std::runtime_error("Invalid frame");
        makeOverlay(argv[1], static_cast<unsigned>(frame), argv[3]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
