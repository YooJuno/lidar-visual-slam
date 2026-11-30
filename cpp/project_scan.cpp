#include "kitti.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

namespace {

constexpr double maxDepth = 60.0;
constexpr double nearRange = 1.0;
constexpr double farRange = 80.0;
constexpr double pi = 3.14159265358979323846;

const cv::Mat3b& rangePalette() {
    static const cv::Mat3b palette = [] {
        cv::Mat1b levels(1, 256);
        for (int i = 0; i < levels.cols; ++i) levels(0, i) = static_cast<unsigned char>(i);
        cv::Mat3b colors;
        cv::applyColorMap(levels, colors, cv::COLORMAP_VIRIDIS);
        return colors;
    }();
    return palette;
}

int rangeIndex(double range) {
    return cvRound(255.0 * (1.0 - std::log(std::clamp(range, nearRange, farRange) / nearRange) /
                                     std::log(farRange / nearRange)));
}

int paintProjection(const kitti::fs::path& sequence, unsigned frame,
                    const std::vector<kitti::Point>& points, cv::Mat& image) {
    const auto calibration = kitti::readCalibration(sequence / "calib.txt");
    image = cv::imread((sequence / "image_0" / kitti::frameName(frame, ".png")).string(),
                       cv::IMREAD_COLOR);
    if (image.empty()) throw std::runtime_error("Cannot read matching left image");
    cv::Mat2f distances(image.rows, image.cols, cv::Vec2f(std::numeric_limits<float>::infinity(), 0));
    for (const auto& point : points) {
        const cv::Vec3d optical = calibration.opticalFromLidar * cv::Vec4d(point.x, point.y, point.z, 1);
        if (!std::isfinite(optical[2]) || optical[2] < 1.0 || optical[2] > maxDepth) continue;
        const cv::Vec3d pixel = calibration.left * cv::Vec4d(optical[0], optical[1], optical[2], 1);
        const double u = pixel[0] / pixel[2], v = pixel[1] / pixel[2];
        if (!(u >= 0 && u < image.cols - 0.5 && v >= 0 && v < image.rows - 0.5)) continue;
        auto& sample = distances(cvRound(v), cvRound(u));
        if (optical[2] < sample[0]) {
            sample = cv::Vec2f(static_cast<float>(optical[2]), std::hypot(point.x, point.y, point.z));
        }
    }
    const auto& palette = rangePalette();
    int visible = 0;
    for (int y = 0; y < distances.rows; ++y) {
        for (int x = 0; x < distances.cols; ++x) {
            const auto& sample = distances(y, x);
            if (!std::isfinite(sample[0])) continue;
            const auto color = palette(0, rangeIndex(sample[1])) * 0.82 + cv::Vec3b(46, 46, 46);
            cv::rectangle(image, {x, y}, {x + 1, y + 1}, color, cv::FILLED);
            ++visible;
        }
    }

    return visible;
}

void label(cv::Mat& image, const std::string& text, int x, int y, double size, bool centered = false) {
    constexpr int font = cv::FONT_HERSHEY_SIMPLEX;
    if (centered) x -= cv::getTextSize(text, font, size, 1, nullptr).width / 2;
    cv::putText(image, text, {x, y}, font, size, cv::Scalar(236, 230, 218), 1, cv::LINE_AA);
}

cv::Mat makePanorama(const std::vector<kitti::Point>& points, const cv::Mat& projection) {
    constexpr int azimuthBins = 960, elevationBins = 96;
    constexpr double top = 8.0, bottom = -28.0;
    constexpr int margin = 24, plotTop = 51, plotHeight = 192, cameraTop = 312;
    cv::Mat1f ranges(elevationBins, azimuthBins, std::numeric_limits<float>::infinity());
    for (const auto& point : points) {
        const double horizontal = std::hypot(point.x, point.y);
        const double range = std::hypot(horizontal, point.z);
        if (!std::isfinite(range) || range < nearRange) continue;
        const double azimuth = std::atan2(point.y, point.x);
        const double elevation = std::atan2(point.z, horizontal) * 180.0 / pi;
        if (elevation <= bottom || elevation > top) continue;
        const int x = static_cast<int>((azimuth + pi) * azimuthBins / (2.0 * pi)) % azimuthBins;
        const int y = std::min(elevationBins - 1,
                               static_cast<int>((top - elevation) * elevationBins / (top - bottom)));
        ranges(y, x) = std::min(ranges(y, x), static_cast<float>(range));
    }

    const auto& palette = rangePalette();
    const cv::Vec3b empty(29, 22, 17);
    cv::Mat3b rangeImage(elevationBins, azimuthBins, empty);
    for (int y = 0; y < ranges.rows; ++y) {
        for (int x = 0; x < ranges.cols; ++x) {
            const float range = ranges(y, x);
            if (std::isfinite(range)) rangeImage(y, x) = palette(0, rangeIndex(range));
        }
    }

    const int cameraHeight = cvRound(azimuthBins * static_cast<double>(projection.rows) / projection.cols);
    cv::Mat3b figure(cameraTop + cameraHeight + margin, azimuthBins + 2 * margin, cv::Vec3b(29, 23, 19));
    cv::Mat3b scaled;
    cv::resize(rangeImage, scaled, {azimuthBins, plotHeight}, 0, 0, cv::INTER_NEAREST);
    scaled.copyTo(figure(cv::Rect(margin, plotTop, azimuthBins, plotHeight)));
    cv::resize(projection, scaled, {azimuthBins, cameraHeight}, 0, 0, cv::INTER_AREA);
    scaled.copyTo(figure(cv::Rect(margin, cameraTop, azimuthBins, cameraHeight)));
    label(figure, "360 DEG LIDAR RANGE IMAGE", margin, 29, 0.68);
    label(figure, "+8 TO -28 DEG ELEVATION", azimuthBins - 236, 29, 0.54);
    label(figure, "REAR", margin + 29, 268, 0.57, true);
    label(figure, "RIGHT", margin + azimuthBins / 4, 268, 0.57, true);
    label(figure, "FRONT", margin + azimuthBins / 2, 268, 0.57, true);
    label(figure, "LEFT", margin + 3 * azimuthBins / 4, 268, 0.57, true);
    label(figure, "REAR", margin + azimuthBins - 29, 268, 0.57, true);
    for (int quarter = 0; quarter <= 4; ++quarter) {
        const int x = margin + std::min(azimuthBins - 1, quarter * azimuthBins / 4);
        cv::line(figure, {x, plotTop + plotHeight}, {x, plotTop + plotHeight + 6}, cv::Scalar(193, 181, 163), 1);
    }
    label(figure, "FRONT CAMERA PROJECTION", margin, 301, 0.62);
    constexpr int rampX = 782, rampWidth = 138, rampY = 288;
    for (int x = 0; x < rampWidth; ++x) {
        const auto color = palette(0, cvRound(255.0 * (1.0 - x / (rampWidth - 1.0))));
        cv::line(figure, {rampX + x, rampY}, {rampX + x, rampY + 8}, color);
    }
    label(figure, "1 m", rampX - 41, rampY + 10, 0.52);
    label(figure, "80 m+", rampX + rampWidth + 7, rampY + 10, 0.52);
    return figure;
}
}

int main(int argc, char* argv[]) {
    if (argc != 4 && argc != 5) {
        std::cerr << "Usage: project_scan KITTI_SEQUENCE FRAME OUTPUT.png [panorama]\n";
        return 2;
    }
    try {
        std::size_t parsed = 0;
        const auto frame = std::stoul(argv[2], &parsed);
        if (argv[2][parsed] != '\0' || frame > 999999) throw std::runtime_error("Invalid frame");
        const bool panorama = argc == 5 && std::string(argv[4]) == "panorama";
        if (argc == 5 && !panorama) throw std::runtime_error("Invalid output mode");
        const kitti::fs::path sequence(argv[1]), output(argv[3]);
        const auto points = kitti::readScan(sequence / "velodyne" / kitti::frameName(frame, ".bin"));
        cv::Mat projection;
        const int projected = paintProjection(sequence, static_cast<unsigned>(frame), points, projection);
        if (!output.parent_path().empty()) kitti::fs::create_directories(output.parent_path());
        if (!cv::imwrite(output.string(), panorama ? makePanorama(points, projection) : projection)) {
            throw std::runtime_error("Cannot write scan visualization");
        }
        std::cout << frame << ',' << points.size() << ',' << projected << '\n';
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
