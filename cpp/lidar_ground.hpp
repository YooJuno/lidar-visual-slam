#pragma once

#include <rtabmap/core/Parameters.h>

inline void configureLidarGround(rtabmap::ParametersMap& parameters) {
    parameters["Grid/NormalsSegmentation"] = "true";
    parameters["Grid/MinGroundHeight"] = "-1.50";
    parameters["Grid/MaxGroundHeight"] = "1.20";
    parameters["Grid/MaxGroundAngle"] = "18";
    parameters["Grid/ClusterRadius"] = "0.85";
    parameters["Grid/MinClusterSize"] = "3";
}
