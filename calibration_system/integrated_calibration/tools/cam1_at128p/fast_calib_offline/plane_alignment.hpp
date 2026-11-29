#pragma once
#include <Eigen/Geometry>
#include <stdexcept>

// A cross product is generally not a unit AngleAxis axis. Use a genuine
// rotation so tilted plates retain their hole radii and inter-hole distances.
inline Eigen::Matrix3d orthonormalPlaneAlignment(const Eigen::Vector3d& normal) {
    if (!normal.allFinite() || normal.norm() < 1e-12)
        throw std::invalid_argument("Invalid LiDAR plane normal");
    return Eigen::Quaterniond::FromTwoVectors(normal.normalized(), Eigen::Vector3d::UnitZ())
        .normalized().toRotationMatrix();
}
