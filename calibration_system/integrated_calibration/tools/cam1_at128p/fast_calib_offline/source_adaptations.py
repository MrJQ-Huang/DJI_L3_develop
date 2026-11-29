"""Explicit local extensions to the pinned upstream; rigid-fit math is unchanged."""


def adapt_multi_scene(text):
    replacements = [
        ("    // 取最后3个 block\n    std::vector<Eigen::Vector3d> L, C;",
         "    // Opt-in adapter extension; legacy calls still use the last three.\n"
         "    int use_all = 0;\n"
         "    nh.param(\"use_all_training_records\", use_all, 0);\n"
         "    const size_t first_block = use_all ? 0 : blocks.size() - 3;\n"
         "    const size_t expected_pairs = (blocks.size() - first_block) * 4;\n"
         "    std::cout << \"USED_TRAINING_BLOCKS \" << blocks.size() - first_block << std::endl;\n"
         "    std::vector<Eigen::Vector3d> L, C;"),
        ("for (size_t k = blocks.size() - 3; k < blocks.size(); ++k)",
         "for (size_t k = first_block; k < blocks.size(); ++k)"),
        ("if (L.size() != 12 || C.size() != 12)",
         "if (L.size() != expected_pairs || C.size() != expected_pairs)"),
        ('ROS_ERROR("Merged pairs not equal to 12 (L=%zu, C=%zu).", L.size(), C.size());',
         'ROS_ERROR("Merged pairs not equal to %zu (L=%zu, C=%zu).", expected_pairs, L.size(), C.size());'),
    ]
    for old, new in replacements:
        if text.count(old) != 1:
            raise ValueError("Pinned FAST-Calib multi-scene source changed; review the all-training adapter patch")
        text = text.replace(old, new, 1)
    return text


def adapt_lidar_detect(text):
    replacements = [
        ('#include "offline_ros.hpp"', '#include "offline_ros.hpp"\n#include "plane_alignment.hpp"'),
        ("    double circle_radius_, delta_width_circles_, delta_height_circles_;",
         "    double circle_radius_, delta_width_circles_, delta_height_circles_;\n    std::string input_edge_cloud_;\n    int orthonormal_plane_alignment_ = 0;"),
        ("        delta_height_circles_ = params.delta_height_circles;",
         "        delta_height_circles_ = params.delta_height_circles;\n        nh.param(\"input_edge_cloud\", input_edge_cloud_, std::string());\n        nh.param(\"orthonormal_plane_alignment\", orthonormal_plane_alignment_, 0);"),
        ('        Eigen::Matrix3d R_align = rotation.toRotationMatrix();',
         '        Eigen::Matrix3d R_align = rotation.toRotationMatrix();\n'
         '        if (orthonormal_plane_alignment_) {\n'
         '            R_align = orthonormalPlaneAlignment(normal);\n'
         '            ROS_INFO("LIDAR_PLANE_ALIGNMENT orthonormal");\n'
         '        }'),
        ('        ROS_INFO("Extracted %zu edge points (mechanical LiDAR by neighbor distance).", edge_cloud_->size());',
         '        if (!input_edge_cloud_.empty()) {\n'
         '            edge_cloud_->clear();\n'
         '            if (pcl::io::loadPCDFile(input_edge_cloud_, *edge_cloud_) < 0) return;\n'
         '            ROS_INFO("Using derived QT scan-gap boundary features: %zu", edge_cloud_->size());\n'
         '        }\n'
         '        ROS_INFO("Extracted %zu edge points (mechanical LiDAR by neighbor distance).", edge_cloud_->size());'),
        ('\n            center_z0_cloud_->push_back(center_point);',
         '\n            // Sparse QT residual arcs can refit an already detected hole.\n'
         '            // Keep the first RANSAC fit; distinct holes still undergo\n'
         '            // the unchanged four-hole geometry and ambiguity checks.\n'
         '            bool duplicate = false;\n'
         '            if (!input_edge_cloud_.empty()) {\n'
         '                for (const auto& previous : *center_z0_cloud_) {\n'
         '                    const double dx = previous.x - center_point.x;\n'
         '                    const double dy = previous.y - center_point.y;\n'
         '                    if (dx * dx + dy * dy < circle_radius_ * circle_radius_ / 4)\n'
         '                        duplicate = true;\n'
         '                }\n'
         '            }\n'
         '            if (!duplicate) center_z0_cloud_->push_back(center_point);\n'
         '            else ROS_INFO("Suppressed residual fit of the same QT hole");'),
    ]
    for old, new in replacements:
        if text.count(old) != 1:
            raise ValueError("Pinned FAST-Calib lidar source changed; review the optional boundary-input patch")
        text = text.replace(old, new, 1)
    return text
