#pragma once
#include <bvh/v2/bvh.h>
#include <bvh/v2/vec.h>
#include <bvh/v2/ray.h>
#include <bvh/v2/node.h>
#include <bvh/v2/default_builder.h>
#include <bvh/v2/thread_pool.h>
#include <bvh/v2/executor.h>
#include <bvh/v2/stack.h>
#include <bvh/v2/tri.h>
#include <bvh/v2/sweep_sah_builder.h>
#include "bvh/v2/building_geometry.h"
#include "bvh/v2/common.h"
#include <chrono>  // 用于时间测量
#include <iostream>
#include <sstream>
#include <iomanip>
#include <random>
#include <thread>
#include <mutex>

using Scalar = float;
//3是维度
using Vec3 = bvh::v2::Vec<Scalar, 3>;
using BBox = bvh::v2::BBox<Scalar, 3>;
using Tri = bvh::v2::Tri<Scalar, 3>;
using Node = bvh::v2::Node<Scalar, 3>;
//bvh节点
using Bvh = bvh::v2::Bvh<Node>;
//定义射线
using Ray = bvh::v2::Ray<Scalar, 3>;
using Bvh = bvh::v2::Bvh<Node>;
using PrecomputedTri = bvh::v2::PrecomputedTri<Scalar>;
// 如果你需要在其他地方设置 min_score/max_score，请改为外部变量
extern float global_min_score;
extern float global_max_score;
inline float normalize_morton(uint32_t code) {
    return static_cast<float>(code) / static_cast<float>(0xFFFFFFFF);
}

inline float normalize_score(float score) {
    static float min_score = FLT_MAX, max_score = -FLT_MAX;
    // 在实际应用中需要维护全局最大最小值
    /*return (score - min_score) / (max_score - min_score + 1e-6f);*/
    return (score - global_min_score) / (global_max_score - global_min_score + 1e-6f);
}

inline void build_clusters_hploc_by_normal(
    const std::vector<Tri>& tris,
    const std::vector<BBox>& bboxes,
    const std::vector<Vec3>& centers,
    std::vector<Bvh>& cluster_bvhs,
    std::vector<std::vector<PrecomputedTri>>& precomputed_tris_clusters,
    Bvh& top_bvh,
    std::vector<BBox>& cluster_bboxes,
    std::vector<Vec3>& cluster_centers,
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // Step 1: 基于法线聚类
    auto cluster_by_normals = [](const std::vector<Tri>& tris, int cluster_count) {
        std::vector<std::vector<size_t>> clusters(cluster_count);
        for (size_t i = 0; i < tris.size(); ++i) {
            const auto& tri = tris[i];
            Vec3 normal = normalize(cross(tri.e1, tri.e2));
            float theta = std::acos(std::clamp(normal.z, -1.0f, 1.0f));
            float phi = std::atan2(normal.y, normal.x);
            if (phi < 0) phi += 2 * M_PI;
            int idx = static_cast<int>(theta / M_PI * cluster_count);
            if (idx >= cluster_count) idx = cluster_count - 1;
            clusters[idx].push_back(i);
        }
        return clusters;
    };

    std::vector<std::vector<size_t>> clusters = cluster_by_normals(tris, 8);

    // Step 2: 构建 cluster_bvhs 与 precomputed_tris_clusters
    cluster_bvhs.clear();
    precomputed_tris_clusters.clear();
    cluster_bvhs.reserve(clusters.size());
    precomputed_tris_clusters.resize(clusters.size());

    for (size_t i = 0; i < clusters.size(); ++i) {
        const auto& cluster = clusters[i];
        std::vector<BBox> local_bboxes;
        std::vector<Vec3> local_centers;
        std::vector<PrecomputedTri> local_precomputed;

        for (size_t tri_idx : cluster) {
            local_bboxes.push_back(bboxes[tri_idx]);
            local_centers.push_back(centers[tri_idx]);
            local_precomputed.push_back(PrecomputedTri(tris[tri_idx]));
        }

        auto local_bvh = bvh::v2::DefaultBuilder<Node>::build(local_bboxes, local_centers, config);
        if (local_bvh.nodes.empty()) {
            std::cerr << "⚠️ Cluster " << i << " has empty BVH!\n";
        }

        cluster_bvhs.push_back(std::move(local_bvh));

        std::vector<PrecomputedTri> reordered_precomputed(cluster_bvhs[i].prim_ids.size());
        for (size_t j = 0; j < cluster_bvhs[i].prim_ids.size(); ++j) {
            size_t original_idx = cluster_bvhs[i].prim_ids[j];
            reordered_precomputed[j] = local_precomputed[original_idx];
        }
        precomputed_tris_clusters[i] = std::move(reordered_precomputed);
    }

    // Step 3: 构建 top-level BVH
    std::vector<BBox> cluster_bbox_list(clusters.size());
    std::vector<Vec3> cluster_centers_list(clusters.size());
    for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();
    }

    top_bvh = bvh::v2::DefaultBuilder<Node>::build(cluster_bbox_list, cluster_centers_list, config);

    // Step 4: 输出调试信息
    std::cout << "[Top-Level BVH] total clusters: " << cluster_bvhs.size() << "\n";
    for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        const auto& root_bbox = cluster_bvhs[i].get_root().get_bbox();
        std::cout << "  Cluster[" << i << "] bbox: min=("
            << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << ")  max=(" << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";
    }

    // Step 5: 输出 cluster 信息（如果外部需要）
    cluster_bboxes = std::move(cluster_bbox_list);
    cluster_centers = std::move(cluster_centers_list);
}