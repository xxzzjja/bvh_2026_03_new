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
//#include "bvh/v2/building_geometry.h"
#include "bvh/v2/common.h"
#include "bvh/v2/dfs_tri.h"
#include <chrono>  // 用于时间测量
#include <iostream>
#include <sstream>
#include <iomanip>
#include <random>
#include <thread>
#include <mutex>
#include<math.h>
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
using bvh::v2::normalize;
#define M_PI 3.14159265358979323846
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

inline void build_clusters_with_score(
    const std::vector<Tri>& tris,
    const std::vector<BBox>& bboxes,
    const std::vector<Vec3>& centers,
    const Vec3& p_view,
    const Vec3& view_dir,
    float alpha,
    std::vector<Bvh>& cluster_bvhs,
    std::vector<std::vector<PrecomputedTri>>& precomputed_tris_clusters,
    Bvh& top_bvh,
    std::vector<BBox>& cluster_bboxes,
    std::vector<Vec3>& cluster_centers,
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // 重置归一化范围
    global_min_score = std::numeric_limits<float>::max();
    global_max_score = std::numeric_limits<float>::lowest();

    // Step 1: 计算全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i) {
        global_bbox.extend(bboxes[i]);
    }

    float scene_radius = length(global_bbox.get_diagonal()) * 0.5f;
    const float eps = 1e-6f;

    // Step 2: 计算排序键值
    std::vector<std::tuple<float, size_t>> scored_indices; // <混合键, 原始索引>

    for (size_t i = 0; i < centers.size(); ++i) {
        const Vec3& c = centers[i];

        //    // 1. 计算到摄像机平面的距离（更准确）
        Vec3 to_center = c - p_view;
        float dist = std::abs(dot(to_center, view_dir));

        //    // 2. 计算视角方向贡献
        Vec3 dir_to_center = normalized(to_center);
        float dot_proj = std::max(0.0f, dot(dir_to_center, view_dir));

        //    // 3. 动态计算混合权重
        float adaptive_alpha = std::clamp(dist / (scene_radius + eps), 0.1f, 0.9f);

        //    // 4. 计算原始分数
    /*    float raw_score = std::pow(dot_proj, adaptive_alpha) * std::pow(1.0f / (dist + eps), 1.0f - adaptive_alpha);
        float score = std::log(raw_score + 1e-5f);  */// 避免过小值

       float score = std::pow(dot_proj, adaptive_alpha) * std::pow(1.0f / (dist + eps), 1.0f - adaptive_alpha);
    //   
    //    // 更新 score 的全局最大最小值
        /*global_min_score = std::min(global_min_score, score);
        global_max_score = std::max(global_max_score, score);*/
        //    // 5. 计算Morton码
        uint32_t morton_code = compute_morton_code(c, global_bbox);

        //    // 6. 归一化并混合
        float norm_morton = normalize_morton(morton_code);

        float norm_score = normalize_score(score);
        // 让 alpha 随距离而变化，但总是偏向 Morton
      /*  float final_alpha = 0.2f * std::clamp(dist / scene_radius, 0.1f, 0.9f);
        float mixed_key = (1.0f - final_alpha) * norm_morton + final_alpha * norm_score;*/

        float mixed_key = (1.0f - alpha) * norm_morton + alpha * norm_score;

        scored_indices.emplace_back(mixed_key, i);
    }

    //// Step 3: 按混合键排序（值越大越优先）
    std::sort(scored_indices.begin(), scored_indices.end(),
        [](const auto& a, const auto& b) {
            return std::get<0>(a) > std::get<0>(b); // 降序排序
        });

    // 调试输出：打印前10个三角形信息
    std::cout << "==== Top 10 Triangles by View-Weighted Priority ====\n";
    for (int i = 0; i < std::min(10, (int)scored_indices.size()); ++i) {
        size_t idx = std::get<1>(scored_indices[i]);
        float dist = norm(centers[idx] - p_view);
        std::cout << "Rank " << i << ": Dist=" << dist
            << ", Morton=" << normalize_morton(compute_morton_code(centers[idx], global_bbox))
            << ", Score=" << normalize_score(std::get<0>(scored_indices[i]))
            << "\n";
    }

    // Step 4: 动态聚簇划分
    const size_t target_cluster_size = 16;
    std::vector<std::vector<size_t>> clusters;
    std::vector<size_t> current_cluster;

    // 动态聚簇参数
    const float spatial_threshold = scene_radius * 0.05f; // 空间距离阈值
    const float dist_ratio_threshold = 1.5f;              // 距离变化阈值

    for (size_t i = 0; i < scored_indices.size(); ++i) {
        size_t tri_idx = std::get<1>(scored_indices[i]);

        if (!current_cluster.empty()) {
            size_t prev_idx = current_cluster.back();
            Vec3 prev_center = centers[prev_idx];
            Vec3 curr_center = centers[tri_idx];

            // 计算距离变化
            float dist_prev = norm(prev_center - p_view);
            float dist_curr = norm(curr_center - p_view);
            float dist_ratio = std::max(dist_prev / dist_curr, dist_curr / dist_prev);

            // 计算空间距离
            float spatial_dist = norm(prev_center - curr_center);

            // 决定是否分割簇
            bool should_split =
                (dist_ratio > dist_ratio_threshold) ||
                (spatial_dist > spatial_threshold) ||
                (current_cluster.size() >= target_cluster_size * 1.5);

            if (should_split) {
                clusters.push_back(std::move(current_cluster));
                current_cluster.clear();
            }
        }

        current_cluster.push_back(tri_idx);

        // 强制分割超大簇
        if (current_cluster.size() >= target_cluster_size * 2) {
            clusters.push_back(std::move(current_cluster));
            current_cluster.clear();
        }
    }

    if (!current_cluster.empty()) {
        clusters.push_back(std::move(current_cluster));
    }

    // 调试输出：簇信息
    std::cout << "\n==== Cluster Information ====\n";
    std::cout << "Total clusters: " << clusters.size() << "\n";

    // Step 5: 为每个簇构建局部BVH
    cluster_bvhs.clear();
    precomputed_tris_clusters.clear();
    cluster_bvhs.reserve(clusters.size());
    precomputed_tris_clusters.resize(clusters.size());

    for (size_t i = 0; i < clusters.size(); ++i) {
        const auto& cluster = clusters[i];
        std::vector<BBox> local_bboxes;
        std::vector<Vec3> local_centers;
        std::vector<PrecomputedTri> local_precomputed;

        local_bboxes.reserve(cluster.size());
        local_centers.reserve(cluster.size());
        local_precomputed.reserve(cluster.size());

        for (size_t tri_idx : cluster) {
            local_bboxes.push_back(bboxes[tri_idx]);
            local_centers.push_back(centers[tri_idx]);
            local_precomputed.push_back(PrecomputedTri(tris[tri_idx]));
        }
        // 构建簇的BVH
        auto local_bvh = bvh::v2::DefaultBuilder<Node>::build(local_bboxes, local_centers, config);
        cluster_bvhs.push_back(std::move(local_bvh));
        precomputed_tris_clusters[i] = std::move(local_precomputed);

        // 调试输出：簇距离信息
        Vec3 cluster_center = { 0,0,0 };
        for (const auto& c : local_centers) {
            cluster_center = cluster_center + c;
        }
        cluster_center = cluster_center * (1.0f / local_centers.size());
        float cluster_dist = norm(cluster_center - p_view);
        /*  std::cout << "Cluster " << i << ": Size=" << cluster.size()
              << ", Avg Dist=" << cluster_dist << "\n";*/
    }

    // Step 6: 构建顶层BVH（使用视角加权）
    std::vector<BBox> cluster_bbox_list(clusters.size());
    std::vector<Vec3> cluster_centers_list(clusters.size());
    std::vector<float> cluster_weights(clusters.size());

    // 计算簇权重（距离视点越近权重越高）
    for (size_t i = 0; i < clusters.size(); ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();

        float dist = norm(cluster_centers_list[i] - p_view);
        cluster_weights[i] = 1.0f / (dist + eps);
    }

    // 按权重排序簇（权重高的在前）
    std::vector<size_t> cluster_indices(clusters.size());
    for (size_t i = 0; i < clusters.size(); ++i) cluster_indices[i] = i;

    std::sort(cluster_indices.begin(), cluster_indices.end(),
        [&](size_t a, size_t b) {
            return cluster_weights[a] > cluster_weights[b];
        });

    // 重新排序簇数据
    std::vector<BBox> sorted_bbox_list(clusters.size());
    std::vector<Vec3> sorted_centers_list(clusters.size());
    for (size_t i = 0; i < clusters.size(); ++i) {
        sorted_bbox_list[i] = cluster_bbox_list[cluster_indices[i]];
        sorted_centers_list[i] = cluster_centers_list[cluster_indices[i]];
    }

    // 使用排序后的簇构建顶层BVH
    top_bvh = bvh::v2::DefaultBuilder<Node>::build(sorted_bbox_list, sorted_centers_list, config);

    // 保存结果
    cluster_bboxes = std::move(sorted_bbox_list);
    cluster_centers = std::move(sorted_centers_list);

    // 调试输出：顶层BVH簇顺序
    std::cout << "\n==== Top-Level BVH Cluster Order ====\n";
    for (size_t i = 0; i < std::min(5, (int)clusters.size()); ++i) {
        float dist = norm(cluster_centers[i] - p_view);
        std::cout << "Top Cluster " << i << ": Dist=" << dist
            << ", Weight=" << cluster_weights[cluster_indices[i]] << "\n";
    }
}
// 主函数
/*inline void build_clusters_with_score(
    const std::vector<Tri>& tris,
    const std::vector<BBox>& bboxes,
    const std::vector<Vec3>& centers,
    const Vec3& p_view,
    const Vec3& view_dir,
    float alpha,
    std::vector<Bvh>& cluster_bvhs,
    std::vector<std::vector<PrecomputedTri>>& precomputed_tris_clusters,
    Bvh& top_bvh,
    std::vector<BBox>& cluster_bboxes,
    std::vector<Vec3>& cluster_centers,
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // 重置归一化范围
    global_min_score = std::numeric_limits<float>::max();
    global_max_score = std::numeric_limits<float>::lowest();

    // Step 1: 计算全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i) {
        global_bbox.extend(bboxes[i]);
    }

    float scene_radius = length(global_bbox.get_diagonal()) * 0.5f;
    const float eps = 1e-6f;

    //// Step 2: 计算排序键值
    std::vector<std::tuple<float, size_t>> scored_indices; // <混合键, 原始索引>

    for (size_t i = 0; i < centers.size(); ++i) {
        const Vec3& c = centers[i];
        Vec3 to_center = c - p_view;
        float dist = std::abs(dot(to_center, view_dir));
        Vec3 dir_to_center = normalized(to_center);
        float dot_proj = std::max(0.0f, dot(dir_to_center, view_dir));
        float adaptive_alpha = std::clamp(dist / (scene_radius + eps), 0.1f, 0.9f);

        float raw_score = std::pow(dot_proj, adaptive_alpha) * std::pow(1.0f / (dist + eps), 1.0f - adaptive_alpha);
        float log_score = std::log(raw_score + 1e-5f);

        global_min_score = std::min(global_min_score, log_score);
        global_max_score = std::max(global_max_score, log_score);
    }

    auto normalize_score = [&](float s) -> float {
        return (s - global_min_score) / (global_max_score - global_min_score + eps);
    };

    for (size_t i = 0; i < centers.size(); ++i) {
        const Vec3& c = centers[i];
        Vec3 to_center = c - p_view;
        float dist = std::abs(dot(to_center, view_dir));
        Vec3 dir_to_center = normalized(to_center);
        float dot_proj = std::max(0.0f, dot(dir_to_center, view_dir));
        float adaptive_alpha = std::clamp(dist / (scene_radius + eps), 0.1f, 0.9f);

        float raw_score = std::pow(dot_proj, adaptive_alpha) * std::pow(1.0f / (dist + eps), 1.0f - adaptive_alpha);
        float log_score = std::log(raw_score + 1e-5f);

        uint32_t morton_code = compute_morton_code(c, global_bbox);
        float norm_morton = normalize_morton(morton_code);
        float norm_score = normalize_score(log_score);

        // --- 核心改动：top-depth 判断逻辑 ---
        bool use_score = (i < centers.size() * 0.1); // 仅前10%参与视角排序
        float mixed_key = use_score ? ((1.0f - alpha) * norm_morton + alpha * norm_score)
            : norm_morton;

        scored_indices.emplace_back(mixed_key, i);
    }

    std::sort(scored_indices.begin(), scored_indices.end(),
        [](const auto& a, const auto& b) { return std::get<0>(a) > std::get<0>(b); });
    // Step 4: 动态聚簇划分
    const size_t target_cluster_size = 32;
    std::vector<std::vector<size_t>> clusters;
    std::vector<size_t> current_cluster;

    // 动态聚簇参数
    const float spatial_threshold = scene_radius * 0.05f; // 空间距离阈值
    const float dist_ratio_threshold = 1.5f;              // 距离变化阈值

    for (size_t i = 0; i < scored_indices.size(); ++i) {
        size_t tri_idx = std::get<1>(scored_indices[i]);

        if (!current_cluster.empty()) {
            size_t prev_idx = current_cluster.back();
            Vec3 prev_center = centers[prev_idx];
            Vec3 curr_center = centers[tri_idx];

            // 计算距离变化
            float dist_prev = norm(prev_center - p_view);
            float dist_curr = norm(curr_center - p_view);
            float dist_ratio = std::max(dist_prev / dist_curr, dist_curr / dist_prev);

            // 计算空间距离
            float spatial_dist = norm(prev_center - curr_center);

            // 决定是否分割簇
            bool should_split =
                (dist_ratio > dist_ratio_threshold) ||
                (spatial_dist > spatial_threshold) ||
                (current_cluster.size() >= target_cluster_size * 1.5);

            if (should_split) {
                clusters.push_back(std::move(current_cluster));
                current_cluster.clear();
            }
        }

        current_cluster.push_back(tri_idx);

        // 强制分割超大簇
        if (current_cluster.size() >= target_cluster_size * 2) {
            clusters.push_back(std::move(current_cluster));
            current_cluster.clear();
        }
    }

    if (!current_cluster.empty()) {
        clusters.push_back(std::move(current_cluster));
    }

    // 调试输出：簇信息
    std::cout << "\n==== Cluster Information ====\n";
    std::cout << "Total clusters: " << clusters.size() << "\n";

    // Step 5: 为每个簇构建局部BVH
    cluster_bvhs.clear();
    precomputed_tris_clusters.clear();
    cluster_bvhs.reserve(clusters.size());
    precomputed_tris_clusters.resize(clusters.size());

    for (size_t i = 0; i < clusters.size(); ++i) {
        const auto& cluster = clusters[i];
        std::vector<BBox> local_bboxes;
        std::vector<Vec3> local_centers;
        std::vector<PrecomputedTri> local_precomputed;

        local_bboxes.reserve(cluster.size());
        local_centers.reserve(cluster.size());
        local_precomputed.reserve(cluster.size());

        for (size_t tri_idx : cluster) {
            local_bboxes.push_back(bboxes[tri_idx]);
            local_centers.push_back(centers[tri_idx]);
            local_precomputed.push_back(PrecomputedTri(tris[tri_idx]));
        }

        // 构建簇的BVH
        auto local_bvh = bvh::v2::DefaultBuilder<Node>::build(local_bboxes, local_centers, config);
        cluster_bvhs.push_back(std::move(local_bvh));
        precomputed_tris_clusters[i] = std::move(local_precomputed);

        // 调试输出：簇距离信息
        Vec3 cluster_center = { 0,0,0 };
        for (const auto& c : local_centers) {
            cluster_center = cluster_center + c;
        }
        cluster_center = cluster_center * (1.0f / local_centers.size());
        float cluster_dist = norm(cluster_center - p_view);
        std::cout << "Cluster " << i << ": Size=" << cluster.size()
            << ", Avg Dist=" << cluster_dist << "\n";
    }

    // Step 6: 构建顶层BVH（使用视角加权）
    std::vector<BBox> cluster_bbox_list(clusters.size());
    std::vector<Vec3> cluster_centers_list(clusters.size());
    std::vector<float> cluster_weights(clusters.size());

    // 计算簇权重（距离视点越近权重越高）
    for (size_t i = 0; i < clusters.size(); ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();

        float dist = norm(cluster_centers_list[i] - p_view);
        cluster_weights[i] = 1.0f / (dist + eps);
    }

    // 按权重排序簇（权重高的在前）
    std::vector<size_t> cluster_indices(clusters.size());
    for (size_t i = 0; i < clusters.size(); ++i) cluster_indices[i] = i;

    //std::sort(cluster_indices.begin(), cluster_indices.end(),
    //    [&](size_t a, size_t b) {
    //        return cluster_weights[a] > cluster_weights[b];
    //    });

    //// 重新排序簇数据
    //std::vector<BBox> sorted_bbox_list(clusters.size());
    //std::vector<Vec3> sorted_centers_list(clusters.size());
    //for (size_t i = 0; i < clusters.size(); ++i) {
    //    sorted_bbox_list[i] = cluster_bbox_list[cluster_indices[i]];
    //    sorted_centers_list[i] = cluster_centers_list[cluster_indices[i]];
    //}

    //// 使用排序后的簇构建顶层BVH
    //top_bvh = bvh::v2::DefaultBuilder<Node>::build(sorted_bbox_list, sorted_centers_list, config);
    top_bvh = bvh::v2::DefaultBuilder<Node>::build(cluster_bbox_list, cluster_centers_list, config);

    cluster_bboxes = cluster_bbox_list;
    cluster_centers = cluster_centers_list;

    // 保存结果
    cluster_bboxes = std::move(sorted_bbox_list);
    cluster_centers = std::move(sorted_centers_list);

    // 调试输出：顶层BVH簇顺序
    std::cout << "\n==== Top-Level BVH Cluster Order ====\n";
    for (size_t i = 0; i < std::min(5, (int)clusters.size()); ++i) {
        float dist = norm(cluster_centers[i] - p_view);
        std::cout << "Top Cluster " << i << ": Dist=" << dist
            << ", Weight=" << cluster_weights[cluster_indices[i]] << "\n";
    }
}*/
//for (size_t i = 0; i < centers.size(); ++i) {
   //    const Vec3& c = centers[i];

   ////    // 1. 计算到摄像机平面的距离（更准确）
   //    Vec3 to_center = c - p_view;
   //    float dist = std::abs(dot(to_center, view_dir));

   ////    // 2. 计算视角方向贡献
   //    Vec3 dir_to_center = normalized(to_center);
   //    float dot_proj = std::max(0.0f, dot(dir_to_center, view_dir));

   ////    // 3. 动态计算混合权重
   //    float adaptive_alpha = std::clamp(dist / (scene_radius + eps), 0.1f, 0.9f);

   ////    // 4. 计算原始分数
   //    float raw_score = std::pow(dot_proj, adaptive_alpha) * std::pow(1.0f / (dist + eps), 1.0f - adaptive_alpha);
   //    float score = std::log(raw_score + 1e-5f);  // 避免过小值

   //   // float score = std::pow(dot_proj, adaptive_alpha) * std::pow(1.0f / (dist + eps), 1.0f - adaptive_alpha);
   ////   
   ////    // 更新 score 的全局最大最小值
   //    global_min_score = std::min(global_min_score, score);
   //    global_max_score = std::max(global_max_score, score);
   ////    // 5. 计算Morton码
   //    uint32_t morton_code = compute_morton_code(c, global_bbox);

   ////    // 6. 归一化并混合
   //    float norm_morton = normalize_morton(morton_code);
   //    
   //    float norm_score = normalize_score(score);
   //    // 让 alpha 随距离而变化，但总是偏向 Morton
   //    float final_alpha = 0.2f * std::clamp(dist / scene_radius, 0.1f, 0.9f);
   //    float mixed_key = (1.0f - final_alpha) * norm_morton + final_alpha * norm_score;

   //    //float mixed_key = (1.0f - alpha) * norm_morton + alpha * norm_score;

   //    scored_indices.emplace_back(mixed_key, i);
   //}

   ////// Step 3: 按混合键排序（值越大越优先）
   //std::sort(scored_indices.begin(), scored_indices.end(),
   //    [](const auto& a, const auto& b) {
   //        return std::get<0>(a) > std::get<0>(b); // 降序排序
   //    });

   //// 调试输出：打印前10个三角形信息
   //std::cout << "==== Top 10 Triangles by View-Weighted Priority ====\n";
   //for (int i = 0; i < std::min(10, (int)scored_indices.size()); ++i) {
   //    size_t idx = std::get<1>(scored_indices[i]);
   //    float dist = norm(centers[idx] - p_view);
   //    std::cout << "Rank " << i << ": Dist=" << dist
   //        << ", Morton=" << normalize_morton(compute_morton_code(centers[idx], global_bbox))
   //        << ", Score=" << normalize_score(std::get<0>(scored_indices[i]))
   //        << "\n";
   //}


inline void build_clusters_hploc_original(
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
    // Step 1: 计算全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i) {
        global_bbox.extend(bboxes[i]);
    }

    // Step 2: Morton编码排序（原始H-PLOC的关键点）
    std::vector<std::pair<uint32_t, size_t>> morton_indices;
    for (size_t i = 0; i < centers.size(); ++i) {
        uint32_t morton = compute_morton_code(centers[i], global_bbox);
        morton_indices.emplace_back(morton, i);
    }

    std::sort(morton_indices.begin(), morton_indices.end(),
        [](const auto& a, const auto& b) {
            return a.first < b.first; // 升序
        });

    // Step 3: 分组构建聚簇
    const size_t target_cluster_size = 32;
    std::vector<std::vector<size_t>> clusters;
    for (size_t i = 0; i < morton_indices.size(); i += target_cluster_size) {
        std::vector<size_t> cluster;
        for (size_t j = i; j < std::min(i + target_cluster_size, morton_indices.size()); ++j) {
            cluster.push_back(morton_indices[j].second);
        }
        clusters.push_back(std::move(cluster));
    }

    // Step 4: 构建局部BVH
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
        cluster_bvhs.push_back(std::move(local_bvh));
        precomputed_tris_clusters[i] = std::move(local_precomputed);
    }
    for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        const auto& root_bbox = cluster_bvhs[i].get_root().get_bbox();
        std::cout << "Cluster BVH " << i << " root bbox: min=("
            << root_bbox.min[0] << ", " << root_bbox.min[1] << ", " << root_bbox.min[2]
            << "), max=(" << root_bbox.max[0] << ", " << root_bbox.max[1] << ", " << root_bbox.max[2]
            << ")\n";
    }
    // Step 5: 构建顶层BVH
    std::vector<BBox> cluster_bbox_list(clusters.size());
    std::vector<Vec3> cluster_centers_list(clusters.size());
    for (size_t i = 0; i < clusters.size(); ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();
    }

    top_bvh = bvh::v2::DefaultBuilder<Node>::build(cluster_bbox_list, cluster_centers_list, config);
    cluster_bboxes = std::move(cluster_bbox_list);
    cluster_centers = std::move(cluster_centers_list);
}

inline void build_clusters_hploc_original1(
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
    // Step 1: 全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i) {
        global_bbox.extend(bboxes[i]);
    }

    // Step 2: Morton排序
    std::vector<std::pair<uint32_t, size_t>> morton_indices;
    for (size_t i = 0; i < centers.size(); ++i) {
        uint32_t morton = compute_morton_code(centers[i], global_bbox);
        morton_indices.emplace_back(morton, i);
    }
    std::sort(morton_indices.begin(), morton_indices.end());

    // Step 3: 分组
    const size_t target_cluster_size = 128;
    std::vector<std::vector<size_t>> clusters;
    for (size_t i = 0; i < morton_indices.size(); i += target_cluster_size) {
        std::vector<size_t> cluster;
        for (size_t j = i; j < std::min(i + target_cluster_size, morton_indices.size()); ++j) {
            cluster.push_back(morton_indices[j].second);
        }
        clusters.push_back(std::move(cluster));
    }

    // Step 4: 构建局部BVH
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
        //precomputed_tris_clusters[i] = std::move(local_precomputed);
        // 重排 PrecomputedTri 顺序以匹配 cluster_bvh.prim_ids
        std::vector<PrecomputedTri> reordered_precomputed(local_bvh.prim_ids.size());
        for (size_t j = 0; j < local_bvh.prim_ids.size(); ++j) {
            size_t original_idx = local_bvh.prim_ids[j];
            reordered_precomputed[j] = local_precomputed[original_idx];
        }
        precomputed_tris_clusters[i] = std::move(reordered_precomputed);

    }

    // Step 5: 构建顶层BVH
    std::vector<BBox> cluster_bbox_list(clusters.size());
    std::vector<Vec3> cluster_centers_list(clusters.size());
    for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();
    }

    top_bvh = bvh::v2::DefaultBuilder<Node>::build(cluster_bbox_list, cluster_centers_list, config);

    // ✅ 设置 top-level BVH 的 prim_ids 映射
    //top_bvh.prim_ids.resize(cluster_bvhs.size());
    //std::iota(top_bvh.prim_ids.begin(), top_bvh.prim_ids.end(), 0);  // 0,1,2,...

    // ✅ 输出调试信息
    std::cout << "[Top-Level BVH] total clusters: " << cluster_bvhs.size() << "\n";
    for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        const auto& root_bbox = cluster_bvhs[i].get_root().get_bbox();
        std::cout << "  Cluster[" << i << "] bbox: min=("
            << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2] << ")  max=("
            << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";
    }

    // 输出
    cluster_bboxes = std::move(cluster_bbox_list);
    cluster_centers = std::move(cluster_centers_list);
}


inline void build_clusters_with_score2(
    const std::vector<Tri>& tris,
    const std::vector<BBox>& bboxes,
    const std::vector<Vec3>& centers,
    const Vec3& p_view,
    const Vec3& view_dir,
    float alpha,
    std::vector<Bvh>& cluster_bvhs,
    std::vector<std::vector<PrecomputedTri>>& precomputed_tris_clusters,
    Bvh& top_bvh,
    std::vector<BBox>& cluster_bboxes,
    std::vector<Vec3>& cluster_centers,
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // 重置归一化范围
    global_min_score = std::numeric_limits<float>::max();
    global_max_score = std::numeric_limits<float>::lowest();

    // Step 1: 计算全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i) {
        global_bbox.extend(bboxes[i]);
    }

    float scene_radius = length(global_bbox.get_diagonal()) * 0.5f;
    const float eps = 1e-6f;

    // Step 2: 计算排序键值
    std::vector<std::tuple<float, size_t>> scored_indices; // <混合键, 原始索引>

    for (size_t i = 0; i < centers.size(); ++i) {
        const Vec3& c = centers[i];

    //    // 1. 计算到摄像机平面的距离（更准确）
        Vec3 to_center = c - p_view;
        float dist = std::abs(dot(to_center, view_dir));

    //    // 2. 计算视角方向贡献
        Vec3 dir_to_center = normalized(to_center);
        float dot_proj = std::max(0.0f, dot(dir_to_center, view_dir));

    //    // 3. 动态计算混合权重
        float adaptive_alpha = std::clamp(dist / (scene_radius + eps), 0.1f, 0.9f);
    //    std::cout << "adaptive_alpha：" << adaptive_alpha << std::endl;

    //    // 4. 计算原始分数
        float score = std::pow(dot_proj, adaptive_alpha) * std::pow(1.0f / (dist + eps), 1.0f - adaptive_alpha);
    //   
    //    // 更新 score 的全局最大最小值
        global_min_score = std::min(global_min_score, score);
        global_max_score = std::max(global_max_score, score);
      
    //    // 5. 计算Morton码
        uint32_t morton_code = compute_morton_code(c, global_bbox);

    //    // 6. 归一化并混合
        float norm_morton = normalize_morton(morton_code);
        float norm_score = normalize_score(score);
        float mixed_key = (1.0f - alpha) * norm_morton + alpha * norm_score;

        scored_indices.emplace_back(mixed_key, i);
    }

    //// Step 3: 按混合键排序（值越大越优先）
    std::sort(scored_indices.begin(), scored_indices.end(),
        [](const auto& a, const auto& b) {
            return std::get<0>(a) > std::get<0>(b); // 降序排序
        });
    /*for (int i = 0; i < std::min(10, (int)scored_indices.size()); ++i) {
        size_t idx = std::get<1>(scored_indices[i]);
        std::cout << "Rank " << i << ", Tri Index=" << idx << ", Center=("
            << centers[idx][0]<< ", " << centers[idx][1] << ", " << centers[idx][2] << ")\n";
    }*/
    // 调试输出：打印前10个三角形信息
    std::cout << "==== Top 10 Triangles by View-Weighted Priority ====\n";
    for (int i = 0; i < std::min(10, (int)scored_indices.size()); ++i) {
        size_t idx = std::get<1>(scored_indices[i]);
        float dist = norm(centers[idx] - p_view);
        std::cout << "Rank " << i << ": Dist=" << dist
            << ", Morton=" << normalize_morton(compute_morton_code(centers[idx], global_bbox))
            << ", Score=" << normalize_score(std::get<0>(scored_indices[i]))
            << "\n";
    }
   

    // Step 4: 动态聚簇划分
    const size_t target_cluster_size = 16;
    std::vector<std::vector<size_t>> clusters;
    std::vector<size_t> current_cluster;

    // 动态聚簇参数
    const float spatial_threshold = scene_radius * 0.05f; // 空间距离阈值
    const float dist_ratio_threshold = 1.5f;              // 距离变化阈值

    for (size_t i = 0; i < scored_indices.size(); ++i) {
        size_t tri_idx = std::get<1>(scored_indices[i]);

        if (!current_cluster.empty()) {
            size_t prev_idx = current_cluster.back();
            Vec3 prev_center = centers[prev_idx];
            Vec3 curr_center = centers[tri_idx];

            // 计算距离变化
            float dist_prev = norm(prev_center - p_view);
            float dist_curr = norm(curr_center - p_view);
            float dist_ratio = std::max(dist_prev / dist_curr, dist_curr / dist_prev);

            // 计算空间距离
            float spatial_dist = norm(prev_center - curr_center);

            // 决定是否分割簇
            bool should_split =
                (dist_ratio > dist_ratio_threshold) ||
                (spatial_dist > spatial_threshold) ||
                (current_cluster.size() >= target_cluster_size * 1.5);

            if (should_split) {
                clusters.push_back(std::move(current_cluster));
                current_cluster.clear();
            }
        }

        current_cluster.push_back(tri_idx);

        // 强制分割超大簇
        if (current_cluster.size() >= target_cluster_size * 2) {
            clusters.push_back(std::move(current_cluster));
            current_cluster.clear();
        }
    }

    if (!current_cluster.empty()) {
        clusters.push_back(std::move(current_cluster));
    }

   
    // Step 5: 为每个簇构建局部BVH
    cluster_bvhs.clear();
    precomputed_tris_clusters.clear();
    cluster_bvhs.reserve(clusters.size());
    precomputed_tris_clusters.resize(clusters.size());

    for (size_t i = 0; i < clusters.size(); ++i) {
        const auto& cluster = clusters[i];
        std::vector<BBox> local_bboxes;
        std::vector<Vec3> local_centers;
        std::vector<PrecomputedTri> local_precomputed;

        local_bboxes.reserve(cluster.size());
        local_centers.reserve(cluster.size());
        local_precomputed.reserve(cluster.size());

        for (size_t tri_idx : cluster) {
            BBox b = bboxes[tri_idx];
            // 修正 z 方向厚度太小导致 AABB miss 的问题
            if (std::abs(b.max[2] - b.min[2]) < 1e-4f) {
                b.min[2] -= 0.01f;
                b.max[2] += 0.01f;
            }
            if (tri_idx == 24) {
                const Tri& t = tris[tri_idx];
                std::cout << ">>> Tri 24 vertices:\n";
                std::cout << "v0 = (" << t.p0[0] << ", " << t.p0[1] << ", " << t.p0[2] << ")\n";
                std::cout << "v1 = (" << t.p1[0] << ", " << t.p1[1] << ", " << t.p1[2] << ")\n";
                std::cout << "v2 = (" << t.p2[0] << ", " << t.p2[1] << ", " << t.p2[2] << ")\n";
            }
            /*local_bboxes.push_back(bboxes[tri_idx]);*/
            local_bboxes.push_back(b);
            local_centers.push_back(centers[tri_idx]);
            local_precomputed.push_back(PrecomputedTri(tris[tri_idx]));
        }

        // 构建簇的BVH
        auto local_bvh = bvh::v2::DefaultBuilder<Node>::build(local_bboxes, local_centers, config);
        cluster_bvhs.push_back(std::move(local_bvh));
        precomputed_tris_clusters[i] = std::move(local_precomputed);

        // 调试输出：簇距离信息
        Vec3 cluster_center = { 0,0,0 };
        for (const auto& c : local_centers) {
            cluster_center = cluster_center + c;
        }
        cluster_center = cluster_center * (1.0f / local_centers.size());
        float cluster_dist = norm(cluster_center - p_view);
        /*  std::cout << "Cluster " << i << ": Size=" << cluster.size()
              << ", Avg Dist=" << cluster_dist << "\n";*/
    }
   /* for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        const auto& root_bbox = cluster_bvhs[i].get_root().get_bbox();
        std::cout << "Cluster BVH " << i << " root bbox: min=("
            << root_bbox.min[0] << ", " << root_bbox.min[1] << ", " << root_bbox.min[2]
            << "), max=(" << root_bbox.max[0] << ", " << root_bbox.max[1] << ", " << root_bbox.max[2]
            << ")\n"; 
    }*/
   /* for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        const auto& bbox = cluster_bvhs[i].get_root().get_bbox();
        if (bbox.max[2] > 5.0f) {
            std::cout << "High Z Cluster " << i << " z=" << bbox.max[2] << "\n";
        }
    }*/


    // Step 6: 构建顶层BVH（使用视角加权）
    std::vector<BBox> cluster_bbox_list(clusters.size());
    std::vector<Vec3> cluster_centers_list(clusters.size());
    std::vector<float> cluster_weights(clusters.size());

    //// 计算簇权重（距离视点越近权重越高）
    for (size_t i = 0; i < clusters.size(); ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();

        float dist = norm(cluster_centers_list[i] - p_view);
        cluster_weights[i] = 1.0f / (dist + eps);
    }
    for (int i = 0; i < clusters[20].size(); ++i) {
        std::cout << "cluster 20 tri: " << clusters[20][i] << "\n";
    }
    bool found = false;
    for (size_t i = 0; i < clusters.size(); ++i) {
        for (size_t tri_idx : clusters[i]) {
            if (tri_idx == 24) {
                std::cout << "primitive 24 is in cluster " << i << "\n";
                found = true;
            }
        }
    }
    if (!found) {
        std::cout << "❌ primitive 24 is not in any cluster in origin version!\n";
    }
   
    
    BBox root_bbox = cluster_bvhs[434].get_root().get_bbox();
    Vec3 tri_center = centers[24];
    std::cout << "Cluster 434 BBox: min=(" << root_bbox.min[0] << ", " << root_bbox.min[1] << ", " << root_bbox.min[2]
        << "), max=(" << root_bbox.max[0] << ", " << root_bbox.max[1] << ", " << root_bbox.max[2] << ")\n";
    std::cout << "Tri 24 center: (" << tri_center[0] << ", " << tri_center[1] << ", " << tri_center[2] << ")\n";
    //// 按权重排序簇（权重高的在前）
    std::vector<size_t> cluster_indices(clusters.size());
    for (size_t i = 0; i < clusters.size(); ++i) cluster_indices[i] = i;

    std::sort(cluster_indices.begin(), cluster_indices.end(),
        [&](size_t a, size_t b) {
            return cluster_weights[a] > cluster_weights[b];
        });

    //// 重新排序簇数据
    std::vector<BBox> sorted_bbox_list(clusters.size());
    std::vector<Vec3> sorted_centers_list(clusters.size());
    for (size_t i = 0; i < clusters.size(); ++i) {
        sorted_bbox_list[i] = cluster_bbox_list[cluster_indices[i]];
        sorted_centers_list[i] = cluster_centers_list[cluster_indices[i]];
    }

    // 使用排序后的簇构建顶层BVH
    top_bvh = bvh::v2::DefaultBuilder<Node>::build(sorted_bbox_list, sorted_centers_list, config);

    // 保存结果
    cluster_bboxes = std::move(sorted_bbox_list);
    cluster_centers = std::move(sorted_centers_list);

    // 调试输出：顶层BVH簇顺序
    std::cout << "\n==== Top-Level BVH Cluster Order ====\n";
    for (size_t i = 0; i < std::min(20, (int)clusters.size()); ++i) {
        float dist = norm(cluster_centers[i] - p_view);
        std::cout << "Top Cluster " << i << ": Dist=" << dist
            << ", Weight=" << cluster_weights[cluster_indices[i]] << "\n";
    }
}
//没用deepseek修改之前的一版加视角
inline void build_clusters_with_score_origin(
    const std::vector<Tri>& tris,
    const std::vector<BBox>& bboxes,
    const std::vector<Vec3>& centers,
    const Vec3& p_view,
    const Vec3& view_dir,
    float alpha,
    std::vector<Bvh>& cluster_bvhs,
    std::vector<std::vector<PrecomputedTri>>& precomputed_tris_clusters,
    Bvh& top_bvh,
    std::vector<BBox>& cluster_bboxes,
    std::vector<Vec3>& cluster_centers,
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // Step 1: 计算全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i)
        global_bbox.extend(bboxes[i]);

    // Step 2: Morton + 视角打分排序
    const float eps = 1e-6f;
    std::vector<std::tuple<uint32_t, float, size_t>> morton_scored_indices;

    for (size_t i = 0; i < centers.size(); ++i) {
        Vec3 c = centers[i];

        float dot_proj = std::max(0.f, dot(normalized(c), view_dir)); // 与视角方向的夹角
        float dist = norm(c - p_view);                                // 到视点距离

        float score = std::pow(dot_proj, alpha) * std::pow(1.f / (dist + eps), 1.f - alpha);
        uint32_t morton_code = compute_morton_code(c, global_bbox);

        morton_scored_indices.emplace_back(morton_code, score, i);
    }

    std::sort(morton_scored_indices.begin(), morton_scored_indices.end(),
        [](const auto& a, const auto& b) {
            if (std::get<0>(a) != std::get<0>(b))
                return std::get<0>(a) < std::get<0>(b);  // Morton 优先
            return std::get<1>(a) > std::get<1>(b);      // 分数高优先
        });

    // Step 3: 按排序生成局部数据
    std::vector<BBox> sorted_bboxes(tris.size());
    std::vector<Vec3> sorted_centers(tris.size());
    for (size_t i = 0; i < morton_scored_indices.size(); ++i) {
        size_t tri_idx = std::get<2>(morton_scored_indices[i]);
        sorted_bboxes[i] = bboxes[tri_idx];
        sorted_centers[i] = centers[tri_idx];
    }

    // Step 4: 聚簇划分
    const size_t cluster_size = 32;
    size_t num_clusters = (tris.size() + cluster_size - 1) / cluster_size;
    cluster_bvhs.reserve(num_clusters);
    precomputed_tris_clusters.resize(num_clusters);

    for (size_t i = 0; i < num_clusters; ++i) {
        size_t begin = i * cluster_size;
        size_t end = std::min((i + 1) * cluster_size, tris.size());

        std::vector<BBox> local_bboxes(end - begin);
        std::vector<Vec3> local_centers(end - begin);
        std::vector<PrecomputedTri> local_precomputed(end - begin);

        for (size_t j = begin; j < end; ++j) {
            size_t tri_id = std::get<2>(morton_scored_indices[j]);
            local_bboxes[j - begin] = bboxes[tri_id];
            local_centers[j - begin] = centers[tri_id];
            local_precomputed[j - begin] = PrecomputedTri(tris[tri_id]);
        }

        auto local_bvh = bvh::v2::DefaultBuilder<Node>::build(local_bboxes, local_centers, config);
        cluster_bvhs.push_back(std::move(local_bvh));
        precomputed_tris_clusters[i] = std::move(local_precomputed);
    }

    // Step 5: 构建顶层 BVH
    std::vector<BBox> cluster_bbox_list(num_clusters);
    std::vector<Vec3> cluster_centers_list(num_clusters);
    for (size_t i = 0; i < num_clusters; ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();
    }

    cluster_bboxes = std::move(cluster_bbox_list);
    cluster_centers = std::move(cluster_centers_list);
}

inline float compute_view_distance_score(
    const Vec3& center,
    const Vec3& p_view,
    const Vec3& view_dir,
    float view_weight = 0.7f)
{
    Vec3 to_center = center - p_view;
    float dist = length(to_center);
    if (dist < 1e-4f) dist = 1e-4f;

    float dot_score = dot(normalize(to_center), view_dir); // [-1,1]
    dot_score = std::max(0.0f, dot_score); // 只保留前方投影分量

    float inv_dist = 1.0f / dist;

    return view_weight * dot_score + (1.0f - view_weight) * inv_dist;
}
//前面出问题后面修复了一版用deepseek
inline void build_clusters_with_score_fixed(
    const std::vector<Tri>& tris,
    const std::vector<BBox>& bboxes,
    const std::vector<Vec3>& centers,
    const Vec3& p_view,
    const Vec3& view_dir,
    float alpha,
    std::vector<Bvh>& cluster_bvhs,
    std::vector<std::vector<PrecomputedTri>>& precomputed_tris_clusters,
    Bvh& top_bvh,
    std::vector<BBox>& cluster_bboxes,
    std::vector<Vec3>& cluster_centers,
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // Step 1: 计算全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i)
        global_bbox.extend(bboxes[i]);

    // Step 2: 安全评分计算（避免归一化）
    const float eps = 1e-6f;
    std::vector<std::pair<uint32_t, size_t>> sorted_indices; // <Morton码, 原始索引>
    std::vector<float> scores; // 单独存储分数

    for (size_t i = 0; i < centers.size(); ++i) {
        Vec3 c = centers[i];
        Vec3 to_center = c - p_view;

        // 安全距离计算
        float dist = std::max(0.01f, length(to_center)); // 避免过近

        // 安全视角分数
        //float dot_proj = std::max(0.1f, dot(normalized(to_center), view_dir)); // 避免0
        //float score = dot_proj / dist; // 简化但有效的评分
        float score = compute_view_distance_score(centers[i], p_view, view_dir, 0.7f);

        scores.push_back(score);
        uint32_t morton_code = compute_morton_code(c, global_bbox);
        sorted_indices.emplace_back(morton_code, i);
    }

    // Step 3: 双键排序（保持空间连续性）
    std::sort(sorted_indices.begin(), sorted_indices.end(),
        [&](const auto& a, const auto& b) {
            // 主要按Morton码分组
            if (a.first != b.first)
                return a.first < b.first;

            // 同组内按视角分数排序
            return scores[a.second] > scores[b.second];
        });

    // Step 4: 固定大小聚簇（安全可靠）
    const size_t cluster_size = 32;
    size_t num_clusters = (tris.size() + cluster_size - 1) / cluster_size;
    cluster_bvhs.clear();
    precomputed_tris_clusters.clear();
    cluster_bvhs.reserve(num_clusters);
    precomputed_tris_clusters.resize(num_clusters);

    // Step 5: 簇内局部排序（增强空间连续性）
    for (size_t i = 0; i < num_clusters; ++i) {
        size_t begin = i * cluster_size;
        size_t end = std::min((i + 1) * cluster_size, tris.size());

        // 提取当前簇的三角形
        std::vector<size_t> cluster_indices;
        for (size_t j = begin; j < end; ++j) {
            cluster_indices.push_back(sorted_indices[j].second);
        }

        // 簇内按Morton码重新排序
        std::sort(cluster_indices.begin(), cluster_indices.end(),
            [&](size_t a, size_t b) {
                return compute_morton_code(centers[a], global_bbox) <
                    compute_morton_code(centers[b], global_bbox);
            });

        // 构建簇BVH
        std::vector<BBox> local_bboxes(end - begin);
        std::vector<Vec3> local_centers(end - begin);
        std::vector<PrecomputedTri> local_precomputed(end - begin);

        for (size_t j = 0; j < cluster_indices.size(); ++j) {
            size_t tri_id = cluster_indices[j];
            local_bboxes[j] = bboxes[tri_id];
            local_centers[j] = centers[tri_id];
            local_precomputed[j] = PrecomputedTri(tris[tri_id]);
        }

        auto local_bvh = bvh::v2::DefaultBuilder<Node>::build(local_bboxes, local_centers, config);
        cluster_bvhs.push_back(std::move(local_bvh));
        precomputed_tris_clusters[i] = std::move(local_precomputed);
    }

    // Step 6: 安全构建顶层BVH（保持空间顺序）
    std::vector<BBox> cluster_bbox_list(num_clusters);
    std::vector<Vec3> cluster_centers_list(num_clusters);

    // 计算簇中心并生成Morton码
    std::vector<uint32_t> top_morton_codes(num_clusters);
    for (size_t i = 0; i < num_clusters; ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();
        top_morton_codes[i] = compute_morton_code(cluster_centers_list[i], global_bbox);
    }

    // 按Morton码排序簇
    std::vector<size_t> sorted_cluster_indices(num_clusters);
    std::iota(sorted_cluster_indices.begin(), sorted_cluster_indices.end(), 0);
    std::sort(sorted_cluster_indices.begin(), sorted_cluster_indices.end(),
        [&](size_t a, size_t b) {
            return top_morton_codes[a] < top_morton_codes[b];
        });

    // 应用排序
    std::vector<BBox> sorted_bbox_list(num_clusters);
    std::vector<Vec3> sorted_centers_list(num_clusters);
    for (size_t i = 0; i < num_clusters; ++i) {
        sorted_bbox_list[i] = cluster_bbox_list[sorted_cluster_indices[i]];
        sorted_centers_list[i] = cluster_centers_list[sorted_cluster_indices[i]];
    }

    // 构建顶层BVH
    top_bvh = bvh::v2::DefaultBuilder<Node>::build(sorted_bbox_list, sorted_centers_list, config);

    // 保存结果
    cluster_bboxes = std::move(sorted_bbox_list);
    cluster_centers = std::move(sorted_centers_list);
}


inline void build_morton_fast_bvh(
    const std::vector<Tri>& tris,
    const std::vector<BBox>& bboxes,
    const std::vector<Vec3>& centers,
    std::vector<PrecomputedTri>& precomputed_tris,
    Bvh& bvh,
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // Step 1: 全局包围盒
    BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i) {
        global_bbox.extend(bboxes[i]);
    }

    // Step 2: Morton排序
    std::vector<std::pair<uint32_t, size_t>> morton_indices;
    for (size_t i = 0; i < centers.size(); ++i) {
        uint32_t morton = compute_morton_code(centers[i], global_bbox);
        morton_indices.emplace_back(morton, i);
    }
    std::sort(morton_indices.begin(), morton_indices.end());

    // Step 3: 重新排序后的数据
    std::vector<BBox> reordered_bboxes;
    std::vector<Vec3> reordered_centers;
    precomputed_tris.clear();

    for (const auto& [morton, idx] : morton_indices) {
        reordered_bboxes.push_back(bboxes[idx]);
        reordered_centers.push_back(centers[idx]);
        precomputed_tris.push_back(PrecomputedTri(tris[idx]));
    }

    // Step 4: 构建BVH（直接构建，无簇划分）
    bvh = bvh::v2::DefaultBuilder<Node>::build(reordered_bboxes, reordered_centers, config);

    // ✅ 输出调试信息
    std::cout << "[Morton-Fast BVH] total primitives: " << precomputed_tris.size() << "\n";
    const auto& root_bbox = bvh.get_root().get_bbox();
    std::cout << "  Root bbox: min=(" << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
        << ")  max=(" << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";

    // Step 5: 重排 PrecomputedTri 以匹配 bvh.prim_ids 顺序
    std::vector<PrecomputedTri> reordered_final(bvh.prim_ids.size());
    for (size_t i = 0; i < bvh.prim_ids.size(); ++i) {
        reordered_final[i] = precomputed_tris[bvh.prim_ids[i]];
    }
    precomputed_tris = std::move(reordered_final);
    /*for (size_t i = 0; i < bvh.nodes.size(); ++i) {
        const auto& node = bvh.nodes[i];
        const auto& bbox = node.get_bbox();
        std::cout << "Node[" << i << "] bbox: min=("
            << bbox.min[0] << "," << bbox.min[1] << "," << bbox.min[2] << ") max=("
            << bbox.max[0] << "," << bbox.max[1] << "," << bbox.max[2] << ")\n";
    }*/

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
    std::vector<size_t>& cluster_index_map,        // 原始 cluster idx -> cluster_bvhs idx
    std::vector<size_t>& top_bvh_leaf_to_cluster,  // top_bvh 叶子索引 -> 原始 cluster idx
    const bvh::v2::DefaultBuilder<Node>::Config& config)
{
    // Step 1: 2D法线方向聚类
    auto cluster_by_normals_2d = [](const std::vector<Tri>& tris, int theta_bins, int phi_bins) {
        int cluster_count = theta_bins * phi_bins;
        std::vector<std::vector<size_t>> clusters(cluster_count);

        for (size_t i = 0; i < tris.size(); ++i) {
            const auto& tri = tris[i];
            auto e1 = tri.p1 - tri.p0;
            auto e2 = tri.p2 - tri.p0;
            auto normal = bvh::v2::normalize<float, 3>(bvh::v2::cross(e1, e2));

            float theta = std::acos(std::clamp(normal[2], -1.0f, 1.0f));           // [0, π]
            float phi = std::atan2(normal[1], normal[0]);                          // [-π, π]
            if (phi < 0) phi += 2 * M_PI;                                          // [0, 2π]

            int theta_idx = std::min(int(theta / M_PI * theta_bins), theta_bins - 1);
            int phi_idx = std::min(int(phi / (2 * M_PI) * phi_bins), phi_bins - 1);

            int idx = theta_idx * phi_bins + phi_idx;
            clusters[idx].push_back(i);
        }
        return clusters;
    };

    int theta_bins = 4;
    int phi_bins = 4;
    std::vector<std::vector<size_t>> clusters = cluster_by_normals_2d(tris, theta_bins, phi_bins);

    // Step 2: 构建局部 cluster BVHs
    cluster_bvhs.clear();
    precomputed_tris_clusters.clear();
    cluster_bvhs.reserve(clusters.size());
    cluster_index_map.assign(clusters.size(), size_t(-1));
    top_bvh_leaf_to_cluster.clear();

    for (size_t i = 0; i < clusters.size(); ++i) {
        const auto& cluster = clusters[i];
        if (cluster.empty()) continue;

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

        cluster_index_map[i] = cluster_bvhs.size();
        cluster_bvhs.push_back(std::move(local_bvh));
        top_bvh_leaf_to_cluster.push_back(i);

        std::vector<PrecomputedTri> reordered_precomputed(cluster_bvhs.back().prim_ids.size());
        for (size_t j = 0; j < cluster_bvhs.back().prim_ids.size(); ++j) {
            size_t original_idx = cluster_bvhs.back().prim_ids[j];
            reordered_precomputed[j] = local_precomputed[original_idx];
        }
        precomputed_tris_clusters.push_back(std::move(reordered_precomputed));
    }

    // Step 3: 构建 top-level BVH
    std::vector<BBox> cluster_bbox_list(cluster_bvhs.size());
    std::vector<Vec3> cluster_centers_list(cluster_bvhs.size());
    for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        cluster_bbox_list[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers_list[i] = cluster_bbox_list[i].get_center();
    }
    top_bvh = bvh::v2::DefaultBuilder<Node>::build(cluster_bbox_list, cluster_centers_list, config);

    // Step 4: 输出调试
    std::cout << "[Top-Level BVH] total clusters: " << cluster_bvhs.size() << "\n";
    for (size_t i = 0; i < cluster_bvhs.size(); ++i) {
        const auto& root_bbox = cluster_bvhs[i].get_root().get_bbox();
        std::cout << "  Cluster[" << i << "] bbox: min=("
            << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << ")  max=("
            << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";
    }

    // Step 5: 返回 cluster 空间信息
    cluster_bboxes = std::move(cluster_bbox_list);
    cluster_centers = std::move(cluster_centers_list);
}

    inline uint16_t encode_normal(const Vec3& normal) {
        // theta [0, pi], 5 bits -> 0..31
        uint16_t theta = static_cast<uint16_t>((std::acos(std::clamp(normal[2], -1.0f, 1.0f)) / M_PI) * 31);
        // phi [0, 2pi], 5 bits -> 0..31
        float phi_raw = std::atan2(normal[1], normal[0]);
        if (phi_raw < 0) phi_raw += 2 * M_PI;
        uint16_t phi = static_cast<uint16_t>((phi_raw / (2 * M_PI)) * 31);

        return (theta << 5) | phi; // 10 bits
    }

    inline void build_morton_normal_fast_bvh(
        const std::vector<Tri>& tris,
        const std::vector<BBox>& bboxes,
        const std::vector<Vec3>& centers,
        std::vector<PrecomputedTri>& precomputed_tris,
        Bvh& bvh,
        const bvh::v2::DefaultBuilder<Node>::Config& config)
    {
        // Step 1: 计算全局包围盒
        BBox global_bbox = bboxes[0];
        for (size_t i = 1; i < bboxes.size(); ++i) {
            global_bbox.extend(bboxes[i]);
        }

        // Step 2: 计算 morton_code 和 normal_code
        std::vector<uint32_t> morton_codes(tris.size());
        std::vector<uint16_t> normal_codes(tris.size());
        std::vector<size_t> indices(tris.size());

        for (size_t i = 0; i < tris.size(); ++i) {
            morton_codes[i] = compute_morton_code(centers[i], global_bbox);

            Vec3 e1 = tris[i].p1 - tris[i].p0;
            Vec3 e2 = tris[i].p2 - tris[i].p0;
            Vec3 normal = bvh::v2::normalize<float, 3>(bvh::v2::cross(e1, e2));
            normal_codes[i] = encode_normal(normal);

            indices[i] = i; // 初始化索引
        }

        // ✅ Step 3: 先按 normal_code 排序（方向聚合）
        std::stable_sort(indices.begin(), indices.end(),
            [&](size_t a, size_t b) {
                return normal_codes[a] < normal_codes[b];
            });

        // ✅ Step 4: 再按 morton_code 稳定排序（空间局部性）
        std::stable_sort(indices.begin(), indices.end(),
            [&](size_t a, size_t b) {
                return morton_codes[a] < morton_codes[b];
            });

        // Step 5: 重排数据
        std::vector<BBox> reordered_bboxes;
        std::vector<Vec3> reordered_centers;
        precomputed_tris.clear();

        reordered_bboxes.reserve(tris.size());
        reordered_centers.reserve(tris.size());
        precomputed_tris.reserve(tris.size());

        for (size_t idx : indices) {
            reordered_bboxes.push_back(bboxes[idx]);
            reordered_centers.push_back(centers[idx]);
            precomputed_tris.push_back(PrecomputedTri(tris[idx]));
        }

        // Step 6: 构建 BVH
        bvh = bvh::v2::DefaultBuilder<Node>::build(reordered_bboxes, reordered_centers, config);

        // Step 7: 按 BVH 顺序重排 precomputed_tris
        std::vector<PrecomputedTri> reordered_final(bvh.prim_ids.size());
        for (size_t i = 0; i < bvh.prim_ids.size(); ++i) {
            reordered_final[i] = precomputed_tris[bvh.prim_ids[i]];
        }
        precomputed_tris = std::move(reordered_final);

        // Step 8: 输出调试信息
        std::cout << "[Morton→Normal BVH] total primitives: " << precomputed_tris.size() << "\n";
        const auto& root_bbox = bvh.get_root().get_bbox();
        std::cout << "  Root bbox: min=(" << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << ")  max=(" << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";

        for (size_t i = 0; i < bvh.nodes.size(); ++i) {
            const auto& node = bvh.nodes[i];
            const auto& bbox = node.get_bbox();
           /* std::cout << "Node[" << i << "] bbox: min=("
                << bbox.min[0] << "," << bbox.min[1] << "," << bbox.min[2] << ") max=("
                << bbox.max[0] << "," << bbox.max[1] << "," << bbox.max[2] << ")\n";*/
        }

    }

    inline float triangle_area(const Tri& tri) {
        Vec3 e1 = tri.p1 - tri.p0;
        Vec3 e2 = tri.p2 - tri.p0;
        Vec3 cross = bvh::v2::cross(e1, e2);
        float area = 0.5f * bvh::v2::length(cross);
        return area;
    }

    inline void build_morton_normal_area_bvh(
        const std::vector<Tri>& tris,
        const std::vector<BBox>& bboxes,
        const std::vector<Vec3>& centers,
        std::vector<PrecomputedTri>& precomputed_tris,
        Bvh& bvh,
        const bvh::v2::DefaultBuilder<Node>::Config& config)
    {
        // 1. 计算全局包围盒
        BBox global_bbox = bboxes[0];
        for (size_t i = 1; i < bboxes.size(); ++i) {
            global_bbox.extend(bboxes[i]);
        }

        // 2. 计算 Morton, Normal, Area 编码
        std::vector<uint32_t> morton_codes(tris.size());
        std::vector<uint16_t> normal_codes(tris.size());
        std::vector<float> areas(tris.size());
        std::vector<size_t> indices(tris.size());

        uint32_t max_morton = 0;
        uint16_t max_normal = 0;
        float max_area = 0.f;

        for (size_t i = 0; i < tris.size(); ++i) {
            morton_codes[i] = compute_morton_code(centers[i], global_bbox);

            Vec3 e1 = tris[i].p1 - tris[i].p0;
            Vec3 e2 = tris[i].p2 - tris[i].p0;
            Vec3 normal = bvh::v2::normalize<float, 3>(bvh::v2::cross(e1, e2));
            normal_codes[i] = encode_normal(normal);

            float area = triangle_area(tris[i]);
            areas[i] = area;

            if (morton_codes[i] > max_morton) max_morton = morton_codes[i];
            if (normal_codes[i] > max_normal) max_normal = normal_codes[i];
            if (area > max_area) max_area = area;

            indices[i] = i;
        }

        // 3. 归一化权重，并加权排序
        float alpha = 0.5f; // Morton权重
        float beta = 0.0f;  // Normal权重
        float gamma = 0.5f; // Area权重，可以调节试验

        std::stable_sort(indices.begin(), indices.end(), [&](size_t a, size_t b) {
            float key_a = alpha * (float(morton_codes[a]) / max_morton)
                + beta * (float(normal_codes[a]) / max_normal)
                + gamma * (areas[a] / max_area);
            float key_b = alpha * (float(morton_codes[b]) / max_morton)
                + beta * (float(normal_codes[b]) / max_normal)
                + gamma * (areas[b] / max_area);
            return key_a < key_b;
            });

        // 4. 重排数据，构建BVH...
        std::vector<BBox> reordered_bboxes;
        std::vector<Vec3> reordered_centers;
        precomputed_tris.clear();

        reordered_bboxes.reserve(tris.size());
        reordered_centers.reserve(tris.size());
        precomputed_tris.reserve(tris.size());

        for (size_t idx : indices) {
            reordered_bboxes.push_back(bboxes[idx]);
            reordered_centers.push_back(centers[idx]);
            precomputed_tris.push_back(PrecomputedTri(tris[idx]));
        }

        bvh = bvh::v2::DefaultBuilder<Node>::build(reordered_bboxes, reordered_centers, config);

        // 5. 重排 precomputed_tris
        std::vector<PrecomputedTri> reordered_final(bvh.prim_ids.size());
        for (size_t i = 0; i < bvh.prim_ids.size(); ++i) {
            reordered_final[i] = precomputed_tris[bvh.prim_ids[i]];
        }
        precomputed_tris = std::move(reordered_final);

        // 6. 输出调试
        std::cout << "[Morton+Normal+Area BVH] total primitives: " << precomputed_tris.size() << "\n";
        const auto& root_bbox = bvh.get_root().get_bbox();
        std::cout << "  Root bbox: min=(" << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << ")  max=(" << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";
    }

    //全局dfs
    inline void build_dfs_bvh(
        const std::vector<Tri>& tris,
        const std::vector<BBox>& bboxes,
        const std::vector<Vec3>& centers,
        std::vector<PrecomputedTri>& precomputed_tris,
        Bvh& bvh,
        const bvh::v2::DefaultBuilder<Node>::Config& config)
    {
        // Step 1: 调用之前写好的函数得到 DFS 排序
        std::vector<size_t> sorted = dfs_geometric_sort(tris);

        // Step 2: 重排数据
        std::vector<BBox> reordered_bboxes;
        std::vector<Vec3> reordered_centers;
        precomputed_tris.clear();

        reordered_bboxes.reserve(tris.size());
        reordered_centers.reserve(tris.size());
        precomputed_tris.reserve(tris.size());

        for (size_t idx : sorted) {
            reordered_bboxes.push_back(bboxes[idx]);
            reordered_centers.push_back(centers[idx]);
            precomputed_tris.push_back(PrecomputedTri(tris[idx]));
        }

        // Step 3: 构建 BVH
        bvh = bvh::v2::DefaultBuilder<Node>::build(reordered_bboxes, reordered_centers, config);

        // 输出调试信息
        std::cout << "[DFS-BVH] total primitives: " << precomputed_tris.size() << "\n";
        const auto& root_bbox = bvh.get_root().get_bbox();
        std::cout << "  Root bbox: min=(" << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << ")  max=(" << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";

        // Step 4: 重排 PrecomputedTri 以匹配 prim_ids 顺序
        std::vector<PrecomputedTri> reordered_final(bvh.prim_ids.size());
        for (size_t i = 0; i < bvh.prim_ids.size(); ++i) {
            reordered_final[i] = precomputed_tris[bvh.prim_ids[i]];
        }
        precomputed_tris = std::move(reordered_final);
    }

    //块内Morton+局部dfs   这个是新的
    inline void build_semantic_morton_dfs_bvh(
        const std::vector<Tri>& tris,
        const std::vector<BBox>& bboxes,
        const std::vector<Vec3>& centers,
        std::vector<PrecomputedTri>& precomputed_tris,
        Bvh& bvh,
        const bvh::v2::DefaultBuilder<Node>::Config& config,
        int blocks_x = 10, int blocks_y = 10 // 可选：语义块划分数
    ) {
        std::vector<Vec3>  normals;
        for (const auto& tri : tris) {
            normals.push_back(normalize(cross(tri.p1 - tri.p0, tri.p2 - tri.p0)));
        }
        // Step 1: 语义分块 + Morton 编码 + 块内 DFS 排序
        //std::vector<size_t> sorted = tx_aware_morton_clustered_sort(centers, normals, tx_pos, tx_dir );
         //这个是1000条射线标准测试
        /*std::vector<size_t> sorted = tx_weighted_morton_dfs_sort(
        tris, centers,Vec3(10.0f, 10.0f, 5.0f),Vec3(1.0f, 2.0f, 0.1f),128
            );*/
         /*std::vector<size_t> sorted = tx_weighted_morton_dfs_sort(
            tris, centers,Vec3(10.0f, 5.0f, 1.5f),Vec3(-0.2f, 0.9f, 0.05f), 256
                );*/
         //generate_complete_school_scene1=256
        //generate_complete_school_scene2=260
        /*std::vector<size_t> sorted = tx_weighted_morton_dfs_sort(
            tris, centers, Vec3(2.0f, 5.0f, 1.8f), Vec3(0.3f, -0.95f, 0.07f), 256
        );*/
         /*std::vector<size_t> sorted = tx_weighted_morton_dfs_sort(
             tris, centers, Vec3(120.0f, 80.0f, 95.0f), Vec3(-0.75f, -0.55f, -0.35f),256
         );*/
        std::vector<size_t> sorted = tx_weighted_morton_dfs_sort(
            tris, centers, Vec3(-12.0f, -8.0f, 2.5f), Vec3(0.92f, 0.32f, 0.18f), 256
        );
        // Step 2: 重排数据
        std::vector<BBox> reordered_bboxes;
        std::vector<Vec3> reordered_centers;
        precomputed_tris.clear();

        reordered_bboxes.reserve(tris.size());
        reordered_centers.reserve(tris.size());
        precomputed_tris.reserve(tris.size());
        for (size_t idx : sorted) {
            reordered_bboxes.push_back(bboxes[idx]);
            reordered_centers.push_back(centers[idx]);
            precomputed_tris.push_back(PrecomputedTri(tris[idx]));
        }

        // Step 3: 构建 BVH
        bvh = bvh::v2::DefaultBuilder<Node>::build(reordered_bboxes, reordered_centers, config);
        // Step 4: 输出调试信息
        std::cout << "[Semantic-DFS-BVH] total primitives: " << precomputed_tris.size() << "\n";
        const auto& root_bbox = bvh.get_root().get_bbox();
        std::cout << "  Root bbox: min=(" << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << ")  max=(" << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";
        // Step 5: 按 prim_ids 重排 PrecomputedTri（保持与 BVH 一致）
        std::vector<PrecomputedTri> reordered_final(bvh.prim_ids.size());
        for (size_t i = 0; i < bvh.prim_ids.size(); ++i) {
            reordered_final[i] = precomputed_tris[bvh.prim_ids[i]];
        }
        precomputed_tris = std::move(reordered_final);
    }

    //这个效果差一点
    inline void build_semantic_tx_dfs_bvh(
        const std::vector<Tri>& tris,
        const std::vector<BBox>& bboxes,
        const std::vector<Vec3>& centers,
        std::vector<PrecomputedTri>& precomputed_tris,
        Bvh& bvh,
        const bvh::v2::DefaultBuilder<Node>::Config& config,
        const Vec3& tx_pos,
        const Vec3& tx_dir
    ) {
        std::vector<Vec3> normals;
        for (const auto& tri : tris) {
            normals.push_back(normalize(cross(tri.p1 - tri.p0, tri.p2 - tri.p0)));
        }
        std::vector<size_t> sorted = tx_aware_morton_dfs_sort(tris, centers, normals, tx_pos, tx_dir);

        // 重排数据
        std::vector<BBox> reordered_bboxes;
        std::vector<Vec3> reordered_centers;
        precomputed_tris.clear();

        reordered_bboxes.reserve(tris.size());
        reordered_centers.reserve(tris.size());
        precomputed_tris.reserve(tris.size());

        for (size_t idx : sorted) {
            reordered_bboxes.push_back(bboxes[idx]);
            reordered_centers.push_back(centers[idx]);
            precomputed_tris.push_back(PrecomputedTri(tris[idx]));
        }

        bvh = bvh::v2::DefaultBuilder<Node>::build(reordered_bboxes, reordered_centers, config);

        std::cout << "[TX-DFS-BVH] total primitives: " << precomputed_tris.size() << "\n";
        const auto& root_bbox = bvh.get_root().get_bbox();
        std::cout << "  Root bbox: min=(" << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << ")  max=(" << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2] << ")\n";

        // 最终按 prim_ids 重排
        std::vector<PrecomputedTri> reordered_final(bvh.prim_ids.size());
        for (size_t i = 0; i < bvh.prim_ids.size(); ++i) {
            reordered_final[i] = precomputed_tris[bvh.prim_ids[i]];
        }
        precomputed_tris = std::move(reordered_final);
    }
