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
#include "bvh/v2/UH-PLOC.h"
#include "bvh/v2/bvh_stats.h"
#include "bvh/v2/bvh_overlap_eval.h"
#include "bvh/v2/lbvh.h"
#include "bvh/v2/common_types.h"
#include <chrono>  // 用于时间测量
#include <iostream>
#include <sstream>
#include <iomanip>
#include <random>
#include <thread>
#include <mutex>
// 全局用于归一化的变量
static float global_min_morton = std::numeric_limits<float>::max();
static float global_max_morton = std::numeric_limits<float>::lowest();
static float global_min_score = std::numeric_limits<float>::max();
static float global_max_score = std::numeric_limits<float>::lowest();

int main2() {
    // This is the original data, which may come in some other data type/structure.
    std::vector<Tri> tris;
    // 生成立方体模型（12个三角面片）
    /*tris = generate_school_scene_8000_optimized();*/
    tris = generate_classroom_scene_dfs_optimized();
    /*tris.emplace_back(
        Vec3( 1.0, -1.0, 1.0),
        Vec3( 1.0,  1.0, 1.0),
        Vec3(-1.0,  1.0, 1.0)
    );
    tris.emplace_back(
        Vec3( 1.0, -1.0, 1.0),
        Vec3(-1.0, -1.0, 1.0),
        Vec3(-1.0,  1.0, 1.0)
    );*/
    //bvh::v2::ThreadPool thread_pool;
    //bvh::v2::ParallelExecutor executor(thread_pool);

    // Get triangle centers and bounding boxes (required for BVH builder)
    std::vector<BBox> bboxes(tris.size());
    std::vector<Vec3> centers(tris.size());
    /*executor.for_each(0, tris.size(), [&] (size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            bboxes[i]  = tris[i].get_bbox();
            centers[i] = tris[i].get_center();
        }
    });*/
    //BBox global_bbox = BBox::make_empty();
    /*for (size_t i = 0; i < tris.size(); ++i) {
        bboxes[i] = tris[i].get_bbox();
        centers[i] = tris[i].get_center();
    }*/
    for (size_t i = 0; i < tris.size(); ++i) {
        const Tri& tri = tris[i];
        bboxes[i] = tri.get_bbox();
        // 面积加权中心
        Vec3 A = tri.p0;
        Vec3 B = tri.p1;
        Vec3 C = tri.p2;
        Vec3 center = Vec3(
            (A[0] + B[0] + C[0]) / 3.0f,
            (A[1] + B[1] + C[1]) / 3.0f,
            (A[2] + B[2] + C[2]) / 3.0f
        );
        Vec3 e1 = B - A;
        Vec3 e2 = C - A;
        float area = 0.5f * length(cross(e1, e2));
        centers[i] = center * area;  
    }
    typename bvh::v2::DefaultBuilder<Node>::Config config;
    config.quality = bvh::v2::DefaultBuilder<Node>::Quality::High;
    //config.quality = bvh::v2::DefaultBuilder<Node>::Quality::Low;
    std::vector<Bvh> cluster_bvhs;
    std::vector<std::vector<PrecomputedTri>> precomputed_tris_clusters;
    std::vector<BBox> cluster_bboxes;
    std::vector<Vec3> cluster_centers;
    Bvh top_bvh;
    std::vector<size_t> cluster_index_map; 
    std::vector<PrecomputedTri> precomputed_tris(tris.size());
    // 记录开始时间
    auto start_time = std::chrono::high_resolution_clock::now();
    std::cout << "start_time:" << get_time_with_ms() << std::endl;
    /*build_semantic_morton_dfs_bvh(tris, bboxes, centers, precomputed_tris, top_bvh, config);
    auto bvh = top_bvh;*/
    auto bvh = bvh::v2::DefaultBuilder<Node>::build(bboxes, centers, config);
    std::cout << "传入LBVH构建的包围盒数: " << bboxes.size() << std::endl;
    //auto bvh = bvh::v2::LbvhBuilder<Node>::build(bboxes, centers, config);
    std::cout << "LBVH节点总数: " << bvh.nodes.size() << "\n";
    // 预期输出：48（与构建阶段一致）；若输出0，说明被篡改
    //auto bvh = bvh::v2::DefaultBuilder<Node>::build(bboxes, centers, config);
   /* float total_overlap = compute_bvh_overlap(bvh.nodes);
    std::cout << "BVH total node overlap volume: " << total_overlap << std::endl;*/
    //并行化
    //auto bvh = bvh::v2::DefaultBuilder<Node>::build(thread_pool, bboxes, centers, config);
    //auto bvh = bvh::v2::DefaultBuilder<Node>::build(cluster_bboxes, cluster_centers, config);
    std::cout << "BVH nodes count: " << bvh.nodes.size() << std::endl;
    std::cout << "BVH prim_ids count: " << bvh.prim_ids.size() << std::endl;
    auto root = bvh.get_root();
    std::cout << "Root node index value: " << root.index.value << std::endl;
    std::cout << "Root node bbox min: (" << root.get_bbox().min[0] << ", " << root.get_bbox().min[1] << ", " << root.get_bbox().min[2] << ")\n";
    std::cout << "Root node bbox max: (" << root.get_bbox().max[0] << ", " << root.get_bbox().max[1] << ", " << root.get_bbox().max[2] << ")\n";
    if (!bvh.nodes.empty()) {
        auto root_bbox = bvh.nodes[0].get_bbox();
        std::cout << "根节点包围盒：min=("
            << root_bbox.min[0] << "," << root_bbox.min[1] << "," << root_bbox.min[2]
            << "), max=("
            << root_bbox.max[0] << "," << root_bbox.max[1] << "," << root_bbox.max[2]
            << ")\n";
    }

    // 记录结束时间
    auto end_time = std::chrono::high_resolution_clock::now();
    std::cout << "end_time:" << get_time_with_ms() << std::endl;
    //// 计算耗时（毫秒）
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time
        ).count();

    std::cout << "BVH 构建耗时: " << duration << " 毫秒" << std::endl;
    std::cout << "Sweep 右向左 次数: " << MyBuilder::sweep_right_counter << std::endl;
    std::cout << "Sweep 左向右 次数: " << MyBuilder::sweep_left_counter << std::endl;
    std::cout << "Sweep 总计: " << (MyBuilder::sweep_right_counter + MyBuilder::sweep_left_counter) << std::endl;
    //定义射线
    size_t ray_count = 10;
    std::vector<Ray> rays(ray_count);
    std::default_random_engine rng;
    std::uniform_real_distribution<Scalar> dist(-0.5f, 0.5f); // 小扰动
    //scene2 小区 方向
    //Vec3 origin(-10.0f, -10.0f, 2.0f); // 从左下角地面水平看过去
    //Vec3 forward(1.0f, 1.0f, 0.2f);    // 朝右上前方向，穿透多个房间
     //scene4 室内 方向
    //Vec3 origin(2.0f, 5.0f, 1.8f);
    //Vec3 forward(0.3f, 0.95f, -0.07f);  // 已归一化
    //  scene1 学校 方向
    Vec3 origin(20.0f, 20.0f, 3.5f); // 场景中间高度略高
    Vec3 forward(1.0f, 0.0f, 0.0f);  // 向东扫射
    // 场景三 山区 方向
    //Vec3 origin(-35.0f, -35.0f, 4.5f); // 场景西侧中线位置（覆盖河流起点）
    //Vec3 forward(1.0f, 0.8f, 0.0f);
    for (size_t i = 0; i < ray_count; ++i) {
        Vec3 jitter(dist(rng), dist(rng), dist(rng) * 0.2f); // 允许 z 轻微偏移
        Vec3 dir = normalize(forward + jitter);
        rays[i] = Ray{ origin, dir, 0.0f, 300.0f };
    }

    Vec3 receiver_pos(30.0f, 25.0f, 2.0f);
    float receiver_radius = 1.0f; // 米
    std::vector<float> freqs = { 2.4e9f, 5.0e9f }; // Hz
    float c = 3e8f; // 光速
    float reflection_coeff = 0.8f; // 每次反射能量衰减系数

    // Permuting the primitive data allows to remove indirections during traversal, which makes it faster.
    static constexpr bool should_permute = true;
    // This precomputes some data to speed up traversal further.
   //std::vector<PrecomputedTri> precomputed_tris(tris.size());
    /*executor.for_each(0, tris.size(), [&] (size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            auto j = should_permute ? bvh.prim_ids[i] : i;
            precomputed_tris[i] = tris[j];
        }
    });*/
    //auto ray = Ray {
    //    Vec3(0., 0., 0.), // Ray origin
    //    Vec3(0., 0., 1.), // Ray direction
    //    0.,               // Minimum intersection distance
    //    200.              // Maximum intersection distance
    //};

    //static constexpr size_t invalid_id = std::numeric_limits<size_t>::max();
    //static constexpr size_t stack_size = 64;
    //static constexpr bool use_robust_traversal = false;

    //auto prim_id = invalid_id;
    //Scalar u, v;

    //// Traverse the BVH and get the u, v coordinates of the closest intersection.
    //bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //bvh.intersect<false, use_robust_traversal>(ray, bvh.get_root().index, stack,
    //    [&] (size_t begin, size_t end) {
    //        for (size_t i = begin; i < end; ++i) {
    //            size_t j = should_permute ? i : bvh.prim_ids[i];
    //            if (auto hit = precomputed_tris[j].intersect(ray)) {
    //                prim_id = i;
    //                std::tie(u, v) = *hit;
    //            }
    //        }
    //        return prim_id != invalid_id;
    //    });
    //if (prim_id != invalid_id) {
    //    std::cout
    //        << "Intersection found\n"
    //        << "  primitive: " << prim_id << "\n"
    //        << "  distance: " << ray.tmax << "\n"
    //        << "  barycentric coords.: " << u << ", " << v << std::endl;
    //    return 0;
    //} else {
    //    std::cout << "No intersection found" << std::endl;
    //    return 1;
    //}
    // // 线程安全的输出（防止乱序）
    std::mutex cout_mutex;
    // // 预计算三角形数据
    std::cout << "tris.size() = " << tris.size() << std::endl;
    std::cout << "bvh.prim_ids.size()：" << bvh.prim_ids.size() << std::endl;
    //std::vector<PrecomputedTri> precomputed_tris(tris.size());
    std::cout << "bvh.prim_ids：" << bvh.prim_ids.size() << std::endl;
    for (size_t i = 0; i < tris.size(); ++i) {
        auto j = should_permute ? bvh.prim_ids[i] : i;
        precomputed_tris[i] = tris[j];
    }

    std::cout << "33333333333333333333333" << std::endl;
    static constexpr size_t invalid_id = std::numeric_limits<size_t>::max();
    static constexpr size_t stack_size = 64;
    static constexpr bool use_robust_traversal = false;
    // 生成10条射线，方向随机（示例）
    //size_t ray_count = 10;
    //std::vector<Ray> rays(ray_count);
    //std::default_random_engine rng;
    //std::uniform_real_distribution<Scalar> dist(-1.0f, 1.0f);

    //for (size_t i = 0; i < ray_count; ++i) {
    //    Vec3 dir(dist(rng), dist(rng), dist(rng));
    //    // 归一化方向
    //    Scalar len = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
    //    dir = Vec3(dir[0] / len, dir[1] / len, dir[2] / len);
    //    rays[i] = Ray{ Vec3(0., 0., 0.), dir, 0., 200. };
    //}



    //auto worker = [&](size_t idx) {
    //    size_t tri_tests = 0;
    //    auto& ray = rays[idx];
    //    size_t prim_id = invalid_id;
    //    Scalar u = 0, v = 0;
    //    bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //    RayTraversalStats stats;  //  新增
    //    bvh.intersect<false, use_robust_traversal>(ray, bvh.get_root().index, stack,
    //        [&](size_t begin, size_t end) {
    //            for (size_t i = begin; i < end; ++i) {
    //                ++tri_tests;
    //                size_t j = should_permute ? i : bvh.prim_ids[i];
    //                if (auto hit = precomputed_tris[j].intersect(ray)) {
    //                    prim_id = i;
    //                    std::tie(u, v) = *hit;
    //                }
    //            }
    //            return prim_id != invalid_id;
    //        },
    //        [&](const auto&, const auto&) {}  //  传一个 dummy inner_fn
    //            ,
    //            stats //  最后传统计结构
    //            );
    //    std::lock_guard<std::mutex> lock(cout_mutex);
    //    if (prim_id != invalid_id) {
    //        const auto& tri = precomputed_tris[prim_id];
    //        Vec3 A = tri.p0;
    //        Vec3 B = tri.p0 - tri.e1;
    //        Vec3 C = tri.e2 + tri.p0;
    //        Vec3 P = u * B + v * C + (1 - u - v) * A;
    //        std::cout << "Ray " << idx << " Intersection found\n"
    //            << "  primitive: " << prim_id << "\n"
    //            << "  distance: " << ray.tmax << "\n"
    //            << "  barycentric coords.: " << u << ", " << v << "\n"
    //            << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
    //            << "  triangle tests: " << tri_tests << "\n"
    //            << "  AABB tests: " << stats.aabb_tests << "\n\n"; // ✅ 打印 AABB 测试次数
    //    }
    //    else {
    //        std::cout << "Ray " << idx << " No intersection found\n"
    //            << "  triangle tests: " << tri_tests << "\n"
    //            << "  AABB tests: " << stats.aabb_tests << "\n\n";
    //    }
    //};

    struct ReceiverHit {
        float time;    // 秒
        float energy;  // 单位归一化
        size_t bounce; // 反射次数
        float freq;    // Hz
    };
    std::atomic<size_t> total_aabb_tests = 0;
    std::atomic<size_t> total_tri_tests = 0;
    std::mutex hit_mutex;
    std::vector<ReceiverHit> receiver_hits;

    // ================== 工作线程 ==================
    //auto worker = [&](size_t idx) {
    //    size_t max_bounces = 3;
    //    auto& ray = rays[idx];
    //    Vec3 ray_origin = ray.org;
    //    Vec3 ray_dir = ray.dir;
    //    float ray_time = 0.0f;    // 累计传播时间（秒）
    //    float ray_energy = 1.0f;  // 初始能量
    //    for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
    //        size_t tri_tests = 0;
    //        size_t prim_id = invalid_id;
    //        Scalar u = 0, v = 0;
    //        bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //        RayTraversalStats stats;
    //        Ray current_ray(ray_origin, ray_dir);
    //        current_ray.tmin = 1e-4f;
    //        current_ray.tmax = 1e30f;
    //        const PrecomputedTri* hit_tri = nullptr;
    //        // ========== BVH 相交 ==========
    //        bvh.intersect<false, use_robust_traversal>(
    //            current_ray, bvh.get_root().index, stack,
    //            [&](size_t begin, size_t end) {
    //                for (size_t i = begin; i < end; ++i) {
    //                    ++tri_tests;
    //                    size_t j = should_permute ? i : bvh.prim_ids[i];
    //                    if (auto hit = precomputed_tris[j].intersect(current_ray)) {
    //                        prim_id = j;
    //                        std::tie(u, v) = *hit;
    //                        hit_tri = &precomputed_tris[j];
    //                        Vec3 p1 = hit_tri->p0 - hit_tri->e1;
    //                        Vec3 p2 = hit_tri->p0 + hit_tri->e2;
    //                        Vec3 P = (1 - u - v) * hit_tri->p0 + u * p1 + v * p2;
    //                        Scalar t = length(P - current_ray.org);
    //                        current_ray.tmax = t;
    //                    }
    //                }
    //                return prim_id != invalid_id;
    //            },
    //            [&](const auto&, const auto&) {},
    //                stats
    //                );
    //        total_aabb_tests += stats.aabb_tests;
    //        total_tri_tests += tri_tests;
    //        // ========== 命中处理 ==========
    //        if (prim_id != invalid_id) {
    //            Vec3 A = hit_tri->p0;
    //            Vec3 B = hit_tri->p0 - hit_tri->e1;
    //            Vec3 C = hit_tri->p0 + hit_tri->e2;
    //            Vec3 P = u * B + v * C + (1 - u - v) * A;
    //            // 距离和时间更新
    //            float dist = length(P - ray_origin);
    //            ray_time += dist / c;
    //            // 距离衰减（1/d²）
    //            ray_energy *= (1.0f / (dist * dist));
    //            // ===== 检测接收机命中 =====
    //            Vec3 dir = P - receiver_pos;   // 当前射线点到接收机中心的向量
    //            if (length(dir) < receiver_radius && dir[2] > 0) {
    //                std::lock_guard<std::mutex> lock(hit_mutex);
    //                for (float f : freqs) {
    //                    receiver_hits.push_back({ ray_time, ray_energy, bounce, f });
    //                    // 调试输出
    //                    std::cout << "[Receiver Hit] "
    //                        << "Freq: " << f / 1e9f << " GHz, "
    //                        << "Time: " << ray_time * 1e6f << " us, "
    //                        << "Energy: " << ray_energy << ", "
    //                        << "Bounce: " << bounce
    //                        << "\n";
    //                }
    //            }
    //            // ===== 反射衰减 =====
    //            ray_energy *= reflection_coeff;
    //            // ===== 反射方向计算 =====
    //            Vec3 N = hit_tri->normal();
    //            ray_origin = P + 1e-4f * N;
    //            ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N;
    //            // 反射调试输出
    //            if (bounce < max_bounces - 1) {
    //                std::cout << "[Reflection] Bounce " << bounce
    //                    << " -> Bounce " << (bounce + 1)
    //                    << ", Origin: (" << ray_origin[0] << ", "
    //                    << ray_origin[1] << ", "
    //                    << ray_origin[2] << ")"
    //                    << ", Energy: " << ray_energy << "\n";
    //            }
    //        }
    //        else {
    //            break;
    //        }
    //    }
    //};
/********************************bounce=3反射************************************************************/
    auto worker = [&](size_t idx) {
        size_t max_bounces = 3;
        auto& ray = rays[idx];
        Vec3 ray_origin = ray.org;
        Vec3 ray_dir = ray.dir;
        for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
            size_t tri_tests = 0;
            size_t prim_id = invalid_id;
            Scalar u = 0, v = 0;
            bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
            RayTraversalStats stats;
            Ray current_ray(ray_origin, ray_dir);
            current_ray.tmin = 1e-4f;
            current_ray.tmax = 1e30f;
            const PrecomputedTri* hit_tri = nullptr;
            bvh.intersect<false, use_robust_traversal>(
                current_ray, bvh.get_root().index, stack,
                [&](size_t begin, size_t end) {
                    for (size_t i = begin; i < end; ++i) {
                        ++tri_tests;
                        size_t j = should_permute ? i : bvh.prim_ids[i];
                        if (auto hit = precomputed_tris[j].intersect(current_ray)) {
                            prim_id = j;
                            std::tie(u, v) = *hit;
                            hit_tri = &precomputed_tris[j];
                            Vec3 p1 = hit_tri->p0 - hit_tri->e1;
                            Vec3 p2 = hit_tri->p0 + hit_tri->e2;
                            Vec3 P = (1 - u - v) * hit_tri->p0 + u * p1 + v * p2;
                            Scalar t = length(P - current_ray.org);
                            current_ray.tmax = t; // 用于剪枝
                        }
                    }
                    return prim_id != invalid_id;
                },
                [&](const auto&, const auto&) {},
                    stats
                    );
            {
                std::lock_guard<std::mutex> lock(cout_mutex);
                if (prim_id != invalid_id) {
                    const auto& tri = precomputed_tris[prim_id];
                    Vec3 A = tri.p0;
                    Vec3 B = tri.p0 - tri.e1;
                    Vec3 C = tri.p0 + tri.e2;
                    Vec3 P = u * B + v * C + (1 - u - v) * A;
                    /*std::cout << "Ray " << idx << " Bounce " << bounce << " Intersection found\n"
                        << "  primitive: " << prim_id << "\n"
                        << "  distance: " << current_ray.tmax << "\n"
                        << "  barycentric coords.: " << u << ", " << v << "\n"
                        << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
                        << "  triangle tests: " << tri_tests << "\n"
                        << "  AABB tests: " << stats.aabb_tests << "\n\n";*/
                        // ✅ 更新总计
                    total_aabb_tests += stats.aabb_tests;
                    total_tri_tests += tri_tests;
                    // 准备下一次反射
                    Vec3 N = tri.normal();
                    ray_origin = P + 1e-4f * N;
                    ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N;
                }
                else {
                    /*std::cout << "Ray " << idx << " Bounce " << bounce << " No intersection found\n"
                        << "  triangle tests: " << tri_tests << "\n"
                        << "  AABB tests: " << stats.aabb_tests << "\n\n";*/
                    total_aabb_tests += stats.aabb_tests;
                    total_tri_tests += tri_tests;
                    break;
                }
            }
        }
    };
    static std::atomic<int> next_thread_id{ 0 };
    // ----------------- 射线追踪 worker 添加长枪过度版-----------------
    //auto worker = [&](size_t ray_idx) {
    //    int thread_id = -1;
    //    thread_local bool assigned = false;
    //    if (!assigned) {
    //        thread_id = next_thread_id.fetch_add(1);
    //        assigned = true;
    //    }
    //    auto& ray = rays[ray_idx];
    //    Vec3 ray_origin = ray.org;
    //    Vec3 ray_dir = ray.dir;
    //    float ray_time = 0.0f;
    //    float ray_energy = 1.0f;
    //    constexpr size_t max_bounces = 3;
    //    for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
    //        size_t prim_id = invalid_id;
    //        Scalar u = 0, v = 0;
    //        bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //        RayTraversalStats stats;
    //        Ray current_ray(ray_origin, ray_dir);
    //        current_ray.tmin = 1e-4f;
    //        current_ray.tmax = 1e30f;
    //        const PrecomputedTri* hit_tri = nullptr;
    //        // ======== BVH 相交检测 ========
    //        bvh.intersect<false, use_robust_traversal>(
    //            current_ray, bvh.get_root().index, stack,
    //            [&](size_t begin, size_t end) {
    //                for (size_t i = begin; i < end; ++i) {
    //                    size_t j = should_permute ? i : bvh.prim_ids[i];
    //                    if (auto hit = precomputed_tris[j].intersect(current_ray)) {
    //                        prim_id = j;
    //                        std::tie(u, v) = *hit;
    //                        hit_tri = &precomputed_tris[j];
    //                        Vec3 A = hit_tri->p0;
    //                        Vec3 B = hit_tri->p0 - hit_tri->e1;
    //                        Vec3 C = hit_tri->p0 + hit_tri->e2;
    //                        Vec3 P = (1 - u - v) * A + u * B + v * C;
    //                        Scalar t = length(P - current_ray.org);
    //                        current_ray.tmax = t;
    //                    }
    //                }
    //                return prim_id != invalid_id;
    //            },
    //            [&](const auto&, const auto&) {},
    //                stats
    //                );
    //        if (prim_id == invalid_id) break;
    //        Vec3 A = hit_tri->p0;
    //        Vec3 B = hit_tri->p0 - hit_tri->e1;
    //        Vec3 C = hit_tri->p0 + hit_tri->e2;
    //        Vec3 P = u * B + v * C + (1 - u - v) * A;
    //        float dist_to_hit = length(P - ray_origin);
    //        float dist = std::max(dist_to_hit, 0.001f); // 最小 1mm
    //        ray_time += dist / c;
    //        float scale = 0.1f;
    //        ray_energy *= reflection_coeff * scale / (dist * dist);
    //        for (size_t i = 0; i < num_samples; ++i) {
    //            Vec3 diff = sample_points[i] - P;
    //            float r2 = std::max(0.01f, dot(diff, diff)); // 防零
    //            all_locals[thread_id][i] += complexf(ray_energy / r2, 0.0f); // 简单幅值累加
    //        }
    //        Vec3 N = hit_tri->normal();
    //        float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
    //        ray_origin = P + eps * N;
    //        ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N;
    //    }
    //};
    // ----------------- 射线追踪 worker 添加长枪过度版-----------------
    /********************************bounce=3反射************************************************************/

    /********************************PLOC相交************************************************************/
        //auto worker = [&](size_t idx) {
        //    size_t tri_tests = 0;
        //    auto& ray = rays[idx];
        //    RayTraversalStats stats; // ✅ 新增：统计 AABB 测试次数
        //    size_t aabb_tests_root = 0;
        //    size_t aabb_tests_cluster = 0;
        //    RayTraversalStats stats_root;    // ✅ 主 BVH AABB 测试统计
        //    RayTraversalStats stats_cluster; // ✅ 当前 cluster BVH 的 AABB 测试统计
        //    size_t prim_id = invalid_id;
        //    size_t hit_cluster = size_t(-1); // 🔸 初始化：表示未命中任何 cluster
        //    Scalar u = 0, v = 0;
        //    bvh::v2::SmallStack<Bvh::Index, stack_size> top_stack;
        //    bvh.intersect<false, use_robust_traversal>(
        //        ray, bvh.get_root().index, top_stack,
        //        [&](size_t begin, size_t end) {
        //            for (size_t c = begin; c < end; ++c) {
        //                auto& cluster_bvh = cluster_bvhs[c];
        //                const auto& cluster_tris = precomputed_tris_clusters[c];
        //                const auto& local_prim_ids = cluster_bvh.prim_ids;
        //                bvh::v2::SmallStack<Bvh::Index, stack_size> cluster_stack;
        //                RayTraversalStats stats_cluster_local;
        //                cluster_bvh.intersect<false, use_robust_traversal>(
        //                    ray, cluster_bvh.get_root().index, cluster_stack,
        //                    [&](size_t begin2, size_t end2) {
        //                        for (size_t j = begin2; j < end2; ++j) {
        //                            size_t tri_idx = local_prim_ids[j];
        //                            if (auto hit = cluster_tris[tri_idx].intersect(ray)) {
        //                                std::cout << "hit j = " << j << " cluster = " << c << "\n";
        //                                ++tri_tests;
        //                                prim_id = tri_idx;
        //                                std::tie(u, v) = *hit;
        //                                hit_cluster = c; // ✅ 记录是哪个 cluster 命中
        //                            }
        //                            else {
        //                                ++tri_tests;
        //                            }
        //                        }
        //                        return prim_id != invalid_id;
        //                    },
        //                    [&](const auto&, const auto&) {}  // ✅ 传一个 dummy inner_fn
        //               ,
        //                stats_cluster_local
        //               // ✅ 主 BVH 的 AABB 测试次数记录在这里
        //                );
        //                aabb_tests_cluster += stats_cluster_local.aabb_tests;
        //            }
        //            return prim_id != invalid_id;
        //        }, [&](const auto&, const auto&) {}  // ✅ 传一个 dummy inner_fn
        //            ,
        //            stats_root);
        //    aabb_tests_root = stats_root.aabb_tests;
        ////    // 打印结果
        //    std::lock_guard<std::mutex> lock(cout_mutex);
        //    if (prim_id != invalid_id) {
        //        const auto& tri = precomputed_tris_clusters[hit_cluster][prim_id];
        //        Vec3 A = tri.p0;
        //        Vec3 B = tri.p0 - tri.e1;
        //        Vec3 C = tri.e2 + tri.p0;
        //        Vec3 P = u * B + v * C + (1 - u - v) * A;
        //        std::cout << "Ray " << idx << " Intersection found\n"
        //            << "  primitive: " << prim_id << "\n"
        //            << "  cluster: " << hit_cluster << "\n"
        //            << "  distance: " << ray.tmax << "\n"
        //            << "  barycentric coords.: " << u << ", " << v << "\n"
        //            << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
        //            << "  triangle tests: " << tri_tests << "\n"
        //            << "  AABB tests (root): " << aabb_tests_root << "\n"
        //            << "  AABB tests (clusters): " << aabb_tests_cluster << "\n"
        //            << "  AABB tests (total): " << aabb_tests_root + aabb_tests_cluster << "\n\n";
        //    }
        //    else {
        //        std::cout << "Ray " << idx << " No intersection found\n"
        //            << "  triangle tests: " << tri_tests << "\n" 
        //            << "  AABB tests (root): " << aabb_tests_root << "\n"
        //            << "  AABB tests (clusters): " << aabb_tests_cluster << "\n"
        //            << "  AABB tests (total): " << aabb_tests_root + aabb_tests_cluster << "\n\n";
        //    }
        //};
    /********************************PLOC相交************************************************************/
        // 启动10个线程并行计算
    std::vector<std::thread> threads;
    for (size_t i = 0; i < ray_count; ++i) {
        threads.emplace_back(worker, i);
    }
    for (auto& t : threads) t.join();
    std::cout << "[Stat] Total AABB tests: " << total_aabb_tests.load() << "\n";
    std::cout << "[Stat] Total Triangle tests: " << total_tri_tests.load() << "\n";
    std::cout << "[Stat] Avg AABB per ray: " << (double(total_aabb_tests.load()) / rays.size()) << "\n";
    std::cout << "[Stat] Avg Triangle per ray: " << (double(total_tri_tests.load()) / rays.size()) << "\n";
    std::cout << "\n========= Receiver Summary =========\n";
    /* std::cout << "Total hits: " << receiver_hits.size() << "\n";
     if (!receiver_hits.empty()) {
         float total_energy = 0.0f;
         for (auto& h : receiver_hits) total_energy += h.energy;
         std::cout << "Average Energy: " << (total_energy / receiver_hits.size()) << "\n";
     }
     std::cout << "====================================\n";*/
    auto end_time2 = std::chrono::high_resolution_clock::now();
    std::cout << "end_time2:" << get_time_with_ms() << std::endl;
    // 计算耗时（毫秒）
    auto duration2 = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time2 - end_time
        ).count();
    std::cout << "总用时耗时: " << duration2 << " 毫秒" << std::endl;
    return 0;
}

// 线程 ID 分配
    //auto worker = [&](size_t ray_idx) {
    //    int thread_id = -1;
    //    thread_local bool assigned = false;
    //    if (!assigned) {
    //        thread_id = next_thread_id.fetch_add(1);
    //        assigned = true;
    //    }
    //    auto& ray = rays[ray_idx];
    //    Vec3 ray_origin = ray.org;
    //    Vec3 ray_dir = ray.dir;
    //    float ray_time = 0.0f;
    //    float ray_energy = 1.0f;
    //    constexpr size_t max_bounces = 3;
    //    for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
    //        size_t prim_id = invalid_id;
    //        Scalar u = 0, v = 0;
    //        bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //        RayTraversalStats stats;
    //        Ray current_ray(ray_origin, ray_dir);
    //        current_ray.tmin = 1e-4f;
    //        current_ray.tmax = 1e30f;
    //        const PrecomputedTri* hit_tri = nullptr;
    //        // ======== BVH 相交检测 ========
    //        bvh.intersect<false, use_robust_traversal>(
    //            current_ray, bvh.get_root().index, stack,
    //            [&](size_t begin, size_t end) {
    //                for (size_t i = begin; i < end; ++i) {
    //                    size_t j = should_permute ? i : bvh.prim_ids[i];
    //                    if (auto hit = precomputed_tris[j].intersect(current_ray)) {
    //                        prim_id = j;
    //                        std::tie(u, v) = *hit;
    //                        hit_tri = &precomputed_tris[j];
    //                        Vec3 A = hit_tri->p0;
    //                        Vec3 B = hit_tri->p0 - hit_tri->e1;
    //                        Vec3 C = hit_tri->p0 + hit_tri->e2;
    //                        Vec3 P = (1 - u - v) * A + u * B + v * C;
    //                        Scalar t = length(P - current_ray.org);
    //                        current_ray.tmax = t;
    //                    }
    //                }
    //                return prim_id != invalid_id;
    //            },
    //            [&](const auto&, const auto&) {},
    //                stats
    //                );
    //        if (prim_id == invalid_id) break;
    //        Vec3 A = hit_tri->p0;
    //        Vec3 B = hit_tri->p0 - hit_tri->e1;
    //        Vec3 C = hit_tri->p0 + hit_tri->e2;
    //        Vec3 P = u * B + v * C + (1 - u - v) * A;
    //        float dist_to_hit = length(P - ray_origin);
    //        float dist = std::max(dist_to_hit, 0.001f); // 最小 1mm
    //        ray_time += dist / c;
    //        // 获取材质
    //        int mat_id = hit_tri->material_id;
    //        auto& mat = material_table[mat_id];
    //        // ======== 原反射累加逻辑 ========
    //        float scale = 0.1f;
    //        ray_energy *= mat.reflectivity * scale / (dist * dist);
    //        for (size_t i = 0; i < num_samples; ++i) {
    //            Vec3 diff = sample_points[i] - P;
    //            float r2 = std::max(0.01f, dot(diff, diff));
    //            all_locals[thread_id][i] += complexf(ray_energy / r2, 0.0f);
    //        }
    //        Vec3 N = hit_tri->normal();
    //        float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
    //        // ======== 折射/透射 ========
    //        if (mat.transmissivity > 0.0f) {
    //            // 假设空气 n1 = 1.0
    //            float n1 = 1.0f;
    //            float n2 = mat.refractive_index;
    //            Vec3 I = ray_dir; // 入射
    //            Vec3 Nf = N;
    //            float cosi = std::clamp(dot(I, Nf), -1.0f, 1.0f);
    //            // 判断入射方向
    //            if (cosi < 0) {
    //                cosi = -cosi;
    //            }
    //            else {
    //                std::swap(n1, n2);
    //                Nf = -Nf;
    //            }
    //            float eta = n1 / n2;
    //            float k = 1.0f - eta * eta * (1.0f - cosi * cosi);
    //            if (k >= 0.0f) {
    //                Vec3 refr_dir = eta * I + (eta * cosi - std::sqrt(k)) * Nf;
    //                refr_dir = normalize(refr_dir);
    //                Vec3 refr_origin = P - eps * Nf;
    //                // 可以递归或放入队列，如果不想改太多，用直接累加法
    //                // 这里简单增加透射贡献
    //                float trans_energy = ray_energy * mat.transmissivity;
    //                for (size_t i = 0; i < num_samples; ++i) {
    //                    Vec3 diff = sample_points[i] - refr_origin;
    //                    float r2 = std::max(0.01f, dot(diff, diff));
    //                    all_locals[thread_id][i] += complexf(trans_energy / r2, 0.0f);
    //                }
    //            }
    //        }
    //        // ======== 更新反射方向 ========
    //        ray_origin = P + eps * N;
    //        ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N;
    //    }
    //};
   
  
//本来没问题后面有问题了相交反射
//auto worker = [&](size_t idx) {
    //    constexpr size_t max_bounces = 3;
    //    auto& ray = rays[idx];
    //    Vec3 ray_origin = ray.org;
    //    Vec3 ray_dir = ray.dir;
    //    float ray_time = 0.0f;
    //    float ray_energy = 1.0f;
    //    std::ostringstream oss; 
    //    for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
    //        size_t tri_tests = 0;
    //        size_t prim_id = invalid_id;
    //        Scalar u = 0, v = 0;
    //        bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //        RayTraversalStats stats;
    //        Ray current_ray(ray_origin, ray_dir);
    //        current_ray.tmin = 1e-4f;
    //        current_ray.tmax = 1e30f;
    //        const PrecomputedTri* hit_tri = nullptr;
    //        // ======== BVH 相交检测 ========
    //        bvh.intersect<false, use_robust_traversal>(
    //            current_ray, bvh.get_root().index, stack,
    //            [&](size_t begin, size_t end) {
    //                for (size_t i = begin; i < end; ++i) {
    //                    ++tri_tests;
    //                    size_t j = should_permute ? i : bvh.prim_ids[i];
    //                    if (auto hit = precomputed_tris[j].intersect(current_ray)) {
    //                        prim_id = j;
    //                        std::tie(u, v) = *hit;
    //                        hit_tri = &precomputed_tris[j];
    //                        Vec3 A = hit_tri->p0;
    //                        Vec3 B = hit_tri->p0 - hit_tri->e1;
    //                        Vec3 C = hit_tri->p0 + hit_tri->e2;
    //                        Vec3 P = (1 - u - v) * A + u * B + v * C;
    //                        Scalar t = length(P - current_ray.org);
    //                        current_ray.tmax = t;
    //                    }
    //                }
    //                return prim_id != invalid_id;
    //            },
    //            [&](const auto&, const auto&) {},
    //                stats
    //                );
    //        total_aabb_tests += stats.aabb_tests;
    //        total_tri_tests += tri_tests;
    //        // ======== 命中处理 ========
    //        if (prim_id != invalid_id) {
    //            Vec3 A = hit_tri->p0;
    //            Vec3 B = hit_tri->p0 - hit_tri->e1;
    //            Vec3 C = hit_tri->p0 + hit_tri->e2;
    //            Vec3 P = u * B + v * C + (1 - u - v) * A;
    //            oss << "[Ray " << idx << "] Bounce " << bounce << " Intersection found\n"
    //                << "  primitive: " << prim_id << "\n"
    //                << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
    //                << "  AABB tests: " << stats.aabb_tests
    //                << ", Tri tests: " << tri_tests << "\n\n";
    //            hit_count += 1 ;
    //            ray_hit_counter[idx]++;
    //            float dist_to_hit = length(P - ray_origin);
    //            float dist = std::max(dist_to_hit, 0.001f); // 最小 1mm
    //            ray_time += dist / c;
    //            float scale = 0.1f;
    //            ray_energy *= reflection_coeff * scale / (dist * dist);
    //            // ---- 检测接收机命中 ----
    //            Vec3 dir = P - receiver_pos;
    //            if (length(dir) < receiver_radius && dir[2] > 0) {
    //                std::lock_guard<std::mutex> lock(hit_mutex);
    //                for (float f : freqs) {
    //                    receiver_hits.push_back({ ray_time, ray_energy, bounce, f, idx, P });
    //                }
    //            }
    //            // ======== 反射处理 ========
    //            Vec3 N = hit_tri->normal();
    //            float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
    //            ray_origin = P + eps * N;
    //            ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N; 
    //            // ---- 反射日志（写入缓冲）----
    //            if (bounce < max_bounces - 1) {
    //                oss << "[Ray " << idx << "] Reflection "
    //                    << bounce << " -> " << (bounce + 1)
    //                    << "  Origin: (" << ray_origin[0] << ", "
    //                    << ray_origin[1] << ", "
    //                    << ray_origin[2] << ")"
    //                    << ", Energy: " << ray_energy << "\n\n";
    //            }
    //        }
    //        else {
    //            break; // 没命中，停止反射
    //        }
    //    }
    //    {
    //        std::lock_guard<std::mutex> lock(hit_mutex);
    //        std::cout << oss.str();
    //    }
    //};
    // ----------------- 网格采样参数 -----------------


//======================================================
//加了场强目前第二好的
    //auto worker = [&](size_t idx) {
    //    // 线程 ID 保持不变
    //    static thread_local int thread_id = -1;
    //    static thread_local bool assigned = false;
    //    if (!assigned) {
    //        thread_id = next_thread_id.fetch_add(1);
    //        assigned = true;
    //    }
    //    auto& ray = rays[idx];
    //    Vec3 ray_origin = ray.org;
    //    Vec3 ray_dir = normalize(ray.dir);
    //    // 初始化物理量
    //    float ray_time = 0.0f;
    //    float total_dist = 0.0f;          // 累计飞行距离
    //    float current_energy_factor = 1.0f; // 能量衰减系数 (反射率/透射率乘积)
    //    constexpr size_t max_bounces = 3;
    //    // 🔥 关键修改：为了与原版算法一致，删除 FIXED_EPS
    //    // constexpr float FIXED_EPS = 0.001f; 
    //    std::ostringstream local_oss; // 用于线程局部日志
    //    for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
    //        size_t tri_tests = 0;
    //        size_t prim_report_id = invalid_id;
    //        size_t prim_local_index = invalid_id;
    //        Scalar u = 0, v = 0;
    //        const PrecomputedTri* hit_tri = nullptr;
    //        bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //        RayTraversalStats stats;
    //        Ray current_ray(ray_origin, ray_dir);
    //        current_ray.tmin = 1e-4f;
    //        current_ray.tmax = 1e30f;
    //        // 1. BVH 相交检测 (逻辑保持不变)
    //        bvh.intersect<false, use_robust_traversal>(
    //            current_ray, bvh.get_root().index, stack,
    //            [&](size_t begin, size_t end) {
    //                bool hit_any = false;
    //                for (size_t i = begin; i < end; ++i) {
    //                    ++tri_tests;
    //                    if (auto hit = precomputed_tris[i].intersect(current_ray)) {
    //                        prim_local_index = i;
    //                        prim_report_id = should_permute ? bvh.prim_ids[i] : i;
    //                        std::tie(u, v) = *hit;
    //                        hit_tri = &precomputed_tris[i];
    //                        hit_any = true;
    //                        // 🔥 关键修改：在回调内部，必须恢复原版 P 计算方式来设置 tmax
    //                        // 确保 BVH 遍历使用原版约定的 tmax
    //                        Vec3 A = hit_tri->p0;
    //                        Vec3 B = hit_tri->p0 - hit_tri->e1;
    //                        Vec3 C = hit_tri->p0 + hit_tri->e2;
    //                        Vec3 P_original = (1.0f - u - v) * A + u * B + v * C;
    //                        Scalar t = length(P_original - current_ray.org);
    //                        current_ray.tmax = t;
    //                    }
    //                }
    //                return hit_any;
    //            },
    //            [&](const auto&, const auto&) {},
    //                stats
    //                );
    //        if (prim_local_index == invalid_id) {
    //            total_aabb_tests += stats.aabb_tests;
    //            total_tri_tests += tri_tests;
    //            break;
    //        }
    //        // 2. 几何信息计算 (必须使用原版约定计算 P，才能与 log 一致)
    //        // 🚨 这里必须使用原版 P 的计算方式，因为它决定了日志输出的坐标！
    //        Vec3 A = hit_tri->p0;
    //        Vec3 B = hit_tri->p0 - hit_tri->e1;
    //        Vec3 C = hit_tri->p0 + hit_tri->e2;
    //        Vec3 P = (1.0f - u - v) * A + u * B + v * C; // 🔥 P = P0 - u*e1 + v*e2
    //        // 3. 材质与法线处理（保持不变）
    //        int mat_id = hit_tri->material_id;
    //        auto& mat = material_table[mat_id];
    //        Vec3 N_raw = hit_tri->normal();
    //        Vec3 N_reflect = N_raw;
    //        bool is_back_face = dot(ray_dir, N_reflect) > 0;
    //        if (is_back_face) {
    //            N_reflect = -N_reflect;
    //        }
    //        // 4. Epsilon 计算 (恢复动态 eps)
    //        float dist_to_hit = length(P - ray_origin); // 严格欧氏距离
    //        float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
    //        //constexpr float FIXED_EPS = 0.001f; // 1 mm
    //        //float eps = FIXED_EPS;
    //        // 或者使用原版代码中的 max(dist_to_hit, 0.001f) 的逻辑来推断 eps
    //        // 根据原版注释块，反射偏移使用的是：
    //        // float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
    //        total_dist += dist_to_hit;
    //        ray_time += dist_to_hit / c;
    //        // 几何扩散损耗 (1/r^2)
    //        float geometric_loss = 1.0f / (total_dist * total_dist + 1e-6f);
    //        float incident_energy = current_energy_factor * geometric_loss;
    //        // 5. 场强累加 (反射) - 保持场强逻辑不变
    //        float scale = 0.1f;
    //        float reflected_energy_for_scatter = incident_energy * mat.reflectivity * scale;
    //        // 累加到 per-thread 本地缓存
    //        for (size_t si = 0; si < num_samples; ++si) {
    //            Vec3 diff = sample_points[si] - P;
    //            float r2 = std::max(0.01f, dot(diff, diff));
    //            all_locals[thread_id][si] += complexf(reflected_energy_for_scatter / r2, 0.0f);
    //        }
    //        // 6. 折射 / 透射处理 (保持不变)
    //        if (mat.transmissivity > 0.0f) {
    //            // ... 折射逻辑保持不变 ...
    //            float n1 = 1.0f;
    //            float n2 = mat.refractive_index;
    //            Vec3 N_trans = N_raw;
    //            if (dot(ray_dir, N_trans) > 0) {
    //                std::swap(n1, n2);
    //                N_trans = -N_trans;
    //            }
    //            Vec3 I = ray_dir;
    //            float cosi = -dot(I, N_trans);
    //            float eta = n1 / n2;
    //            float k = 1.0f - eta * eta * (1.0f - cosi * cosi);
    //            if (k >= 0.0f) {
    //                float trans_energy_for_scatter = incident_energy * mat.transmissivity * scale;
    //                Vec3 refr_origin = P - eps * N_trans; // 使用修正后的 eps
    //                for (size_t si = 0; si < num_samples; ++si) {
    //                    Vec3 diff = sample_points[si] - refr_origin;
    //                    float r2 = std::max(0.01f, dot(diff, diff));
    //                    all_locals[thread_id][si] += complexf(trans_energy_for_scatter / r2, 0.0f);
    //                }
    //            }
    //        }
    //        // 7. 更新统计与日志
    //        total_aabb_tests += stats.aabb_tests;
    //        total_tri_tests += tri_tests;
    //        hit_count += 1;
    //        ray_hit_counter[idx]++;
    //        // 8. 准备下一次循环（更新能量和射线）
    //        if (bounce < max_bounces - 1) {
    //            // ---- 日志输出 (保持一致的 P 点和 eps) ----
    //            local_oss << "[Ray " << idx << "] Bounce " << bounce << " Intersection found\n"
    //                << "  primitive: " << prim_report_id << "\n"
    //                << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
    //                << "  AABB tests: " << stats.aabb_tests
    //                << ", Tri tests: " << tri_tests << "\n\n";
    //            Vec3 new_origin = P + eps * N_reflect; // 使用动态 eps
    //            float new_energy_factor = current_energy_factor * mat.reflectivity;
    //            local_oss << "[Ray " << idx << "] Reflection "
    //                << bounce << " -> " << (bounce + 1)
    //                << "  Origin: (" << new_origin[0] << ", "
    //                << new_origin[1] << ", "
    //                << new_origin[2] << ")"
    //                << ", Energy: " << new_energy_factor << "\n\n";
    //            {
    //                std::lock_guard<std::mutex> lock(cout_mutex);
    //                std::cout << local_oss.str();
    //            }
    //            local_oss.str(""); // 清空 local_oss 供下一跳使用
    //            // ---- 射线更新 ----
    //            current_energy_factor *= mat.reflectivity;
    //            if (current_energy_factor < 1e-5f) break;
    //            ray_origin = new_origin; // 使用原版动态 eps 的新起点
    //            ray_dir = normalize(ray_dir - 2.0f * dot(ray_dir, N_reflect) * N_reflect);
    //        }
    //        else {
    //            // 最后一跳的统计和日志
    //            local_oss << "[Ray " << idx << "] Bounce " << bounce << " Intersection found\n"
    //                << "  primitive: " << prim_report_id << "\n"
    //                << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
    //                << "  AABB tests: " << stats.aabb_tests
    //                << ", Tri tests: " << tri_tests << "\n\n";
    //            {
    //                std::lock_guard<std::mutex> lock(cout_mutex);
    //                std::cout << local_oss.str();
    //            }
    //        }
    //    } // end bounce
    //};


//=============改的这个代码里没有带折射和透射吗==================
//auto worker = [&]() {
//    static thread_local int thread_id = -1;
//    static thread_local bool assigned = false;
//    if (!assigned) {
//        thread_id = next_thread_id.fetch_add(1);
//        assigned = true;
//    }
//    Vec3 tx_pos = rays.empty() ? Vec3(0, 0, 0) : rays[0].org;
//    // 线程私有的 BVH 遍历栈
//    bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
//    RayTraversalStats stats; // 统计用，不重要
//    // 使用 stride 循环，让不同线程分摊 num_samples 的计算任务，避免重复计算
//    for (size_t si = thread_id; si < num_samples; si += max_threads) {
//        Vec3 rx_pos = sample_points[si]; // 取出网格点
//        Vec3 dir = rx_pos - tx_pos;      // 发射机 -> 网格点 向量
//        float dist = length(dir);        // 先算距离
//
//        // ==============================================================
//        // 【关键修复点 1】防止距离过近导致 NaN (除以0)
//        // 如果距离太近（比如小于 1cm），直接给最大能量，不要发射射线！
//        // ==============================================================
//        if (dist < 0.01f) {
//            // 距离极近，视为在发射源内部，能量极大
//            // 这里给一个合理的上限值，比如 100.0f，防止无穷大
//            all_locals[thread_id][si] += complexf(100.0f, 0.0f);
//            continue; // <--- 直接跳过后续步骤，这就是救命的 continue
//        }
//        // ==============================================================
//        // 【关键修复点 2】安全的归一化
//        // 既然上面已经检查了 dist > 0.01，这里就可以安全地除以 dist
//        // ==============================================================
//        Vec3 ray_dir = dir * (1.0f / dist);
//        Ray los_ray(tx_pos, ray_dir);
//        // 设置 tmax，稍微缩短一点防止打到接收点自己
//        los_ray.tmax = dist - 0.01f;
//        if (los_ray.tmax < 0.001f) los_ray.tmax = 0.001f; // 双重保底
//        // 2. 遮挡检测 (Shadow Ray Check)
//        bool blocked = false;
//        // 使用 BVH 的 intersect (any_hit模式)
//        bvh.intersect<true, use_robust_traversal>(
//            los_ray, bvh.get_root().index, stack,
//            [&](size_t begin, size_t end) {
//                for (size_t i = begin; i < end; ++i) {
//                    // 只要撞到一个三角形，就说明被挡住了
//                    if (precomputed_tris[i].intersect(los_ray)) {
//                        blocked = true;
//                        return true; // 直接返回 true 终止遍历
//                    }
//                }
//                return false;
//            },
//            [](const auto&, const auto&) {}, stats
//                );
//        // 3. 如果没被挡住，说明是直射波！
//        if (!blocked) {
//            // 自由空间传播损耗公式 (Power ~ 1/r^2)
//            float direct_energy = 1.0f / (dist * dist);
//            // 将直射能量存入该网格点
//            all_locals[thread_id][si] += complexf(direct_energy, 0.0f);
//        }
//    }
//    // ==================================================================
//    // 【阶段二】计算反射波 (Reflected Rays / SBR)
//    // 这是您原来的逻辑，用于计算墙壁反射带来的能量
//    // ==================================================================
//    size_t idx;
//    while ((idx = next_ray.fetch_add(1)) < rays.size()) {
//        auto& ray = rays[idx];
//        Vec3 ray_origin = ray.org;
//        Vec3 ray_dir = normalize(ray.dir);
//        float total_dist = 0.0f;
//        float current_energy_factor = 1.0f;
//        constexpr size_t max_bounces = 3;
//        // 射线追踪循环
//        for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
//            size_t prim_local_index = invalid_id;
//            Scalar u = 0, v = 0;
//            const PrecomputedTri* hit_tri = nullptr;
//            Ray current_ray(ray_origin, ray_dir);
//            current_ray.tmin = 1e-4f;
//            current_ray.tmax = 1e30f;
//            // 寻找最近交点
//            bvh.intersect<false, use_robust_traversal>(
//                current_ray, bvh.get_root().index, stack,
//                [&](size_t begin, size_t end) {
//                    bool hit_any = false;
//                    for (size_t i = begin; i < end; ++i) {
//                        if (auto hit = precomputed_tris[i].intersect(current_ray)) {
//                            // 找到交点，更新 tmax
//                            std::tie(u, v) = *hit;
//                            hit_tri = &precomputed_tris[i];
//                            prim_local_index = i;
//                            // 重新计算精确的 tmax
//                            Vec3 A = hit_tri->p0;
//                            Vec3 B = hit_tri->p0 - hit_tri->e1;
//                            Vec3 C = hit_tri->p0 + hit_tri->e2;
//                            Vec3 P_tmp = (1.0f - u - v) * A + u * B + v * C;
//                            current_ray.tmax = length(P_tmp - current_ray.org);
//                            hit_any = true;
//                        }
//                    }
//                    return hit_any;
//                },
//                [](const auto&, const auto&) {}, stats
//                    );
//            // 如果没打中任何东西，这条射线就结束了
//            if (prim_local_index == invalid_id) break;
//            // --- 2. 几何与物理计算 ---
//            Vec3 A = hit_tri->p0;
//            Vec3 B = hit_tri->p0 - hit_tri->e1;
//            Vec3 C = hit_tri->p0 + hit_tri->e2;
//            Vec3 P = (1.0f - u - v) * A + u * B + v * C; // 击中点 P
//            int mat_id = hit_tri->material_id;
//            auto& mat = material_table[mat_id];
//            // 计算法线 (处理双面材质)
//            Vec3 N_raw = hit_tri->normal();
//            Vec3 N_reflect = N_raw;
//            if (dot(ray_dir, N_reflect) > 0) N_reflect = -N_reflect;
//            float dist_to_hit = length(P - ray_origin);
//            float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
//            total_dist += dist_to_hit;
//            // 计算到达 P 点的入射能量
//            float geometric_loss = 1.0f / (total_dist * total_dist + 1e-6f);
//            float incident_energy = current_energy_factor * geometric_loss;
//            float scale = 0.1f; // 散射/反射系数，控制墙壁反光的亮度
//            float reflected_energy = incident_energy * mat.reflectivity * scale;
//            for (size_t si = 0; si < num_samples; ++si) {
//                Vec3 diff = sample_points[si] - P;
//                float dist2 = dot(diff, diff);
//                float contribution = reflected_energy / (dist2 + 0.1f);
//                all_locals[thread_id][si] += complexf(contribution, 0.0f);
//            }
//            if (bounce < max_bounces - 1) {
//                current_energy_factor *= mat.reflectivity;
//                if (current_energy_factor < 1e-5f) break;
//                Vec3 new_dir = normalize(ray_dir - 2.0f * dot(ray_dir, N_reflect) * N_reflect);
//                ray_origin = P + eps * N_reflect; // 稍微偏移起点防止自交
//                ray_dir = new_dir;
//            }
//        } // end bounce loop
//    } // end ray loop
//};


//======================这是什么==========================
//auto worker = [&]() {
    //    // ------------------------------------------------------------------
    //    // 0. 线程初始化
    //    // ------------------------------------------------------------------
    //    static thread_local int thread_id = -1;
    //    static thread_local bool assigned = false;
    //    if (!assigned) {
    //        thread_id = next_thread_id.fetch_add(1);
    //        assigned = true;
    //    }
    //    // 获取发射机位置 (假设第一条射线起点为 Tx)
    //    Vec3 tx_pos = rays.empty() ? Vec3(0, 0, 0) : rays[0].org;
    //    // 增加栈大小，防止复杂场景穿透时爆栈
    //    bvh::v2::SmallStack<Bvh::Index, 1024> stack;
    //    RayTraversalStats stats;
    //    // ==================================================================
    //    // 【阶段一】计算直射波 (Direct Wave) - 支持多层穿透 (Soft Shadows)
    //    // ==================================================================
    //    // 使用 stride 循环分摊任务
    //    for (size_t si = thread_id; si < num_samples; si += max_threads) {
    //        Vec3 rx_pos = sample_points[si];
    //        Vec3 dir = rx_pos - tx_pos;
    //        float dist_total = length(dir);
    //        // 1. 防止距离极近导致除零 (NaN)
    //        if (dist_total < 0.01f) {
    //            all_locals[thread_id][si] += complexf(100.0f, 0.0f); // 视为源点极大能量
    //            continue;
    //        }
    //        Vec3 ray_dir = dir * (1.0f / dist_total); // 安全归一化
    //        // --- 穿透逻辑初始化 ---
    //        float current_trans_factor = 1.0f; // 能量传输系数 (初始 100%)
    //        float dist_traveled = 0.0f;
    //        Vec3 current_origin = tx_pos;
    //        int penetration_count = 0;
    //        const int max_penetrations = 5; // 允许最多穿透 5 层物体
    //        bool fully_blocked = false;
    //        // 循环推进射线，直到到达 Rx 或者能量耗尽
    //        while (dist_traveled < dist_total) {
    //            Ray step_ray(current_origin, ray_dir);
    //            float dist_remaining = dist_total - dist_traveled;
    //            // 目标距离稍微缩短一点点，防止打到 Rx 点自己所在的网格地板
    //            step_ray.tmax = dist_remaining - 0.001f;
    //            if (step_ray.tmax <= 0.001f) break; // 已经到达目标附近
    //            // 寻找前方最近的障碍物 (Closest Hit)
    //            size_t hit_index = invalid_id;
    //            const PrecomputedTri* hit_tri_ptr = nullptr;
    //            float hit_t = step_ray.tmax; // 默认最远只能走到 Rx
    //            // 执行 BVH 遍历
    //            bvh.intersect<false, use_robust_traversal>(
    //                step_ray, bvh.get_root().index, stack,
    //                [&](size_t begin, size_t end) {
    //                    bool hit_any = false;
    //                    for (size_t i = begin; i < end; ++i) {
    //                        if (auto hit = precomputed_tris[i].intersect(step_ray)) {
    //                            Scalar u, v;
    //                            std::tie(u, v) = *hit;
    //                            // 计算精确距离
    //                            Vec3 A = precomputed_tris[i].p0;
    //                            Vec3 B = precomputed_tris[i].p0 - precomputed_tris[i].e1;
    //                            Vec3 C = precomputed_tris[i].p0 + precomputed_tris[i].e2;
    //                            Vec3 P = (1.0f - u - v) * A + u * B + v * C;
    //                            float t = length(P - step_ray.org);
    //                            // 记录最近的交点
    //                            if (t < step_ray.tmax) {
    //                                step_ray.tmax = t; // 缩短搜索范围
    //                                hit_t = t;
    //                                hit_index = i;
    //                                hit_tri_ptr = &precomputed_tris[i];
    //                                hit_any = true;
    //                            }
    //                        }
    //                    }
    //                    return hit_any;
    //                },
    //                [](const auto&, const auto&) {}, stats
    //                    );
    //            // 情况 A: 没打中任何东西，直通 Rx
    //            if (hit_index == invalid_id) {
    //                break; // 路径通畅，退出循环
    //            }
    //            // 情况 B: 打中了物体，计算穿透损耗
    //            int mat_id = hit_tri_ptr->material_id;
    //            float material_trans = material_table[mat_id].transmissivity;
    //            // 【关键点】强制穿透 (Soft Shadow Trick)
    //            // 即使材质是不透光的(0.0)，我们也强制给它 0.15 的透过率
    //            // 这样桌子后面就有微弱信号，而不是死黑
    //            float effective_trans = (material_trans > 0.0f) ? material_trans : 0.005f;
    //            current_trans_factor *= effective_trans;
    //            // 如果能量衰减得太厉害，就视为完全阻断，停止计算
    //            if (current_trans_factor < 0.001f) {
    //                fully_blocked = true;
    //                break;
    //            }
    //            // 准备穿过物体，继续前进
    //            // 这里的 0.1f 是一个步进值，确保跳过当前这堵墙/桌板
    //            float step_forward = hit_t + 0.1f;
    //            current_origin = current_origin + ray_dir * step_forward;
    //            dist_traveled += step_forward;
    //            penetration_count++;
    //            if (penetration_count > max_penetrations) {
    //                fully_blocked = true; // 穿太多层了，放弃
    //                break;
    //            }
    //        }
    //        // 4. 结算直射能量
    //        if (!fully_blocked) {
    //            // 能量 = (1 / 距离平方) * 穿透衰减系数
    //            float direct_energy = (1.0f / (dist_total * dist_total)) * current_trans_factor;
    //            all_locals[thread_id][si] += complexf(direct_energy, 0.0f);
    //        }
    //    }
    //    // ==================================================================
    //    // 【阶段二】计算反射与散射 (Reflected Rays / SBR)
    //    // 这部分照亮了被遮挡区域的“反弹光”
    //    // ==================================================================
    //    size_t idx;
    //    while ((idx = next_ray.fetch_add(1)) < rays.size()) {
    //        auto& ray = rays[idx];
    //        Vec3 ray_origin = ray.org;
    //        Vec3 ray_dir = normalize(ray.dir);
    //        float total_dist = 0.0f;
    //        float current_energy_factor = 1.0f;
    //        constexpr size_t max_bounces = 3;
    //        constexpr float EPS_TIR = 1e-6f;
    //        for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
    //            size_t prim_local_index = invalid_id;
    //            Scalar u = 0, v = 0;
    //            const PrecomputedTri* hit_tri = nullptr;
    //            Ray current_ray(ray_origin, ray_dir);
    //            current_ray.tmin = 1e-4f;
    //            current_ray.tmax = 1e30f;
    //            // 寻找反射路径的最近交点
    //            bvh.intersect<false, use_robust_traversal>(
    //                current_ray, bvh.get_root().index, stack,
    //                [&](size_t begin, size_t end) {
    //                    bool hit_any = false;
    //                    for (size_t i = begin; i < end; ++i) {
    //                        if (auto hit = precomputed_tris[i].intersect(current_ray)) {
    //                            std::tie(u, v) = *hit;
    //                            hit_tri = &precomputed_tris[i];
    //                            prim_local_index = i;
    //                            Vec3 A = hit_tri->p0;
    //                            Vec3 B = hit_tri->p0 - hit_tri->e1;
    //                            Vec3 C = hit_tri->p0 + hit_tri->e2;
    //                            Vec3 P_tmp = (1.0f - u - v) * A + u * B + v * C;
    //                            current_ray.tmax = length(P_tmp - current_ray.org);
    //                            hit_any = true;
    //                        }
    //                    }
    //                    return hit_any;
    //                },
    //                [](const auto&, const auto&) {}, stats
    //                    );
    //            if (prim_local_index == invalid_id) break; // 没打中，飞向天空
    //            // --- 几何计算 ---
    //            Vec3 A = hit_tri->p0;
    //            Vec3 B = hit_tri->p0 - hit_tri->e1;
    //            Vec3 C = hit_tri->p0 + hit_tri->e2;
    //            Vec3 P = (1.0f - u - v) * A + u * B + v * C;
    //            int mat_id = hit_tri->material_id;
    //            auto& mat = material_table[mat_id];
    //            Vec3 N_raw = hit_tri->normal();
    //            Vec3 N_reflect = N_raw;
    //            if (dot(ray_dir, N_reflect) > 0) N_reflect = -N_reflect;
    //            float dist_to_hit = length(P - ray_origin);
    //            float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
    //            total_dist += dist_to_hit;
    //            float geometric_loss = 1.0f / (total_dist * total_dist + 1e-6f);
    //            float incident_energy = current_energy_factor * geometric_loss;
    //            // --- 贡献计算：将墙面反射能量加到网格 ---
    //            float scale = 0.1f;
    //            float reflected_energy = incident_energy * mat.reflectivity * scale;
    //            for (size_t si = 0; si < num_samples; ++si) {
    //                Vec3 diff = sample_points[si] - P;
    //                float dist2 = dot(diff, diff);
    //                // 只有距离击中点一定范围内才接收反射能量 (加速)
    //                if (dist2 < 2500.0f) {
    //                    float contribution = reflected_energy / (dist2 + 0.1f);
    //                    all_locals[thread_id][si] += complexf(contribution, 0.0f);
    //                }
    //            }
    //            // --- 贡献计算：透射 (Refraction) 可选 ---
    //            // 如果材质透明，也加上透射贡献
    //            if (mat.transmissivity > 0.0f) {
    //                float trans_energy = incident_energy * mat.transmissivity * scale;
    //                Vec3 refr_origin = P - eps * N_reflect; // 穿过背面
    //                for (size_t si = 0; si < num_samples; ++si) {
    //                    Vec3 diff = sample_points[si] - refr_origin;
    //                    float dist2 = dot(diff, diff);
    //                    if (dist2 < 2500.0f) {
    //                        all_locals[thread_id][si] += complexf(trans_energy / (dist2 + 0.1f), 0.0f);
    //                    }
    //                }
    //            }
    //            // --- 准备下一跳 (反射) ---
    //            if (bounce < max_bounces - 1) {
    //                current_energy_factor *= mat.reflectivity;
    //                if (current_energy_factor < 1e-5f) break;
    //                Vec3 new_dir = normalize(ray_dir - 2.0f * dot(ray_dir, N_reflect) * N_reflect);
    //                ray_origin = P + eps * N_reflect;
    //                ray_dir = new_dir;
    //            }
    //        }
    //    }
    //};
    // 并行计算