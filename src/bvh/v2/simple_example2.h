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
using MyNode = bvh::v2::Node<float, 3>;
using MyBuilder = bvh::v2::SweepSahBuilder<MyNode>;
// 全局用于归一化的变量
static float global_min_morton = std::numeric_limits<float>::max();
static float global_max_morton = std::numeric_limits<float>::lowest();
static float global_min_score = std::numeric_limits<float>::max();
static float global_max_score = std::numeric_limits<float>::lowest();

int main() {
    // This is the original data, which may come in some other data type/structure.
    std::vector<Tri> tris;
    // 生成立方体模型（12个三角面片）
    tris = generate_snake_buildings(70, 70);
    //tris = generate_cube(2.0f);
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

        centers[i] = center * area;  // ✅ 关键修改点
    }


    typename bvh::v2::DefaultBuilder<Node>::Config config;
    config.quality = bvh::v2::DefaultBuilder<Node>::Quality::High;


    // Step 1: 计算全局包围盒
    /*BBox global_bbox = bboxes[0];
    for (size_t i = 1; i < bboxes.size(); ++i) {
        global_bbox.extend(bboxes[i]);
    }*/

    //// Step 2: Morton 编码 + 排序
    //Vec3 diag = global_bbox.get_diagonal();
    //for (int i = 0; i < 3; ++i) {
    //    if (diag[i] == 0.f) diag[i] = 1e-6f; // 防止除以 0
    //}
    //std::vector<std::pair<uint32_t, size_t>> morton_pairs;

    /*for (size_t i = 0; i < tris.size(); ++i) {
        Vec3 norm_center = (centers[i] - global_bbox.min) / diag;
        uint32_t code = encode_morton3D(norm_center[0], norm_center[1], norm_center[2]);
        morton_pairs.emplace_back(code, i);
    }
    std::sort(morton_pairs.begin(), morton_pairs.end());*/

    //// Step 3: 生成排序后的 bboxes 和 centers
    /*std::vector<BBox> sorted_bboxes(tris.size());
    std::vector<Vec3> sorted_centers(tris.size());
    for (size_t i = 0; i < morton_pairs.size(); ++i) {
        sorted_bboxes[i] = bboxes[morton_pairs[i].second];
        sorted_centers[i] = centers[morton_pairs[i].second];
    }*/

    //// Step 4: 按聚簇划分，构建局部 BVH
    /*const size_t cluster_size = 32;
    size_t num_clusters = (tris.size() + cluster_size - 1) / cluster_size;
    std::vector<Bvh> cluster_bvhs;
    cluster_bvhs.reserve(num_clusters);  */ // 预留空间，但不构造对象
    //方案2
    //std::vector<std::vector<PrecomputedTri>> precomputed_tris_clusters(num_clusters);

    //for (size_t i = 0; i < num_clusters; ++i) {
    //    size_t begin = i * cluster_size;
    //    size_t end = std::min((i + 1) * cluster_size, tris.size());
    //    std::vector<BBox> local_bboxes(end - begin);
    //    std::vector<Vec3> local_centers(end - begin);
    //    std::vector<PrecomputedTri> local_precomputed(end - begin);
    //    for (size_t j = begin; j < end; ++j) {
    //        local_bboxes[j - begin] = sorted_bboxes[j];
    //        local_centers[j - begin] = sorted_centers[j];
    //        local_precomputed[j - begin] = PrecomputedTri(tris[morton_pairs[j].second]);
    //    }
    //    //std::cout << "i:" << i << std::endl;
    //    auto local_bvh = bvh::v2::DefaultBuilder<Node>::build(local_bboxes, local_centers, config);
    //    cluster_bvhs.push_back(std::move(local_bvh));
    //    precomputed_tris_clusters[i] = std::move(local_precomputed);
    //}

    //// Step 5: 聚簇节点合并为顶层 BVH
   /* std::vector<BBox> cluster_bboxes(num_clusters);
    std::vector<Vec3> cluster_centers(num_clusters);
    for (size_t i = 0; i < num_clusters; ++i) {
        cluster_bboxes[i] = cluster_bvhs[i].get_root().get_bbox();
        cluster_centers[i] = cluster_bboxes[i].get_center();
    }*/
    //定义射线
    size_t ray_count = 30;
    std::vector<Ray> rays(ray_count);
    std::default_random_engine rng;
    std::uniform_real_distribution<Scalar> dist(-0.5f, 0.5f); // 小扰动

    //Vec3 origin(5.0f, 5.0f, -10.0f);   // 从建筑正前方打过去
    //Vec3 forward(0.0f, 0.0f, 1.0f);    // 朝 Z+

    //for (size_t i = 0; i < ray_count; ++i) {
    //    Vec3 jitter(dist(rng), dist(rng), 0.0f);
    //    Vec3 dir = normalize(forward + jitter);
    //    rays[i] = Ray{ origin, dir, 0.0f, 200.0f };
    //}
    Vec3 origin(-10.0f, -10.0f, 2.0f); // 从左下角地面水平看过去
    Vec3 forward(1.0f, 1.0f, 0.2f);    // 朝右上前方向，穿透多个房间

    for (size_t i = 0; i < ray_count; ++i) {
        Vec3 jitter(dist(rng), dist(rng), dist(rng) * 0.2f); // 允许 z 轻微偏移
        Vec3 dir = normalize(forward + jitter);
        rays[i] = Ray{ origin, dir, 0.0f, 300.0f };
    }

    std::vector<Bvh> cluster_bvhs;
    std::vector<std::vector<PrecomputedTri>> precomputed_tris_clusters;
    std::vector<BBox> cluster_bboxes;
    std::vector<Vec3> cluster_centers;
    Bvh top_bvh;
    // ✅ 现在你还需要：
    std::vector<size_t> cluster_index_map; // ← 新增的变量
    Vec3 p_view = origin;              // 观察点 = 射线起点
    Vec3 view_dir = normalize(forward); // 主方向，归一化
    float alpha = 0.5f;                 // 距离和方向均衡考虑
    //std::vector<PrecomputedTri> precomputed_tris(tris.size());
    //build_clusters_with_score_fixed(tris, bboxes, centers, p_view, view_dir, alpha,
    //    cluster_bvhs, precomputed_tris_clusters, top_bvh,
    //    cluster_bboxes, cluster_centers, config);
    // 记录开始时间
    auto start_time = std::chrono::high_resolution_clock::now();
    std::cout << "start_time:" << get_time_with_ms() << std::endl;
    /*build_dfs_bvh(tris, bboxes, centers, precomputed_tris, top_bvh, config);
    auto bvh = top_bvh;*/
    //auto bvh = bvh::v2::DefaultBuilder<Node>::build(thread_pool, bboxes, centers, config);
    //auto bvh = bvh::v2::DefaultBuilder<Node>::build(cluster_bboxes, cluster_centers, config);
    auto bvh = bvh::v2::DefaultBuilder<Node>::build(bboxes, centers, config);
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
    // 单线程替代代码
    //for (size_t i = 0; i < tris.size(); ++i) {
    //    auto j = should_permute ? bvh.prim_ids[i] : i;
    //    precomputed_tris[i] = tris[j];
    //}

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
    // 预计算三角形数据
    std::cout << "bvh.prim_ids.size()：" << bvh.prim_ids.size() << std::endl;
    std::vector<PrecomputedTri> precomputed_tris(tris.size());
    std::cout << "bvh.prim_ids：" << bvh.prim_ids.size() << std::endl;
    for (size_t i = 0; i < tris.size(); ++i) {
        auto j = should_permute ? bvh.prim_ids[i] : i;
        precomputed_tris[i] = tris[j];
    }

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
    //    RayTraversalStats stats;  // ✅ 新增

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
    //        [&](const auto&, const auto&) {}  // ✅ 传一个 dummy inner_fn
    //            ,
    //            stats // ✅ 最后传统计结构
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
    auto worker = [&](size_t idx) {
        size_t max_bounces = 3;
        auto& ray = rays[idx];

        Vec3 ray_origin = ray.origin;
        Vec3 ray_dir = ray.direction;

        for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
            size_t tri_tests = 0;
            size_t prim_id = invalid_id;
            Scalar u = 0, v = 0;

            bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
            RayTraversalStats stats;

            Ray current_ray(ray_origin, ray_dir);
            current_ray.tmin = 1e-4f;    // 避免自交
            current_ray.tmax = 1e30f;

            bvh.intersect<false, use_robust_traversal>(
                current_ray, bvh.get_root().index, stack,
                [&](size_t begin, size_t end) {
                    for (size_t i = begin; i < end; ++i) {
                        ++tri_tests;
                        size_t j = should_permute ? i : bvh.prim_ids[i];
                        if (auto hit = precomputed_tris[j].intersect(current_ray)) {
                            prim_id = j;
                            std::tie(u, v) = *hit;
                            current_ray.tmax = precomputed_tris[j].compute_t(current_ray, u, v); // 可选提前剪枝
                        }
                    }
                    return prim_id != invalid_id;
                },
                [&](const auto&, const auto&) {},  // inner_fn dummy
                    stats
                    );

            std::lock_guard<std::mutex> lock(cout_mutex);
            if (prim_id != invalid_id) {
                const auto& tri = precomputed_tris[prim_id];
                Vec3 A = tri.p0;
                Vec3 B = tri.p0 - tri.e1;
                Vec3 C = tri.e2 + tri.p0;
                Vec3 P = u * B + v * C + (1 - u - v) * A;

                std::cout << "Ray " << idx << " Bounce " << bounce << " Intersection found\n"
                    << "  primitive: " << prim_id << "\n"
                    << "  distance: " << current_ray.tmax << "\n"
                    << "  barycentric coords.: " << u << ", " << v << "\n"
                    << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
                    << "  triangle tests: " << tri_tests << "\n"
                    << "  AABB tests: " << stats.aabb_tests << "\n\n";

                // 计算下一跳的起点和方向
                Vec3 N = tri.normal(); // 确保你 Tri 有 normal() 方法
                ray_origin = P + 1e-4f * N;  // 防止自交
                ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N;
            }
            else {
                std::cout << "Ray " << idx << " Bounce " << bounce << " No intersection found\n"
                    << "  triangle tests: " << tri_tests << "\n"
                    << "  AABB tests: " << stats.aabb_tests << "\n\n";
                break;  // 没命中就停止 bounce
            }
        }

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


        // 启动10个线程并行计算
        std::vector<std::thread> threads;
        for (size_t i = 0; i < ray_count; ++i) {
            threads.emplace_back(worker, i);
        }
        for (auto& t : threads) t.join();
        auto end_time2 = std::chrono::high_resolution_clock::now();
        std::cout << "end_time2:" << get_time_with_ms() << std::endl;
        // 计算耗时（毫秒）
        auto duration2 = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time2 - end_time
            ).count();
        std::cout << "总用时耗时: " << duration2 << " 毫秒" << std::endl;
        return 0;
    }

