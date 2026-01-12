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
#include "bvh/v2/scene_material.h"
static float global_min_morton = std::numeric_limits<float>::max();
static float global_max_morton = std::numeric_limits<float>::lowest();
static float global_min_score = std::numeric_limits<float>::max();
static float global_max_score = std::numeric_limits<float>::lowest();
bool g_is_map_ready = false;
int main() {
    // This is the original data, which may come in some other data type/structure.
    std::vector<Tri> tris;
    tris = generate_classroom_scene_2k_final();
    //tris = load_terrain("F:\\terrain_data.txt");
    std::vector<BBox> bboxes(tris.size());
    std::vector<Vec3> centers(tris.size());
    for (size_t i = 0; i < tris.size(); ++i) {
        const Tri& tri = tris[i];
        bboxes[i] = tri.get_bbox();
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
    std::cout << "传入BVH构建的包围盒数: " << bboxes.size() << std::endl;
    std::cout << "BVH节点总数: " << bvh.nodes.size() << "\n";
    float total_overlap = compute_bvh_overlap(bvh.nodes);
    std::cout << "BVH total node overlap volume: " << total_overlap << std::endl;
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
    size_t ray_count = 1000;
    std::vector<Ray> rays(ray_count);
    std::default_random_engine rng;
    std::uniform_real_distribution<Scalar> dist(-0.5f, 0.5f); 
    //scene2 小区 方向
    /*Vec3 origin(-10.0f, -18.0f, 2.0f); 
    Vec3 forward(1.0f, 1.0f, 0.2f);    */
    /*Vec3 origin(-12.0f, -8.0f, 2.5f);
    Vec3 forward(0.92f, 0.32f, 0.18f); */
    /*Vec3 origin(6.0f, 4.0f, 2.5f);*/
     //scene4 室内 方向
    Vec3 origin(2.0f, 5.0f, 1.8f);
    Vec3 forward(0.3f, 0.95f, -0.07f); 
    /*Vec3 origin(10.0f, 5.0f, 1.5f);
    Vec3 forward(-0.2f, 0.9f, 0.05f);*/
    // 场景三 山区 方向
    /*Vec3 origin(-50.0f, -40.0f, 80.0f);
    Vec3 forward(0.45f, 0.70f, -0.20f);*/
    /*Vec3 origin(120.0f, 80.0f, 95.0f);
    Vec3 forward(-0.75f, -0.55f, -0.35f);*/
    //学校新
    /*Vec3 origin(10.0f, 10.0f, 5.0f);
    Vec3 forward(1.0f, 2.0f, 0.1f);*/
    for (size_t i = 0; i < ray_count; ++i) {
        Vec3 jitter(dist(rng), dist(rng), dist(rng) * 0.2f); // 允许 z 轻微偏移
        Vec3 dir = normalize(forward + jitter);
        rays[i] = Ray{ origin, dir, 0.0f, 300.0f };
    }
    //Vec3 receiver_pos(6.0f, 17.0f, 1.1f);  //教室
    //Vec3 receiver_pos(-12.5f, -8.8f, 2.3f);  //山区
    //Vec3 receiver_pos(23.2f, 38.8f, 5.6f);  //学校
    Vec3 receiver_pos(70.0f, 45.0f, 11.5f);
    float receiver_radius = 1.5; 
    std::vector<float> freqs = { 2.4e9f }; // Hz
    float c = 3e8f; 
    float reflection_coeff = 0.8f; 
    static constexpr bool should_permute = true;
    std::mutex cout_mutex;
    std::cout << "tris.size() = " << tris.size() << std::endl;
    std::cout << "bvh.prim_ids.size()：" << bvh.prim_ids.size() << std::endl;
    std::cout << "bvh.prim_ids：" << bvh.prim_ids.size() << std::endl;
    // This precomputes some data to speed up traversal further.
    for (size_t i = 0; i < tris.size(); ++i) {
        auto j = should_permute ? bvh.prim_ids[i] : i;
        precomputed_tris[i] = tris[j];
    }
    static constexpr size_t invalid_id = std::numeric_limits<size_t>::max();
    static constexpr size_t stack_size = 1024;
    static constexpr bool use_robust_traversal = false;

    std::atomic<size_t> total_aabb_tests = 0;
    std::atomic<size_t> total_tri_tests = 0;
    std::atomic<size_t> hit_count = 0;
    size_t num_rays = rays.size();
    std::vector<std::atomic<size_t>> ray_hit_counter(num_rays);
    for (int i = 0; i < num_rays; i++)
        ray_hit_counter[i].store(0);
    std::mutex hit_mutex;
    std::vector<ReceiverHit> receiver_hits;
    auto worker = [&](size_t idx) {
        constexpr size_t max_bounces = 3;
        auto& ray = rays[idx];
        Vec3 ray_origin = ray.org;
        Vec3 ray_dir = ray.dir;
        float ray_time = 0.0f;
        float ray_energy = 1.0f;
        std::ostringstream oss;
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
            // ======== BVH 相交检测 ========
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
                            Vec3 A = hit_tri->p0;
                            Vec3 B = hit_tri->p0 - hit_tri->e1;
                            Vec3 C = hit_tri->p0 + hit_tri->e2;
                            Vec3 P = (1 - u - v) * A + u * B + v * C;
                            Scalar t = length(P - current_ray.org);
                            current_ray.tmax = t;
                        }
                    }
                    return prim_id != invalid_id;
                },
                [&](const auto&, const auto&) {},
                    stats
                    );
            total_aabb_tests += stats.aabb_tests;
            total_tri_tests += tri_tests;
            // ======== 命中处理 ========
            if (prim_id != invalid_id) {
                Vec3 A = hit_tri->p0;
                Vec3 B = hit_tri->p0 - hit_tri->e1;
                Vec3 C = hit_tri->p0 + hit_tri->e2;
                Vec3 P = u * B + v * C + (1 - u - v) * A;
                oss << "[Ray " << idx << "] Bounce " << bounce << " Intersection found\n"
                    << "  primitive: " << prim_id << "\n"
                    << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
                    << "  AABB tests: " << stats.aabb_tests
                    << ", Tri tests: " << tri_tests << "\n\n";
                hit_count += 1;
                float dist_to_hit = length(P - ray_origin);
                float dist = std::max(dist_to_hit, 0.001f); // 最小 1mm
                ray_time += dist / c;
                // ---- 能量衰减 ----
                float scale = 0.1f;
                ray_energy *= reflection_coeff * scale / (dist * dist);
                // ---- 检测接收机命中 ----
                Vec3 dir = P - receiver_pos;
                if (length(dir) < receiver_radius && dir[2] > 0) {
                    std::lock_guard<std::mutex> lock(hit_mutex);
                    for (float f : freqs) {
                        receiver_hits.push_back({ ray_time, ray_energy, bounce, f, idx, P });
                    }
                }
                // ======== 反射处理 ========
                Vec3 N = hit_tri->normal();
                float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
                ray_origin = P + eps * N;
                ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N;
                // ---- 反射日志（写入缓冲）----
                if (bounce < max_bounces - 1) {
                    oss << "[Ray " << idx << "] Reflection "
                        << bounce << " -> " << (bounce + 1)
                        << "  Origin: (" << ray_origin[0] << ", "
                        << ray_origin[1] << ", "
                        << ray_origin[2] << ")"
                        << ", Energy: " << ray_energy << "\n\n";
                }
            }
            else {
                break; // 没命中，停止反射
            }
        } {
            std::lock_guard<std::mutex> lock(hit_mutex);
            std::cout << oss.str();
        }
    };
    std::vector<std::thread> threads;
    for (size_t i = 0; i < ray_count; ++i) {
        threads.emplace_back(worker, i);
    }
    for (auto& t : threads) t.join();
    //WorkerContext ctx{
    //    rays,              // 射线数组
    //    precomputed_tris,  // 预计算的三角形
    //    should_permute,    // 配置变量
    //    receiver_pos,      // 接收机位置
    //    receiver_radius,   // 接收机半径
    //    freqs,             // 频率数组
    //    reflection_coeff,  // 反射系数
    //    c,      // 光速 c (可以直接写数值)
    //    // 下面是引用传递的变量
    //    total_aabb_tests,
    //    total_tri_tests,
    //    hit_count,
    //    receiver_hits,
    //    hit_mutex
    //};
    //std::cout << "🚀 开始并行计算..." << std::endl;
    //#pragma omp parallel for schedule(dynamic)
    //for (int i = 0; i < rays.size(); ++i) {
    //    trace_ray_worker(i, bvh, ctx);
    //}
//因为后面发现坐标不一致了就换了，换成了上面的新方法，三角面普遍减少，但好像这个原始的也可以
//Subsequently, a coordinate inconsistency was identified, prompting a switch to the novel method introduced above. This replacement generally led to a reduction in the number of triangular primitives, while the original approach remained technically viable.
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
    //            /*oss << "[Ray " << idx << "] Bounce " << bounce << " Intersection found\n"
    //                << "  primitive: " << prim_id << "\n"
    //                << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
    //                << "  AABB tests: " << stats.aabb_tests
    //                << ", Tri tests: " << tri_tests << "\n\n";*/
    //            hit_count += 1;
    //            float dist_to_hit = length(P - ray_origin);
    //            float dist = std::max(dist_to_hit, 0.001f); // 最小 1mm
    //            ray_time += dist / c;
    //            // ---- 能量衰减 ----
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
    //    } {
    //        std::lock_guard<std::mutex> lock(hit_mutex);
    //        std::cout << oss.str();
    //    }
    //};


    std::cout << "111";
    //std::cout << "电磁效应计算" << std::endl;
    //------------------------------------电磁效应计算-------------------------------------------
    // ----------------- 网格采样参数 -----------------
    //auto root_bbox = bvh.nodes[0].get_bbox();
    //float xmin = root_bbox.min[0], xmax = root_bbox.max[0];
    //float ymin = root_bbox.min[1], ymax = root_bbox.max[1];
    //float zmin = 0, zmax = root_bbox.max[1];
    //int nx = 101, ny = 101;    
    //float nz = 15;     // 采样高度（米）
    //std::vector<Vec3> sample_points;
    //sample_points.reserve((size_t)nx * ny);
    //for (int iz = 0; iz < nz; ++iz) {
    //    float z = zmin + (zmax - zmin) * (float)iz / (float)(nz - 1);
    //    for (int iy = 0; iy < ny; ++iy) {
    //        float y = ymin + (ymax - ymin) * (float)iy / (float)(ny - 1);
    //        for (int ix = 0; ix < nx; ++ix) {
    //            float x = xmin + (xmax - xmin) * (float)ix / (float)(nx - 1);
    //            sample_points.emplace_back(x, y, z);
    //        }
    //    }
    //}
    //size_t num_samples = sample_points.size();
    //constexpr float FIXED_EPS = 0.001f; // 1 mm 固定偏移，用于反射和折射起点
    //constexpr float EPS_TIR = 1e-6f;
    //// ----------------- 多线程本地累加数组 -----------------
    /*unsigned int max_threads = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::vector<complexf>> all_locals(max_threads, std::vector<complexf>(num_samples, complexf(0.0f, 0.0f)));
    static std::atomic<int> next_thread_id{ 0 };
    std::atomic<size_t> next_ray{ 0 };*/
    std::cout << "***********************************************************************"<<std::endl;
    //auto worker = [&]() {
    //    // 每个线程唯一 ID  best function
    //    static thread_local int thread_id = -1;
    //    static thread_local bool assigned = false;
    //    if (!assigned) {
    //        thread_id = next_thread_id.fetch_add(1);
    //        assigned = true;
    //    }
    //    size_t idx;
    //    while ((idx = next_ray.fetch_add(1)) < rays.size()) {
    //        auto& ray = rays[idx];
    //        Vec3 ray_origin = ray.org;
    //        Vec3 ray_dir = normalize(ray.dir);
    //        float ray_time = 0.0f;
    //        float total_dist = 0.0f;
    //        float current_energy_factor = 1.0f;
    //        constexpr size_t max_bounces = 3;
    //        constexpr float EPS_TIR = 1e-6f;
    //        std::ostringstream local_oss;
    //        for (size_t bounce = 0; bounce < max_bounces; ++bounce) {
    //            size_t tri_tests = 0;
    //            size_t prim_report_id = invalid_id;
    //            size_t prim_local_index = invalid_id;
    //            Scalar u = 0, v = 0;
    //            const PrecomputedTri* hit_tri = nullptr;
    //            bvh::v2::SmallStack<Bvh::Index, stack_size> stack;
    //            RayTraversalStats stats;
    //            Ray current_ray(ray_origin, ray_dir);
    //            current_ray.tmin = 1e-4f;
    //            current_ray.tmax = 1e30f;
    //            // 1. BVH 相交检测
    //            bvh.intersect<false, use_robust_traversal>(
    //                current_ray, bvh.get_root().index, stack,
    //                [&](size_t begin, size_t end) {
    //                    bool hit_any = false;
    //                    for (size_t i = begin; i < end; ++i) {
    //                        ++tri_tests;
    //                        if (auto hit = precomputed_tris[i].intersect(current_ray)) {
    //                            prim_local_index = i;
    //                            prim_report_id = should_permute ? bvh.prim_ids[i] : i;
    //                            std::tie(u, v) = *hit;
    //                            hit_tri = &precomputed_tris[i];
    //                            hit_any = true;
    //                            Vec3 A = hit_tri->p0;
    //                            Vec3 B = hit_tri->p0 - hit_tri->e1;
    //                            Vec3 C = hit_tri->p0 + hit_tri->e2;
    //                            Vec3 P_original = (1.0f - u - v) * A + u * B + v * C;
    //                            Scalar t = length(P_original - current_ray.org);
    //                            current_ray.tmax = t;
    //                        }
    //                    }
    //                    return hit_any;
    //                },
    //                [&](const auto&, const auto&) {},
    //                    stats
    //                    );
    //            if (prim_local_index == invalid_id) {
    //                total_aabb_tests += stats.aabb_tests;
    //                total_tri_tests += tri_tests;
    //                break;
    //            }
    //            // 2. 几何信息计算
    //            Vec3 A = hit_tri->p0;
    //            Vec3 B = hit_tri->p0 - hit_tri->e1;
    //            Vec3 C = hit_tri->p0 + hit_tri->e2;
    //            Vec3 P = (1.0f - u - v) * A + u * B + v * C;
    //            // 3. 材质与法线
    //            int mat_id = hit_tri->material_id;
    //            auto& mat = material_table[mat_id];
    //            Vec3 N_raw = hit_tri->normal();
    //            Vec3 N_reflect = N_raw;
    //            bool is_back_face = dot(ray_dir, N_reflect) > 0;
    //            if (is_back_face) N_reflect = -N_reflect;
    //            // 4. 动态 eps
    //            float dist_to_hit = length(P - ray_origin);
    //            float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
    //            total_dist += dist_to_hit;
    //            ray_time += dist_to_hit / c;
    //            float geometric_loss = 1.0f / (total_dist * total_dist + 1e-6f);
    //            float incident_energy = current_energy_factor * geometric_loss;
    //            // 5. 反射场强累加
    //            float scale = 0.1f;
    //            float reflected_energy_for_scatter = incident_energy * mat.reflectivity * scale;
    //            for (size_t si = 0; si < num_samples; ++si) {
    //                Vec3 diff = sample_points[si] - P;
    //                float r2 = std::max(0.01f, dot(diff, diff));
    //                all_locals[thread_id][si] += complexf(reflected_energy_for_scatter / r2, 0.0f);
    //            }
    //            // 6. 折射 / TIR
    //            if (mat.transmissivity > 0.0f) {
    //                float n1 = 1.0f;
    //                float n2 = mat.refractive_index;
    //                Vec3 N_trans = N_raw;
    //                if (dot(ray_dir, N_trans) > 0) {
    //                    std::swap(n1, n2);
    //                    N_trans = -N_trans;
    //                }
    //                Vec3 I = ray_dir;
    //                float cosi = std::clamp(-dot(I, N_trans), -1.0f, 1.0f);
    //                float eta = n1 / n2;
    //                float k = 1.0f - eta * eta * (1.0f - cosi * cosi);
    //                if (k >= -EPS_TIR) {
    //                    float trans_energy_for_scatter = incident_energy * mat.transmissivity * scale;
    //                    Vec3 refr_origin = P - eps * N_trans;
    //                    for (size_t si = 0; si < num_samples; ++si) {
    //                        Vec3 diff = sample_points[si] - refr_origin;
    //                        float r2 = std::max(0.01f, dot(diff, diff));
    //                        all_locals[thread_id][si] += complexf(trans_energy_for_scatter / r2, 0.0f);
    //                    }
    //                }
    //            }
    //            // 7. 更新统计
    //            total_aabb_tests += stats.aabb_tests;
    //            total_tri_tests += tri_tests;
    //            hit_count += 1;
    //            ray_hit_counter[idx]++;
    //            // 8. 准备下一次循环（反射）
    //            if (bounce < max_bounces - 1) {
    //                local_oss << "[Ray " << idx << "] Bounce " << bounce << " Intersection found\n"
    //                    << "  primitive: " << prim_report_id << "\n"
    //                    << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
    //                    << "  eps_used: " << eps << "\n"
    //                    << "  AABB tests: " << stats.aabb_tests
    //                    << ", Tri tests: " << tri_tests << "\n\n";
    //                current_energy_factor *= mat.reflectivity;
    //                if (current_energy_factor < 1e-5f) break;
    //                Vec3 new_origin = P + eps * N_reflect;
    //                Vec3 new_dir = normalize(ray_dir - 2.0f * dot(ray_dir, N_reflect) * N_reflect);
    //                ray_origin = new_origin;
    //                ray_dir = new_dir;
    //                local_oss << "[Ray " << idx << "] Reflection "
    //                    << bounce << " -> " << (bounce + 1)
    //                    << "  Origin: (" << new_origin[0] << ", "
    //                    << new_origin[1] << ", " << new_origin[2] << ")"
    //                    << ", Energy: " << current_energy_factor << "\n\n";
    //                {
    //                    std::lock_guard<std::mutex> lock(cout_mutex);
    //                    std::cout << local_oss.str();
    //                }
    //                local_oss.str("");
    //            }
    //            else {
    //                // 最后一跳日志
    //                local_oss << "[Ray " << idx << "] Bounce " << bounce << " Intersection found\n"
    //                    << "  primitive: " << prim_report_id << "\n"
    //                    << "  hit_point: (" << P[0] << ", " << P[1] << ", " << P[2] << ")\n"
    //                    << "  eps_used: " << eps << "\n"
    //                    << "  AABB tests: " << stats.aabb_tests
    //                    << ", Tri tests: " << tri_tests << "\n\n";
    //                {
    //                    std::lock_guard<std::mutex> lock(cout_mutex);
    //                    std::cout << local_oss.str();
    //                }
    //            }
    //        } // end bounce
    //    } // end while next_ray
    //};
    std::cout << "----------------------------------------------------------------------------"<<std::endl;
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
    
    //std::vector<std::thread> threads;
    //for (unsigned int t = 0; t < max_threads; ++t)
    //    threads.emplace_back(worker); // 注意这里没有传 t
    //for (auto& t : threads) t.join();
   // // ----------------- 汇总多线程数组 -----------------
   // std::vector<complexf> total_field(num_samples, complexf(0.0f, 0.0f));
   // for (unsigned int t = 0; t < max_threads; ++t) {
   //     for (size_t i = 0; i < num_samples; ++i)
   //         total_field[i] += all_locals[t][i];
   // }
   //save_field_csv(total_field, nx, ny, nz, xmin, xmax, ymin, ymax, zmin, zmax);
    std::cout << "[Stat] Total AABB tests: " << total_aabb_tests.load() << "\n";
    std::cout << "[Stat] Total Triangle tests: " << total_tri_tests.load() << "\n";
    std::cout << "[Stat] Avg AABB per ray: " << (double(total_aabb_tests.load()) / rays.size()) << "\n";
    std::cout << "[Stat] Avg Triangle per ray: " << (double(total_tri_tests.load()) / rays.size()) << "\n";
    std::cout << "[Stat] hit_count all ray: " << hit_count.load() << "\n";
    size_t rays_with_hit = 0;
    for(int i=0; i<num_rays;++i){
        if (ray_hit_counter[i] > 0)
            rays_with_hit++;
    }
    std::cout << "Rays with at least one hit = "<< rays_with_hit << std::endl;
    std::cout << "\n========= Receiver Summary =========\n";
    //std::cout << "Total hits: " << receiver_hits.size() << "\n";
    if (!receiver_hits.empty()) {
        float total_energy = 0.0f;
        for (auto& h : receiver_hits) {
            total_energy += h.energy;
            std::cout << "  [Ray " << h.ray_id << "] "
                << "Bounce: " << h.bounce
                << ", hit_point: (" << h.hit_point[0] << ", "
                << h.hit_point[1] << ", " << h.hit_point[2] << ")\n";
        }
        std::cout << "击中Rx的总次数: " << receiver_hits.size() << std::endl;
        std::cout << "Average Energy: " << (total_energy / receiver_hits.size()) << "\n";
    }
    auto end_time2 = std::chrono::high_resolution_clock::now();
    std::cout << "end_time2:" << get_time_with_ms() << std::endl;
    auto duration2 = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time2 - end_time
        ).count();
    std::cout << "总用时耗时: " << duration2 << " 毫秒" << std::endl;
    return 0;
}

