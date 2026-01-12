#pragma once
#include "bvh/v2/common_types.h"

inline void save_field_csv(const std::vector<complexf>& total_field,int nx, int ny, int nz,
    float xmin, float xmax,
    float ymin, float ymax,
    float zmin, float zmax,
    const std::string& filename = "E:\\project\\excel_fs\\final\\mountain_improved_test.csv")
{
    std::ofstream fout(filename);
    if (!fout.is_open()) {
        std::cerr << "Failed to open " << filename << std::endl;
        return;
    }
    fout << "x,y,z,|E|\n";

    for (int iz = 0; iz < nz; ++iz) {
        float z = zmin + (zmax - zmin) * iz / float(nz - 1);
        for (int iy = 0; iy < ny; ++iy) {
            float y = ymin + (ymax - ymin) * iy / float(ny - 1);
            for (int ix = 0; ix < nx; ++ix) {
                float x = xmin + (xmax - xmin) * ix / float(nx - 1);
                size_t idx = iz * (nx * ny) + iy * nx + ix; // 3D展平索引
                float magnitude = std::abs(total_field[idx]);
                fout << x << "," << y << "," << z << "," << magnitude << "\n";
            }
        }
    }
    fout.close();
    std::cout << "Field saved to " << filename << std::endl;
}

inline void add_grid_plane_mat(std::vector<Tri>& tris, Vec3 origin, Vec3 dx, Vec3 dy, int seg_x, int seg_y, int material_id) {
    // 遍历生成网格
    for (int i = 0; i < seg_x; ++i) {
        for (int j = 0; j < seg_y; ++j) {
            Vec3 p0 = origin + dx * (i / float(seg_x)) + dy * (j / float(seg_y));
            Vec3 p1 = p0 + dx / float(seg_x);
            Vec3 p2 = p0 + dy / float(seg_y);
            Vec3 p3 = p0 + dx / float(seg_x) + dy / float(seg_y);
            tris.emplace_back(p0, p1, p2, material_id);
            tris.emplace_back(p1, p3, p2, material_id);
        }
    }
}

inline std::vector<Tri> generate_box_realistic_material(float x_min, float y_min, float z_min,
    float x_max, float y_max, float z_max,
    int segs_x = 1, int segs_y = 1, int segs_z = 1,
    int material_id = 0) // 新增材质参数
{
    std::vector<Tri> tris;
    float len_x = x_max - x_min;
    float len_y = y_max - y_min;
    float len_z = z_max - z_min;
    // +Z
    add_grid_plane_mat(tris, { x_min, y_min, z_max }, { len_x, 0, 0 }, { 0, len_y, 0 }, segs_x, segs_y, material_id);
    // -Z
    add_grid_plane_mat(tris, { x_min, y_min, z_min }, { 0, len_y, 0 }, { len_x, 0, 0 }, segs_y, segs_x, material_id);
    // +Y
    add_grid_plane_mat(tris, { x_min, y_max, z_min }, { 0, 0, len_z }, { len_x, 0, 0 }, segs_z, segs_x, material_id);
    // -Y
    add_grid_plane_mat(tris, { x_min, y_min, z_min }, { len_x, 0, 0 }, { 0, 0, len_z }, segs_x, segs_z, material_id);
    // +X
    add_grid_plane_mat(tris, { x_max, y_min, z_min }, { 0, len_y, 0 }, { 0, 0, len_z }, segs_y, segs_z, material_id);
    // -X
    add_grid_plane_mat(tris, { x_min, y_min, z_min }, { 0, 0, len_z }, { 0, len_y, 0 }, segs_z, segs_y, material_id);
    return tris;
}

inline std::string get_time_with_ms() {
    using namespace std::chrono;

    auto now = system_clock::now();
    auto now_sec = time_point_cast<seconds>(now);
    auto ms = duration_cast<milliseconds>(now - now_sec).count();

    std::time_t now_c = system_clock::to_time_t(now_sec);
    std::tm local_tm = *std::localtime(&now_c);

    std::stringstream ss;
    ss << std::put_time(&local_tm, "%H:%M:%S")
        << "." << std::setfill('0') << std::setw(3) << ms;
    return ss.str();
}

inline void print_vec(const Vec3& v) {
    std::cout << "(" << v[0] << ", " << v[1] << ", " << v[2] << ")";
}

inline void print_bbox(const BBox& bbox) {
    std::cout << "min = "; print_vec(bbox.min);
    std::cout << ", max = "; print_vec(bbox.max);
    std::cout << std::endl;
}

inline uint32_t expand_bits(uint32_t v) {
    v = (v * 0x00010001u) & 0xFF0000FFu;
    v = (v * 0x00000101u) & 0x0F00F00Fu;
    v = (v * 0x00000011u) & 0xC30C30C3u;
    v = (v * 0x00000005u) & 0x49249249u;
    return v;
}

inline uint32_t encode_morton3D(float x, float y, float z) {
    x = std::min(std::max(x * 1024.0f, 0.0f), 1023.0f);
    y = std::min(std::max(y * 1024.0f, 0.0f), 1023.0f);
    z = std::min(std::max(z * 1024.0f, 0.0f), 1023.0f);
    uint32_t xx = expand_bits(static_cast<uint32_t>(x));
    uint32_t yy = expand_bits(static_cast<uint32_t>(y));
    uint32_t zz = expand_bits(static_cast<uint32_t>(z));
    return (xx << 2) | (yy << 1) | zz;
}

inline uint32_t compute_morton_code(const Vec3& p, const BBox& global_bbox) {
    auto clamp01 = [&](float v) { return std::min(1.0f, std::max(0.0f, v)); };
    Vec3 normalized = (p - global_bbox.min) / (global_bbox.max - global_bbox.min);

    auto expand_bits = [](uint32_t v) {
        v = (v * 0x00010001u) & 0xFF0000FFu;
        v = (v * 0x00000101u) & 0x0F00F00Fu;
        v = (v * 0x00000011u) & 0xC30C30C3u;
        v = (v * 0x00000005u) & 0x49249249u;
        return v;
    };

    uint32_t x = expand_bits(uint32_t(clamp01(normalized[0]) * 1023.0f));
    uint32_t y = expand_bits(uint32_t(clamp01(normalized[1]) * 1023.0f));
    uint32_t z = expand_bits(uint32_t(clamp01(normalized[2]) * 1023.0f));

    return (x << 2) + (y << 1) + z;
}

inline uint64_t morton3D(float x, float y, float z) {
    // 假设输入坐标已归一化到 [0, 1]，可根据需要扩展
    x = std::min(std::max(x * 1024.0f, 0.0f), 1023.0f);
    y = std::min(std::max(y * 1024.0f, 0.0f), 1023.0f);
    z = std::min(std::max(z * 1024.0f, 0.0f), 1023.0f);

    uint32_t xx = expand_bits(static_cast<uint32_t>(x));
    uint32_t yy = expand_bits(static_cast<uint32_t>(y));
    uint32_t zz = expand_bits(static_cast<uint32_t>(z));

    return (static_cast<uint64_t>(xx) << 2) |
        (static_cast<uint64_t>(yy) << 1) |
        (static_cast<uint64_t>(zz) << 0);
}

// overload for Vec3
inline uint64_t morton3D(const Vec3& p) {
    return morton3D(p[0], p[1], p[2]);
}

// 读取纯数字格式的地形文件
inline std::vector<Tri> load_terrain(const std::string& filename) {
    std::vector<Tri> tris;
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "❌ 无法打开地形文件: " << filename << std::endl;
        return tris;
    }
    size_t num_tris;
    file >> num_tris; // 读取第一行的总数
    tris.reserve(num_tris);
    float x0, y0, z0, x1, y1, z1, x2, y2, z2;
    int mat;
    while (file >> x0 >> y0 >> z0 >> x1 >> y1 >> z1 >> x2 >> y2 >> z2 >> mat) {
        tris.emplace_back(
            Vec3(x0, y0, z0),
            Vec3(x1, y1, z1),
            Vec3(x2, y2, z2),
            mat
        );
    }
    std::cout << "地形加载完成，共 " << tris.size() << " 个三角面" << std::endl;
    return tris;
}

inline void trace_ray_worker(size_t idx, const Bvh& bvh,  WorkerContext& ctx) {
    // 原有常量定义
    constexpr size_t max_bounces = 3;
    constexpr size_t stack_size = 64;
    constexpr size_t invalid_id = std::numeric_limits<size_t>::max();
    auto& ray = ctx.rays[idx];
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
        static constexpr bool use_robust_traversal = false; // 假设你的配置
        bvh.intersect<false, use_robust_traversal>(
            current_ray, bvh.get_root().index, stack,
            [&](size_t begin, size_t end) {
                for (size_t i = begin; i < end; ++i) {
                    ++tri_tests;
                    // should_permute 变成 ctx.should_permute
                    size_t j = ctx.should_permute ? i : bvh.prim_ids[i];
                    // precomputed_tris 变成 ctx.precomputed_tris
                    if (auto hit = ctx.precomputed_tris[j].intersect(current_ray)) {
                        prim_id = j;
                        std::tie(u, v) = *hit;
                        hit_tri = &ctx.precomputed_tris[j];
                        Vec3 A = hit_tri->p0;
                        Vec3 B = hit_tri->p0 - hit_tri->e1;
                        Vec3 C = hit_tri->p0 + hit_tri->e2;
                        Vec3 P = (1 - u - v) * A + u * B + v * C;
                        //using bvh::v2::length; 
                        Scalar t = length(P - current_ray.org);
                        current_ray.tmax = t;
                    }
                }
                return prim_id != invalid_id;
            },
            [&](const auto&, const auto&) {},
                stats
                );
        ctx.total_aabb_tests += stats.aabb_tests;
        ctx.total_tri_tests += tri_tests;
        // ======== 命中处理 ========
        if (prim_id != invalid_id) {
            Vec3 A = hit_tri->p0;
            Vec3 B = hit_tri->p0 - hit_tri->e1;
            Vec3 C = hit_tri->p0 + hit_tri->e2;
            Vec3 P = u * B + v * C + (1 - u - v) * A;
            ctx.hit_count += 1; // ctx.
            using bvh::v2::length;
            float dist_to_hit = length(P - ray_origin);
            float dist = std::max(dist_to_hit, 0.001f);
            ray_time += dist / ctx.c; // ctx.c
            // ---- 能量衰减 ----
            float scale = 0.1f;
            ray_energy *= ctx.reflection_coeff * scale / (dist * dist); // ctx.
            // ---- 检测接收机命中 ----
            Vec3 dir = P - ctx.receiver_pos; // ctx.
            if (length(dir) < ctx.receiver_radius && dir[2] > 0) {
                std::lock_guard<std::mutex> lock(ctx.hit_mutex); // ctx.
                for (float f : ctx.freqs) {
                    // 这里的 HitRecord 结构体你自己应该定义了
                    ctx.receiver_hits.push_back({ ray_time, ray_energy, bounce, f, idx, P });
                }
            }
            // ======== 反射处理 ========
            Vec3 N = hit_tri->normal();
            using bvh::v2::dot;
            float eps = std::clamp(0.01f * dist_to_hit, 0.001f, 0.01f);
            ray_origin = P + eps * N;
            ray_dir = ray_dir - 2.0f * dot(ray_dir, N) * N;
        }
        else {
            break;
        }
    }
    // 输出日志
    if (!oss.str().empty()) { 
        std::lock_guard<std::mutex> lock(ctx.hit_mutex);
        std::cout << oss.str();
    }
}

