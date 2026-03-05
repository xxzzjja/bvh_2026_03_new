#pragma once
#include <vector>
#include <bvh/v2/vec.h>
#include <bvh/v2/ray.h>
#include <bvh/v2/node.h>
#include <bvh/v2/tri.h>
#include <bvh/v2/FastNoiseLite.h>
#include<math.h>
#include <random>
#define M_PI 3.14159265358979323846
using Scalar = float;
//3是维度
using Vec3 = bvh::v2::Vec<Scalar, 3>;
using BBox = bvh::v2::BBox<Scalar, 3>;
using Tri = bvh::v2::Tri<Scalar, 3>;
// 生成立方体模型
inline std::vector<Tri> generate_cube(float size) {
    std::vector<Tri> tris;
    float h = size / 2;
    Vec3 v[8] = {
        Vec3(-h, -h, -h), Vec3(h, -h, -h), Vec3(h, h, -h), Vec3(-h, h, -h),
        Vec3(-h, -h, h),  Vec3(h, -h, h),  Vec3(h, h, h),  Vec3(-h, h, h)
    };
    auto add_face = [&](int a, int b, int c, int d) {
        tris.emplace_back(v[a], v[b], v[c]);
        tris.emplace_back(v[a], v[c], v[d]);
    };
    add_face(0, 1, 2, 3); add_face(4, 5, 1, 0);
    add_face(7, 6, 5, 4); add_face(3, 2, 6, 7);
    add_face(4, 0, 3, 7); add_face(1, 5, 6, 2);
    return tris;
}
// 生成一个立方体盒子（三角形列表）
inline std::vector<Tri> generate_box(float x_min, float y_min, float z_min,
    float x_max, float y_max, float z_max) {
    std::vector<Tri> tris;
    Vec3 v[8] = {
        {x_min, y_min, z_min}, {x_max, y_min, z_min},
        {x_max, y_max, z_min}, {x_min, y_max, z_min},
        {x_min, y_min, z_max}, {x_max, y_min, z_max},
        {x_max, y_max, z_max}, {x_min, y_max, z_max},
    };

    tris.emplace_back(v[0], v[1], v[2]); tris.emplace_back(v[0], v[2], v[3]);
    tris.emplace_back(v[4], v[5], v[6]); tris.emplace_back(v[4], v[6], v[7]);
    tris.emplace_back(v[0], v[4], v[5]); tris.emplace_back(v[0], v[5], v[1]);
    tris.emplace_back(v[3], v[2], v[6]); tris.emplace_back(v[3], v[6], v[7]);
    tris.emplace_back(v[0], v[3], v[7]); tris.emplace_back(v[0], v[7], v[4]);
    tris.emplace_back(v[1], v[5], v[6]); tris.emplace_back(v[1], v[6], v[2]);

    return tris;
}
// 加了材质
inline std::vector<Tri> generate_box_material(float x_min, float y_min, float z_min,
    float x_max, float y_max, float z_max,
    int material_id = 0) { // 新增材质参数
    std::vector<Tri> tris;
    Vec3 v[8] = {
        {x_min, y_min, z_min}, {x_max, y_min, z_min},
        {x_max, y_max, z_min}, {x_min, y_max, z_min},
        {x_min, y_min, z_max}, {x_max, y_min, z_max},
        {x_max, y_max, z_max}, {x_min, y_max, z_max},
    };

    tris.emplace_back(v[0], v[1], v[2], material_id); tris.emplace_back(v[0], v[2], v[3], material_id);
    tris.emplace_back(v[4], v[5], v[6], material_id); tris.emplace_back(v[4], v[6], v[7], material_id);
    tris.emplace_back(v[0], v[4], v[5], material_id); tris.emplace_back(v[0], v[5], v[1], material_id);
    tris.emplace_back(v[3], v[2], v[6], material_id); tris.emplace_back(v[3], v[6], v[7], material_id);
    tris.emplace_back(v[0], v[3], v[7], material_id); tris.emplace_back(v[0], v[7], v[4], material_id);
    tris.emplace_back(v[1], v[5], v[6], material_id); tris.emplace_back(v[1], v[6], v[2], material_id);

    return tris;
}


inline std::vector<Tri> generate_realistic_building_scene(
    int main_units = 25, int sub_divs = 8,
    float unit_w = 2.0f, float unit_d = 2.0f,
    float base_h = 3.0f, float vary_h = 2.5f,
    float spacing = 0.3f)
{
    std::vector<Tri> tris;

    std::default_random_engine rng(12345);
    std::uniform_real_distribution<float> offset_dist(-0.5f, 0.5f);
    std::uniform_real_distribution<float> height_noise(-0.7f, 0.7f);

    auto add_building_unit = [&](float x, float y, float base_height, float roof_height) {
        float base_z = 0.0f;
        float mid_z = base_height;
        float top_z = mid_z + roof_height;

        // 盒子主体
        auto main_box = generate_box(x, y, base_z, x + unit_w, y + unit_d, mid_z);
        tris.insert(tris.end(), main_box.begin(), main_box.end());

        // 屋顶四个三角斜坡（顶点为屋顶中心）
        Vec3 roof_peak(x + unit_w * 0.5f, y + unit_d * 0.5f, top_z);

        tris.emplace_back(Vec3(x, y, mid_z), Vec3(x + unit_w, y, mid_z), roof_peak);
        tris.emplace_back(Vec3(x + unit_w, y, mid_z), Vec3(x + unit_w, y + unit_d, mid_z), roof_peak);
        tris.emplace_back(Vec3(x + unit_w, y + unit_d, mid_z), Vec3(x, y + unit_d, mid_z), roof_peak);
        tris.emplace_back(Vec3(x, y + unit_d, mid_z), Vec3(x, y, mid_z), roof_peak);
    };

    float step_x = unit_w + spacing;
    float step_y = unit_d + spacing;

    // 生成错落建筑
    for (int i = 0; i < main_units; ++i) {
        for (int j = 0; j < main_units; ++j) {
            float x = j * step_x + offset_dist(rng);
            float y = i * step_y + offset_dist(rng);

            float base_height = base_h + height_noise(rng);
            float roof_height = vary_h * (0.5f + height_noise(rng) * 0.5f);

            add_building_unit(x, y, base_height, roof_height);
        }
    }

    // 生成地面
    float ground_size_x = main_units * step_x;
    float ground_size_y = main_units * step_y;
    int ground_tiles = main_units * sub_divs;
    float tile_size_x = ground_size_x / ground_tiles;
    float tile_size_y = ground_size_y / ground_tiles;

    for (int i = 0; i < ground_tiles; ++i) {
        for (int j = 0; j < ground_tiles; ++j) {
            float x = i * tile_size_x;
            float y = j * tile_size_y;
            float z = 0.02f * sin(x * 0.3f) * cos(y * 0.3f);

            tris.emplace_back(Vec3(x, y, z), Vec3(x + tile_size_x, y, z), Vec3(x, y + tile_size_y, z));
            tris.emplace_back(Vec3(x + tile_size_x, y, z), Vec3(x + tile_size_x, y + tile_size_y, z), Vec3(x, y + tile_size_y, z));
        }
    }

    // 生成围墙
    float wall_height = base_h * 1.2f;
    float wall_thickness = 0.8f;

    auto left_wall = generate_box(-wall_thickness, 0.0f, 0.0f, 0.0f, ground_size_y, wall_height);
    tris.insert(tris.end(), left_wall.begin(), left_wall.end());

    auto right_wall = generate_box(ground_size_x, 0.0f, 0.0f, ground_size_x + wall_thickness, ground_size_y, wall_height);
    tris.insert(tris.end(), right_wall.begin(), right_wall.end());

    auto front_wall = generate_box(0.0f, -wall_thickness, 0.0f, ground_size_x, 0.0f, wall_height);
    tris.insert(tris.end(), front_wall.begin(), front_wall.end());

    auto back_wall = generate_box(0.0f, ground_size_y, 0.0f, ground_size_x, ground_size_y + wall_thickness, wall_height);
    tris.insert(tris.end(), back_wall.begin(), back_wall.end());

    // 打印三角面统计
    std::cout << "[Info] Total triangles generated: " << tris.size() << std::endl;

    return tris;
}
// 辅助函数：在一个矩形平面上生成网格

//自适应划分三角面
inline void add_grid_plane(std::vector<Tri>& tris,
    const Vec3& origin, const Vec3& u_axis, const Vec3& v_axis,
    int segs_u, int segs_v)
{
    Vec3 u_step = u_axis / (float)segs_u;
    Vec3 v_step = v_axis / (float)segs_v;

    for (int i = 0; i < segs_u; ++i) {
        for (int j = 0; j < segs_v; ++j) {
            Vec3 v0 = origin + u_step * (float)i + v_step * (float)j;
            Vec3 v1 = origin + u_step * (float)(i + 1) + v_step * (float)j;
            Vec3 v2 = origin + u_step * (float)(i + 1) + v_step * (float)(j + 1);
            Vec3 v3 = origin + u_step * (float)i + v_step * (float)(j + 1);
            // 添加两个三角面 (确保法线朝外 - 顺序 v0,v1,v2,v3)
            tris.emplace_back(v0, v1, v2);
            tris.emplace_back(v0, v2, v3);
        }
    }
}

inline std::vector<Tri> generate_box_realistic(float x_min, float y_min, float z_min,
    float x_max, float y_max, float z_max,
    int segs_x = 1, int segs_y = 1, int segs_z = 1)
{
    std::vector<Tri> tris;
    // 计算尺寸
    float len_x = x_max - x_min;
    float len_y = y_max - y_min;
    float len_z = z_max - z_min;
    // 1. +Z (顶面, 法线 0,0,1)
    add_grid_plane(tris, { x_min, y_min, z_max }, { len_x, 0, 0 }, { 0, len_y, 0 }, segs_x, segs_y);
    // 2. -Z (底面, 法线 0,0,-1)
    add_grid_plane(tris, { x_min, y_min, z_min }, { 0, len_y, 0 }, { len_x, 0, 0 }, segs_y, segs_x);
    // 3. +Y (前, 法线 0,1,0) <-- 已修正
    add_grid_plane(tris, { x_min, y_max, z_min }, { 0, 0, len_z }, { len_x, 0, 0 }, segs_z, segs_x);
    // 4. -Y (后, 法线 0,-1,0) <-- 已修正
    add_grid_plane(tris, { x_min, y_min, z_min }, { len_x, 0, 0 }, { 0, 0, len_z }, segs_x, segs_z);
    // 5. +X (右, 法线 1,0,0)
    add_grid_plane(tris, { x_max, y_min, z_min }, { 0, len_y, 0 }, { 0, 0, len_z }, segs_y, segs_z);
    // 6. -X (左, 法线 -1,0,0)
    add_grid_plane(tris, { x_min, y_min, z_min }, { 0, 0, len_z }, { 0, len_y, 0 }, segs_z, segs_y);
    return tris;
}
//小区新
inline std::vector<Tri> generate_realistic_residential_scene1() {
    std::vector<Tri> tris;
    std::default_random_engine rng(12345);
    std::uniform_real_distribution<float> pos_jitter(-5.0f, 5.0f);
    // 辅助函数：生成住宅楼（朝向正左面）
    auto add_residential_building = [&](float x, float y) {
        const float length = 15.0f;  // 东西方向长边
        const float width = 8.0f;    // 南北方向短边
        const float height = 12.0f;
        auto main = generate_box_realistic(x, y, 0, x + length, y + width, height, 4, 2, 3);
        tris.insert(tris.end(), main.begin(), main.end());
        const float door_w = 1.2f, door_h = 2.2f;
        for (int i = 0; i < 2; ++i) {
            const float door_x = x + 3.0f + i * 9.0f;
            tris.emplace_back(Vec3(door_x, y, 0), Vec3(door_x + door_w, y, 0), Vec3(door_x, y, door_h));
            tris.emplace_back(Vec3(door_x + door_w, y, 0), Vec3(door_x + door_w, y, door_h), Vec3(door_x, y, door_h));
            // 北侧门
            tris.emplace_back(Vec3(door_x, y + width, 0), Vec3(door_x + door_w, y + width, 0), Vec3(door_x, y + width, door_h));
            tris.emplace_back(Vec3(door_x + door_w, y + width, 0), Vec3(door_x + door_w, y + width, door_h), Vec3(door_x, y + width, door_h));
        }
        // 窗户（沿东西长边）
        const float win_w = 1.5f, win_h = 1.2f, gap = 0.8f;
        const int win_per_side = 6;
        const float win_start = x + gap;
        const float win_step = (length - 2 * gap) / (win_per_side - 1);
        for (int i = 0; i < win_per_side; ++i) {
            const float wx = win_start + i * win_step;
            for (int z = 1; z <= 2; ++z) {  // 2层窗户
                const float wz = 1.5f + z * 3.0f;
                // 南侧窗
                tris.emplace_back(Vec3(wx, y, wz), Vec3(wx + win_w, y, wz), Vec3(wx, y, wz + win_h));
                tris.emplace_back(Vec3(wx + win_w, y, wz), Vec3(wx + win_w, y, wz + win_h), Vec3(wx, y, wz + win_h));
                // 北侧窗
                tris.emplace_back(Vec3(wx, y + width, wz), Vec3(wx + win_w, y + width, wz), Vec3(wx, y + width, wz + win_h));
                tris.emplace_back(Vec3(wx + win_w, y + width, wz), Vec3(wx + win_w, y + width, wz + win_h), Vec3(wx, y + width, wz + win_h));
            }
        }
        // 平顶女儿墙 
        auto roof = generate_box_realistic(x - 0.5f, y - 0.5f, height, x + length + 0.5f, y + width + 0.5f, height + 1.0f, 4, 2, 1);
        tris.insert(tris.end(), roof.begin(), roof.end());
    };
    // 辅助函数：生成社区设施
    auto add_community_facility = [&](const Vec3& center) {
        // 主体L型结构 
        const float main_w = 12.0f, main_d = 8.0f, main_h = 6.0f;
        auto main = generate_box_realistic(
            center[0] - main_w / 2, center[1] - main_d / 2, 0,
            center[0] + main_w / 2, center[1] + main_d / 2, main_h,
            3, 2, 2 // 细分 (x, y, z)
        );
        tris.insert(tris.end(), main.begin(), main.end());
        const float wing_w = 8.0f, wing_d = 6.0f;
        auto wing = generate_box_realistic(
            center[0] - main_w / 2, center[1] + main_d / 2, 0,
            center[0] - main_w / 2 + wing_w, center[1] + main_d / 2 + wing_d, main_h,
            2, 2, 2 // 细分 (x, y, z)
        );
        tris.insert(tris.end(), wing.begin(), wing.end());
        auto plaza = generate_box_realistic(
            center[0] - main_w, center[1] - main_d * 1.5f, -0.1f,
            center[0] + main_w, center[1], 0.0f,
            6, 3, 1 // 细分 (x, y, z)
        );
        tris.insert(tris.end(), plaza.begin(), plaza.end());

        // 周边树木
        for (int i = 0; i < 5; ++i) {
            const float x = center[0] + pos_jitter(rng);
            const float y = center[1] + main_d / 2 + 1.0f + i * 2.0f;
            // 树干 
            auto trunk = generate_box_realistic(x - 0.3f, y - 0.3f, 0, x + 0.3f, y + 0.3f, 3.0f, 1, 1, 2);
            tris.insert(tris.end(), trunk.begin(), trunk.end());
            const Vec3 top(x, y, 5.0f);
            for (int s = 0; s < 6; ++s) {
                const float theta0 = 2 * M_PI * s / 6;
                const float theta1 = 2 * M_PI * (s + 1) / 6;
                const Vec3 v0(x + 0.8f * cos(theta0), y + 0.8f * sin(theta0), 3.0f);
                const Vec3 v1(x + 0.8f * cos(theta1), y + 0.8f * sin(theta1), 3.0f);
                tris.emplace_back(v0, v1, top);
            }
        }
    };
    const float min_x = 10.0f, max_x = 120.0f;
    const float min_y = 10.0f, max_y = 80.0f;
    // 1. 社区设施（左侧）
    add_community_facility(Vec3(20.0f, 40.0f, 0.0f));
    const float building_spacing = 20.0f;
    const float row_offset = 15.0f;
    // 第一行（y=20）
    for (float x = 40.0f; x <= 110.0f; x += building_spacing) {
        add_residential_building(x, 20.0f);
    }
    // 第二行（y=45，错开排列）
    for (float x = 40.0f + row_offset; x <= 110.0f; x += building_spacing) {
        add_residential_building(x, 45.0f);
    }
    // 第三行（y=70）
    for (float x = 40.0f; x <= 110.0f; x += building_spacing) {
        add_residential_building(x, 70.0f);
    }
    // 3. 小型口袋公园
    const std::vector<Vec3> pocket_parks = {
        Vec3(60.0f, 30.0f, 0.0f),
        Vec3(90.0f, 55.0f, 0.0f),
        Vec3(50.0f, 65.0f, 0.0f)
    };
    for (const auto& park : pocket_parks) {
        // 绿地 (【修改】)
        auto green = generate_box_realistic(
            park[0] - 8.0f, park[1] - 8.0f, -0.05f,
            park[0] + 8.0f, park[1] + 8.0f, 0.0f,
            4, 4, 1 // 细分 (x, y, z)
        );
        tris.insert(tris.end(), green.begin(), green.end());
        // 公园树木
        for (int i = 0; i < 3; ++i) {
            const float x = park[0] + pos_jitter(rng);
            const float y = park[1] + pos_jitter(rng);
            // 树干 (【修改】)
            auto trunk = generate_box_realistic(x - 0.2f, y - 0.2f, 0, x + 0.2f, y + 0.2f, 2.5f, 1, 1, 2);
            tris.insert(tris.end(), trunk.begin(), trunk.end());
            // ... (树冠代码不变) ...
            const Vec3 top(x, y, 4.5f);
            for (int s = 0; s < 6; ++s) {
                const float theta0 = 2 * M_PI * s / 6;
                const float theta1 = 2 * M_PI * (s + 1) / 6;
                const Vec3 v0(x + 0.6f * cos(theta0), y + 0.6f * sin(theta0), 2.5f);
                const Vec3 v1(x + 0.6f * cos(theta1), y + 0.6f * sin(theta1), 2.5f);
                tris.emplace_back(v0, v1, top);
            }
        }
    }
    // 4. 道路网络
    const float main_road_width = 6.0f;
    const float sub_road_width = 4.0f;
    auto main_road = generate_box_realistic(
        min_x, 30.0f - main_road_width / 2, 0.01f,
        max_x, 30.0f + main_road_width / 2, 0.05f,
        20, 2, 1 // 细分 (x, y, z)
    );
    tris.insert(tris.end(), main_road.begin(), main_road.end());
    for (const float x : {25.0f, 50.0f, 75.0f, 100.0f}) {
        auto sub_road = generate_box_realistic(
            x - sub_road_width / 2, min_y, 0.01f,
            x + sub_road_width / 2, max_y, 0.05f,
            2, 10, 1 // 细分 (x, y, z)
        );
        tris.insert(tris.end(), sub_road.begin(), sub_road.end());
    }
    const int tiles = 30; 
    const float tile_size_x = (max_x - min_x) / tiles;
    const float tile_size_y = (max_y - min_y) / tiles; // 修正：Y轴也应使用自己的范围
    for (int i = 0; i < tiles; ++i) {
        for (int j = 0; j < tiles; ++j) {
            const float x = min_x + i * tile_size_x;
            const float y = min_y + j * tile_size_y;
            add_grid_plane(tris, { x, y, 0 }, { tile_size_x, 0, 0 }, { 0, tile_size_y, 0 }, 1, 1);
        }
    }
    std::cout << "[Info] Total triangles (subdivided): " << tris.size() << std::endl;
    return tris;
}
// 单个函数生成完整小区场景 
//inline std::vector<Tri> generate_realistic_residential_scene() {
//    std::vector<Tri> tris;
//    std::default_random_engine rng(12345);
//    std::uniform_real_distribution<float> pos_jitter(-5.0f, 5.0f);
//    // 辅助函数：生成住宅楼（朝向正左面）
//    auto add_residential_building = [&](float x, float y) {
//        const float length = 15.0f;  // 东西方向长边
//        const float width = 8.0f;    // 南北方向短边
//        const float height = 12.0f;
//
//        // 主体结构
//        auto main = generate_box(x, y, 0, x + length, y + width, height);
//        tris.insert(tris.end(), main.begin(), main.end());
//
//        // 单元门（南北两侧）
//        const float door_w = 1.2f, door_h = 2.2f;
//        for (int i = 0; i < 2; ++i) {
//            const float door_x = x + 3.0f + i * 9.0f;
//            // 南侧门
//            tris.emplace_back(Vec3(door_x, y, 0), Vec3(door_x + door_w, y, 0), Vec3(door_x, y, door_h));
//            tris.emplace_back(Vec3(door_x + door_w, y, 0), Vec3(door_x + door_w, y, door_h), Vec3(door_x, y, door_h));
//            // 北侧门
//            tris.emplace_back(Vec3(door_x, y + width, 0), Vec3(door_x + door_w, y + width, 0), Vec3(door_x, y + width, door_h));
//            tris.emplace_back(Vec3(door_x + door_w, y + width, 0), Vec3(door_x + door_w, y + width, door_h), Vec3(door_x, y + width, door_h));
//        }
//
//        // 窗户（沿东西长边）
//        const float win_w = 1.5f, win_h = 1.2f, gap = 0.8f;
//        const int win_per_side = 6;
//        const float win_start = x + gap;
//        const float win_step = (length - 2 * gap) / (win_per_side - 1);
//        for (int i = 0; i < win_per_side; ++i) {
//            const float wx = win_start + i * win_step;
//            for (int z = 1; z <= 2; ++z) {  // 2层窗户
//                const float wz = 1.5f + z * 3.0f;
//                // 南侧窗
//                tris.emplace_back(Vec3(wx, y, wz), Vec3(wx + win_w, y, wz), Vec3(wx, y, wz + win_h));
//                tris.emplace_back(Vec3(wx + win_w, y, wz), Vec3(wx + win_w, y, wz + win_h), Vec3(wx, y, wz + win_h));
//                // 北侧窗
//                tris.emplace_back(Vec3(wx, y + width, wz), Vec3(wx + win_w, y + width, wz), Vec3(wx, y + width, wz + win_h));
//                tris.emplace_back(Vec3(wx + win_w, y + width, wz), Vec3(wx + win_w, y + width, wz + win_h), Vec3(wx, y + width, wz + win_h));
//            }
//        }
//
//        // 平顶女儿墙
//        auto roof = generate_box(x - 0.5f, y - 0.5f, height, x + length + 0.5f, y + width + 0.5f, height + 1.0f);
//        tris.insert(tris.end(), roof.begin(), roof.end());
//    };
//
//    // 辅助函数：生成社区设施（替换左侧楼栋）
//    auto add_community_facility = [&](const Vec3& center) {
//        // 主体L型结构
//        const float main_w = 12.0f, main_d = 8.0f, main_h = 6.0f;
//        auto main = generate_box(
//            center[0] - main_w / 2, center[1] - main_d / 2, 0,
//            center[0] + main_w / 2, center[1] + main_d / 2, main_h
//        );
//        tris.insert(tris.end(), main.begin(), main.end());
//
//        // 附属翼楼
//        const float wing_w = 8.0f, wing_d = 6.0f;
//        auto wing = generate_box(
//            center[0] - main_w / 2, center[1] + main_d / 2, 0,
//            center[0] - main_w / 2 + wing_w, center[1] + main_d / 2 + wing_d, main_h
//        );
//        tris.insert(tris.end(), wing.begin(), wing.end());
//
//        // 前广场
//        auto plaza = generate_box(
//            center[0] - main_w, center[1] - main_d * 1.5f, -0.1f,
//            center[0] + main_w, center[1], 0.0f
//        );
//        tris.insert(tris.end(), plaza.begin(), plaza.end());
//
//        // 周边树木
//        for (int i = 0; i < 5; ++i) {
//            const float x = center[0] + pos_jitter(rng);
//            const float y = center[1] + main_d / 2 + 1.0f + i * 2.0f;
//            // 树干
//            auto trunk = generate_box(x - 0.3f, y - 0.3f, 0, x + 0.3f, y + 0.3f, 3.0f);
//            tris.insert(tris.end(), trunk.begin(), trunk.end());
//            // 树冠
//            const Vec3 top(x, y, 5.0f);
//            for (int s = 0; s < 6; ++s) {
//                const float theta0 = 2 * M_PI * s / 6;
//                const float theta1 = 2 * M_PI * (s + 1) / 6;
//                const Vec3 v0(x + 0.8f * cos(theta0), y + 0.8f * sin(theta0), 3.0f);
//                const Vec3 v1(x + 0.8f * cos(theta1), y + 0.8f * sin(theta1), 3.0f);
//                tris.emplace_back(v0, v1, top);
//            }
//        }
//    };
//
//    // 场景参数
//    const float min_x = 10.0f, max_x = 120.0f;
//    const float min_y = 10.0f, max_y = 80.0f;
//
//    // 1. 社区设施（左侧）
//    add_community_facility(Vec3(20.0f, 40.0f, 0.0f));
//
//    // 2. 住宅楼（行列式布局，朝向统一）
//    const float building_spacing = 20.0f;
//    const float row_offset = 15.0f;
//    // 第一行（y=20）
//    for (float x = 40.0f; x <= 110.0f; x += building_spacing) {
//        add_residential_building(x, 20.0f);
//    }
//    // 第二行（y=45，错开排列）
//    for (float x = 40.0f + row_offset; x <= 110.0f; x += building_spacing) {
//        add_residential_building(x, 45.0f);
//    }
//    // 第三行（y=70）
//    for (float x = 40.0f; x <= 110.0f; x += building_spacing) {
//        add_residential_building(x, 70.0f);
//    }
//
//    // 3. 小型口袋公园
//    const std::vector<Vec3> pocket_parks = {
//        Vec3(60.0f, 30.0f, 0.0f),
//        Vec3(90.0f, 55.0f, 0.0f),
//        Vec3(50.0f, 65.0f, 0.0f)
//    };
//    for (const auto& park : pocket_parks) {
//        // 绿地
//        auto green = generate_box(
//            park[0] - 8.0f, park[1] - 8.0f, -0.05f,
//            park[0] + 8.0f, park[1] + 8.0f, 0.0f
//        );
//        tris.insert(tris.end(), green.begin(), green.end());
//        // 公园树木
//        for (int i = 0; i < 3; ++i) {
//            const float x = park[0] + pos_jitter(rng);
//            const float y = park[1] + pos_jitter(rng);
//            auto trunk = generate_box(x - 0.2f, y - 0.2f, 0, x + 0.2f, y + 0.2f, 2.5f);
//            tris.insert(tris.end(), trunk.begin(), trunk.end());
//            const Vec3 top(x, y, 4.5f);
//            for (int s = 0; s < 6; ++s) {
//                const float theta0 = 2 * M_PI * s / 6;
//                const float theta1 = 2 * M_PI * (s + 1) / 6;
//                const Vec3 v0(x + 0.6f * cos(theta0), y + 0.6f * sin(theta0), 2.5f);
//                const Vec3 v1(x + 0.6f * cos(theta1), y + 0.6f * sin(theta1), 2.5f);
//                tris.emplace_back(v0, v1, top);
//            }
//        }
//    }
//
//    // 4. 道路网络
//    const float main_road_width = 6.0f;
//    const float sub_road_width = 4.0f;
//    // 横向主路
//    auto main_road = generate_box(
//        min_x, 30.0f - main_road_width / 2, 0.01f,
//        max_x, 30.0f + main_road_width / 2, 0.05f
//    );
//    tris.insert(tris.end(), main_road.begin(), main_road.end());
//    // 纵向支路
//    for (const float x : {25.0f, 50.0f, 75.0f, 100.0f}) {
//        auto sub_road = generate_box(
//            x - sub_road_width / 2, min_y, 0.01f,
//            x + sub_road_width / 2, max_y, 0.05f
//        );
//        tris.insert(tris.end(), sub_road.begin(), sub_road.end());
//    }
//
//    // 5. 地面
//    const int tiles = 20;
//    const float tile_size = (max_x - min_x) / tiles;
//    for (int i = 0; i < tiles; ++i) {
//        for (int j = 0; j < tiles; ++j) {
//            const float x = min_x + i * tile_size;
//            const float y = min_y + j * tile_size;
//            tris.emplace_back(Vec3(x, y, 0), Vec3(x + tile_size, y, 0), Vec3(x, y + tile_size, 0));
//            tris.emplace_back(Vec3(x + tile_size, y, 0), Vec3(x + tile_size, y + tile_size, 0), Vec3(x, y + tile_size, 0));
//        }
//    }
//
//    std::cout << "[Info] Total triangles: " << tris.size() << std::endl;
//    return tris;
//}


// 生成网格平面（按区域连续分割，确保Morton码排序后相邻）
inline void generate_grid_plane(std::vector<Tri>& tris,
    float x0, float y0, float z,
    float x1, float y1,
    int x_divs, int y_divs) {
    float dx = (x1 - x0) / x_divs;
    float dy = (y1 - y0) / y_divs;

    // 按行优先顺序生成网格（x从左到右，y从前到后），增强空间连续性
    for (int j = 0; j < y_divs; ++j) {       // y优先（行）
        for (int i = 0; i < x_divs; ++i) {   // x其次（列）
            float x_min = x0 + i * dx;
            float y_min = y0 + j * dy;
            float x_max = x_min + dx;
            float y_max = y_min + dy;
            auto box = generate_box(x_min, y_min, z, x_max, y_max, z + 0.01f);
            // 仅保留顶面（与地面/天花板功能匹配），三角面顺序与box一致
            tris.push_back(box[2]);
            tris.push_back(box[3]);
        }
    }
}


inline std::vector<Tri> generate_box_new(float x_min, float y_min, float z_min,
    float x_max, float y_max, float z_max,
    int segs_x = 1, int segs_y = 1, int segs_z = 1)
{
    std::vector<Tri> tris;
    // 计算尺寸
    float len_x = x_max - x_min;
    float len_y = y_max - y_min;
    float len_z = z_max - z_min;
    // 1. +Z (顶面, 法线 0,0,1)
    add_grid_plane(tris, { x_min, y_min, z_max }, { len_x, 0, 0 }, { 0, len_y, 0 }, segs_x, segs_y);
    // 2. -Z (底面, 法线 0,0,-1)
    add_grid_plane(tris, { x_min, y_min, z_min }, { 0, len_y, 0 }, { len_x, 0, 0 }, segs_y, segs_x);
    // 3. +Y (前脸, 法线 0,1,0)
    add_grid_plane(tris, { x_min, y_max, z_min }, { len_x, 0, 0 }, { 0, 0, len_z }, segs_x, segs_z);
    // 4. -Y (后脸, 法线 0,-1,0)
    add_grid_plane(tris, { x_min, y_min, z_min }, { 0, 0, len_z }, { len_x, 0, 0 }, segs_z, segs_x);
    // 5. +X (右脸, 法线 1,0,0)
    add_grid_plane(tris, { x_max, y_min, z_min }, { 0, len_y, 0 }, { 0, 0, len_z }, segs_y, segs_z);
    // 6. -X (左脸, 法线 -1,0,0)
    add_grid_plane(tris, { x_min, y_min, z_min }, { 0, 0, len_z }, { 0, len_y, 0 }, segs_z, segs_y);
    return tris;
}
// 教室场景
inline std::vector<Tri> generate_classroom_scene_dfs_optimized() {
    std::vector<Tri> tris;
    tris.reserve(7000); // 固定预留容量，避免动态扩容导致迭代器失效
    // -------------------------- 核心参数（确保空间坐标连续） --------------------------
    const float room_width = 12.0f;    // x: 0 → 12.0（左→右）
    const float room_length = 18.0f;   // y: 0 → 18.0（后→前）
    const float room_height = 3.5f;    // z: 0 → 3.5（地→顶）
    // -------------------------- 1. 地面区域（三角面≈1200，优先生成确保底层连续） --------------------------
    // 地面网格：x分20段，y分30段，按y→x顺序生成（与DFS空间遍历方向匹配）
    generate_grid_plane(tris, 0, 0, 0, room_width, room_length, 20, 30);
    // -------------------------- 2. 墙壁与天花板（三角面≈1300，围绕地面连续排列） --------------------------
    // 左墙（x=0，沿y轴连续）
    auto left_wall = generate_box(0, 0, 0, 0, room_length, room_height);
    tris.insert(tris.end(), left_wall.begin(), left_wall.end());
    // 右墙（x=12.0，沿y轴连续，与左墙对称）
    auto right_wall = generate_box(room_width, 0, 0, room_width, room_length, room_height);
    tris.insert(tris.end(), right_wall.begin(), right_wall.end());
    // 后墙（y=0，沿x轴连续）
    auto back_wall = generate_box(0, 0, 0, room_width, 0, room_height);
    tris.insert(tris.end(), back_wall.begin(), back_wall.end());
    // 前墙（y=18.0，沿x轴连续，与后墙对称）
    auto front_wall = generate_box(0, room_length, 0, room_width, room_length, room_height);
    tris.insert(tris.end(), front_wall.begin(), front_wall.end());
    // 天花板（与地面同网格，z=3.5，确保空间对应）
    generate_grid_plane(tris, 0, 0, room_height, room_width, room_length, 20, 30);
    // -------------------------- 3. 学生桌椅区（三角面≈3600，场景中最密集，集中生成） --------------------------
    // 按排连续生成（y从后→前，每排x从左→右），确保同一排三角面连续
    const int rows = 6;        // 排数（y方向连续分布）
    const int cols = 5;        // 列数（x方向连续分布）
    const float row_spacing = 1.5f;   // 排间距（y增量固定）
    const float col_spacing = 1.2f;   // 列间距（x增量固定）
    const float first_row_y = 2.0f;   // 第一排起始y（远离后墙，避免重叠）
    for (int r = 0; r < rows; ++r) {          // 按排遍历（y递增，连续）
        float row_y = first_row_y + r * row_spacing;
        for (int c = 0; c < cols; ++c) {      // 按列遍历（x递增，连续）
            float col_x = 1.5f + c * col_spacing;
            // 课桌（每个12面，坐标连续）
            auto desk = generate_box(
                col_x, row_y, 0,
                col_x + 0.8f, row_y + 0.6f, 0.75f
            );
            tris.insert(tris.end(), desk.begin(), desk.end());

            // 椅子（与课桌坐标相邻，确保空间聚集）
            auto chair = generate_box(
                col_x + 0.2f, row_y - 0.5f, 0,
                col_x + 0.6f, row_y, 0.7f
            );
            tris.insert(tris.end(), chair.begin(), chair.end());
        }
    }

    // -------------------------- 4. 讲台与前区设备（三角面≈600，集中在前方区域） --------------------------
    const float podium_y = room_length - 1.5f; // 讲台y坐标（靠近前墙，连续区域）
    // 讲台主体
    auto podium_main = generate_box(5.0f, podium_y, 0, 7.0f, podium_y + 1.2f, 1.0f);
    tris.insert(tris.end(), podium_main.begin(), podium_main.end());

    // 讲桌（与讲台相邻）
    auto teacher_desk = generate_box(4.5f, podium_y + 1.2f, 0.7f, 7.5f, podium_y + 2.0f, 1.0f);
    tris.insert(tris.end(), teacher_desk.begin(), teacher_desk.end());

    // -------------------------- 5. 多媒体设备（三角面≈300，集中在前方中央） --------------------------
    // 大屏幕（前墙中央，坐标连续）
    auto screen = generate_box(3.5f, room_length - 0.1f, 0.5f, 8.5f, room_length, 3.5f);
    tris.insert(tris.end(), screen.begin(), screen.end());

    // 投影仪（屏幕正前方，空间对应）
    auto projector = generate_box(5.7f, room_length - 4.0f, 3.0f, 6.3f, room_length - 3.4f, 3.2f);
    tris.insert(tris.end(), projector.begin(), projector.end());
    /*if (tris.size() > 7000) {
        tris.resize(7000);
    }
    else {
        float x = 1.0f, y = 1.0f;
        while (tris.size() < 7000) {
            auto decor = generate_box(x, y, 0.8f, x + 0.3f, y + 0.3f, 1.1f);
            tris.insert(tris.end(), decor.begin(), decor.end());
            x += 0.5f;
            if (x > 11.0f) { x = 1.0f; y += 0.5f; }
        }
    }*/
    std::cout << "教室场景生成完成，三角面总数: " << tris.size() << std::endl;
    return tris;
}
inline std::vector<Tri> generate_classroom_scene_dfs_optimized1() {
    std::vector<Tri> tris;
    tris.reserve(7000); // 预留容量
    // -------------------------- 核心参数 --------------------------
    const float room_width = 12.0f;   // x: 0 → 12.0
    const float room_length = 18.0f;  // y: 0 → 18.0
    const float room_height = 3.5f;   // z: 0 → 3.5
    // -------------------------- 1. 地面区域 --------------------------
    // 【修改】网格改为 12x18，匹配Python版1m瓷砖
    generate_grid_plane(tris, 0, 0, 0, room_width, room_length, 12, 18);

    // -------------------------- 2. 墙壁与天花板 --------------------------
    // 左墙
    auto left_wall = generate_box(0, 0, 0, 0, room_length, room_height);
    tris.insert(tris.end(), left_wall.begin(), left_wall.end());
    // 右墙
    auto right_wall = generate_box(room_width, 0, 0, room_width, room_length, room_height);
    tris.insert(tris.end(), right_wall.begin(), right_wall.end());

    // 【修改】后墙 (Y=0)，在 (x=0, z=0) 处开 0.9 宽, 2.1 高的门 (匹配Python)
    const float back_door_width = 0.9f;
    const float back_door_height = 2.1f;
    const float back_door_x_start = 0.0f;
    const float back_door_x_end = back_door_x_start + back_door_width;

    // 后墙 - 门右侧
    auto back_wall_right = generate_box(back_door_x_end, 0, 0, room_width, 0, room_height);
    tris.insert(tris.end(), back_wall_right.begin(), back_wall_right.end());
    // 后墙 - 门上方
    auto back_wall_top = generate_box(back_door_x_start, 0, back_door_height, back_door_x_end, 0, room_height);
    tris.insert(tris.end(), back_wall_top.begin(), back_wall_top.end());


    // 前墙 (Y=18)，在 (x=10, z=0) 处开 0.5 宽、2.2 高的门 (保留C++原有)
    const float front_door_width = 0.5f;
    const float front_door_height = 2.2f;
    const float front_door_x_start = 10.0f;
    const float front_door_x_end = front_door_x_start + front_door_width;
    // 1. 门左侧
    auto front_wall_left = generate_box(0, room_length, 0, front_door_x_start, room_length, room_height);
    tris.insert(tris.end(), front_wall_left.begin(), front_wall_left.end());
    // 2. 门右侧
    auto front_wall_right = generate_box(front_door_x_end, room_length, 0, room_width, room_length, room_height);
    tris.insert(tris.end(), front_wall_right.begin(), front_wall_right.end());
    // 3. 门上方
    auto front_wall_top = generate_box(front_door_x_start, room_length, front_door_height, front_door_x_end, room_length, room_height);
    tris.insert(tris.end(), front_wall_top.begin(), front_wall_top.end());

    // 天花板 (【修改】网格改为 12x18)
    generate_grid_plane(tris, 0, 0, room_height, room_width, room_length, 12, 18);

    // -------------------------- 3. 学生桌椅区 (【修改】布局和间距) --------------------------
    const int rows = 6;
    const int cols = 5;
    // 【修改】采用Python版的间距
    const float row_spacing = 2.0f;
    const float col_spacing = 1.8f;

    // 【修改】采用Python版的居中算法
    // (我们C++版简单模型的尺寸)
    const float desk_w = 0.8f; // 课桌X宽度
    const float desk_l = 0.6f; // 课桌Y长度
    const float chair_l = 0.5f; // 椅子Y长度 (row_y - 0.5f)

    const float total_desk_w = (cols - 1) * col_spacing + desk_w;
    const float total_desk_l = (rows - 1) * row_spacing + desk_l + chair_l;
    const float first_col_x = (room_width - total_desk_w) / 2.0f;
    // (Python版Y算法：(room_l - total_desk_l) / 2 + chair_seat_l)
    const float first_row_y = (room_length - total_desk_l) / 2.0f + chair_l;

    for (int r = 0; r < rows; ++r) {
        // 【修改】使用居中算法的坐标
        float row_y = first_row_y + r * row_spacing; // 椅子Y坐标
        for (int c = 0; c < cols; ++c) {
            float col_x = first_col_x + c * col_spacing;

            // 课桌 (Y坐标从 row_y 延伸)
            auto desk = generate_box(
                col_x, row_y, 0,
                col_x + desk_w, row_y + desk_l, 0.75f
            );
            tris.insert(tris.end(), desk.begin(), desk.end());

            // 椅子 (Y坐标在 row_y 之前)
            auto chair = generate_box(
                col_x + 0.2f, row_y - chair_l, 0,
                col_x + 0.6f, row_y, 0.7f
            );
            tris.insert(tris.end(), chair.begin(), chair.end());
        }
    }

    // -------------------------- 4. 讲台 (【修改】尺寸) --------------------------
    // (匹配Python: 5.0, 16.5, 0.0, 7.0, 17.7, 1.0)
    auto podium_main = generate_box(5.0f, 16.5f, 0, 7.0f, 17.7f, 1.0f);
    tris.insert(tris.end(), podium_main.begin(), podium_main.end());

    // 【移除】移除了 teacher_desk

    // -------------------------- 5. 多媒体设备 (【修改】替换为黑板和音响) --------------------------
    // 【移除】移除了 screen 和 projector

    // 【新增】黑板 (匹配Python: 1.0, 17.9, 0.8, 11.0, 18.0, 3.2)
    auto blackboard = generate_box(1.0f, 17.9f, 0.8f, 11.0f, 18.0f, 3.2f);
    tris.insert(tris.end(), blackboard.begin(), blackboard.end());

    // 【新增】音响 (匹配Python: 11.0, 17.8, 2.8, 11.8, 18.0, 3.2)
    auto speaker = generate_box(11.0f, 17.8f, 2.8f, 11.8f, 18.0f, 3.2f);
    tris.insert(tris.end(), speaker.begin(), speaker.end());

    // -------------------------- 6. 【新增】窗户 (匹配Python) --------------------------
    // 6. 窗户 (左墙)
    const float win_w_thick = 0.1f; // 窗户厚度 (侵入室内)
    const float win_d_len = 1.4f; // 窗户Y方向宽度
    const float win_h = 0.6f;
    for (int row = 0; row < 2; ++row) {
        float win_z0 = 0.9f + row * 0.9f;
        for (int col = 0; col < 3; ++col) {
            float win_y0 = 2.0f + col * 4.5f;
            // 窗户从 X=0 (左墙) 侵入室内
            auto window = generate_box(0.0f, win_y0, win_z0, win_w_thick, win_y0 + win_d_len, win_z0 + win_h);
            tris.insert(tris.end(), window.begin(), window.end());
        }
    }

    // (注释掉填充代码)
    /*if (tris.size() > 7000) { ... } */

    std::cout << "教室场景(Python布局)生成完成，三角面总数: " << tris.size() << std::endl;
    return tris;
}
//new
inline std::vector<Tri> generate_classroom_scene_dfs_optimized2() {
    std::vector<Tri> tris;
    // 【重要修改】提高容量以容纳约 7172 个三角面
    tris.reserve(8000);
    // -------------------------- 核心参数 --------------------------
    const float room_width = 12.0f;   // x: 0 → 12.0
    const float room_length = 16.0f;  // y: 0 → 18.0
    const float room_height = 3.5f;   // z: 0 → 3.5
    // -------------------------- 1. 地面区域 --------------------------
    // 【修改】网格细分加倍
    generate_grid_plane(tris, 0, 0, 0, room_width, room_length, 24, 36);
    // -------------------------- 2. 墙壁与天花板 (【修改】细分) --------------------------
    int wall_segs_l = 3; // Y/Length (约1m一段)
    int wall_segs_w = 12; // X/Width (约1m一段)
    int wall_segs_h = 4;  // Z/Height (约1m一段)
    // 左墙 (Y-Z 平面)
    auto left_wall = generate_box_new(0, 0, 0, 0, room_length, room_height, 1, wall_segs_l, wall_segs_h);
    tris.insert(tris.end(), left_wall.begin(), left_wall.end());
    // 右墙 (Y-Z 平面)
    auto right_wall = generate_box_new(room_width, 0, 0, room_width, room_length, room_height, 1, wall_segs_l, wall_segs_h);
    tris.insert(tris.end(), right_wall.begin(), right_wall.end());
    // 后墙 (X-Z 平面)
    auto back_wall = generate_box_new(0, 0, 0, room_width, 0, room_height, wall_segs_w, 1, wall_segs_h);
    tris.insert(tris.end(), back_wall.begin(), back_wall.end());
    // 前墙 (X-Z 平面)
    auto front_wall = generate_box_new(0, room_length, 0, room_width, room_length, room_height, wall_segs_w, 1, wall_segs_h);
    tris.insert(tris.end(), front_wall.begin(), front_wall.end());
    // 天花板
    // 【修改】网格细分加倍
    generate_grid_plane(tris, 0, 0, room_height, room_width, room_length, 24, 36);
    // -------------------------- 3. 学生桌椅区 (带桌腿) --------------------------
    const int rows = 6;
    const int cols = 5;
    const float row_spacing = 2.0f;
    const float col_spacing = 1.8f;
    const float desk_top_w = 1.0f;
    const float desk_top_l = 0.6f;
    const float desk_top_thick = 0.1f;
    const float leg_w = 0.1f;
    const float leg_l = 0.1f;
    const float leg_h = 0.65f;
    const float chair_l = 0.5f;
    const float total_desk_w = (cols - 1) * col_spacing + desk_top_w;
    const float total_desk_l = (rows - 1) * row_spacing + desk_top_l + chair_l;
    const float first_col_x = (room_width - total_desk_w) / 2.0f;
    const float first_row_y = (room_length - total_desk_l) / 2.0f + chair_l;
    for (int r = 0; r < rows; ++r) {
        float row_y = first_row_y + r * row_spacing;
        for (int c = 0; c < cols; ++c) {
            float col_x = first_col_x + c * col_spacing;
            // 1. 桌面 (小物体, 无需细分, 使用默认 segs=1)
            auto desk_top = generate_box_new(
                col_x, row_y, leg_h,
                col_x + desk_top_w, row_y + desk_top_l, leg_h + desk_top_thick
            );
            tris.insert(tris.end(), desk_top.begin(), desk_top.end());
            // 2. 四条桌腿 (小物体, 默认 segs=1)
            auto leg1 = generate_box_new(col_x, row_y, 0, col_x + leg_w, row_y + leg_l, leg_h);
            tris.insert(tris.end(), leg1.begin(), leg1.end());
            auto leg2 = generate_box_new(col_x + desk_top_w - leg_w, row_y, 0, col_x + desk_top_w, row_y + leg_l, leg_h);
            tris.insert(tris.end(), leg2.begin(), leg2.end());
            auto leg3 = generate_box_new(col_x, row_y + desk_top_l - leg_l, 0, col_x + leg_w, row_y + desk_top_l, leg_h);
            tris.insert(tris.end(), leg3.begin(), leg3.end());
            auto leg4 = generate_box_new(col_x + desk_top_w - leg_w, row_y + desk_top_l - leg_l, 0, col_x + desk_top_w, row_y + desk_top_l, leg_h);
            tris.insert(tris.end(), leg4.begin(), leg4.end());
            // 3. 椅子 (小物体, 默认 segs=1)
            auto chair = generate_box(
                col_x + (desk_top_w - 0.4f) / 2.0f,
                row_y - chair_l, 0,
                col_x + (desk_top_w - 0.4f) / 2.0f + 0.4f, row_y, 0.7f
            );
            tris.insert(tris.end(), chair.begin(), chair.end());
        }
    }
    // -------------------------- 4. 讲台 --------------------------
    // (大物体, 但比墙小, 细分一下)
    auto podium_main = generate_box_new(5.0f, 16.5f, 0, 7.0f, 17.7f, 1.0f, 2, 2, 1);
    tris.insert(tris.end(), podium_main.begin(), podium_main.end());
    // -------------------------- 5. 多媒体设备 (【修改】黑板细分) --------------------------
    // 黑板 (大物体, 必须细分)
    auto blackboard = generate_box_new(1.0f, 17.9f, 0.8f, 11.0f, 18.0f, 3.2f, 10, 1, 3);
    tris.insert(tris.end(), blackboard.begin(), blackboard.end());
    // 音响 (小物体, 默认 segs=1)
    auto speaker = generate_box_new(11.0f, 17.8f, 2.8f, 11.8f, 18.0f, 3.2f);
    tris.insert(tris.end(), speaker.begin(), speaker.end());
    // -------------------------- 6. 窗户 (左墙) --------------------------
    const float win_w_thick = 0.1f;
    const float win_d_len = 1.4f;
    const float win_h = 0.6f;
    for (int row = 0; row < 2; ++row) {
        float win_z0 = 0.9f + row * 0.9f;
        for (int col = 0; col < 3; ++col) {
            float win_y0 = 2.0f + col * 4.5f;
            // (小物体, 默认 segs=1)
            auto window = generate_box_new(0.0f, win_y0, win_z0, win_w_thick, win_y0 + win_d_len, win_z0 + win_h);
            tris.insert(tris.end(), window.begin(), window.end());
        }
    }
    // -------------------------- 7. 门 (实体) --------------------------
    auto back_door = generate_box_new(0.0f, 0.0f, 0.0f, 0.9f, 0.0f + 0.05f, 2.1f);
    tris.insert(tris.end(), back_door.begin(), back_door.end());
    // (小物体, 默认 segs=1)
    auto front_door = generate_box_new(11.9f, 15.8f, 0.0f, 11.9f + 0.05f, 15.8f + 1.6f, 2.1f);
    tris.insert(tris.end(), front_door.begin(), front_door.end());
    std::cout << "教室场景(完全细分)生成完成，三角面总数: " << tris.size() << std::endl;
    return tris;
}//new

//山地 场景三
inline std::vector<Tri> generate_island_scene_dfs_optimized() {
    std::vector<Tri> tris;
    std::default_random_engine rng(12345); // 固定种子，确保场景可重复

    // --------------------------
    // 辅助函数：计算地形高度（生成平滑地形，便于实体定位）
    // --------------------------
    auto get_terrain_height = [](float x, float y) -> float {
        // 基于正弦函数的平滑地形，可根据需求替换为更真实的高度场（如高度图）
        float h = 2.0f * (std::sin((x + y) / 10.0f) * 0.5f + std::cos((x - y) / 15.0f) * 0.5f);
        return std::max(0.0f, h); // 确保地形高度≥0
    };

    // --------------------------
    // 1. 地面实体（最底层，z∈[-0.5, 0]）
    // --------------------------
    auto add_ground = [&]() {
        // 地面覆盖整个场景范围
        auto ground = generate_box(
            -40.0f, -40.0f, -0.5f,  // 左下角
            40.0f, 40.0f, 0.0f      // 右上角
        );
        tris.insert(tris.end(), ground.begin(), ground.end());
    };
    add_ground();

    // --------------------------
    // 2. 山地地形（z∈[0, 20]）
    // 细网格生成，让地形平滑且适配DFS遍历
    // --------------------------
    auto add_mountain_terrain = [&]() {
        const int grid_size = 30; // 网格分段数，控制地形精度
        const float size = 80.0f;
        const float cell_size = size / grid_size;
        const float x_start = -40.0f, y_start = -40.0f;

        for (int i = 0; i < grid_size; ++i) {
            for (int j = 0; j < grid_size; ++j) {
                float x = x_start + i * cell_size;
                float y = y_start + j * cell_size;
                float h = get_terrain_height(x, y); // 获取该点地形高度
                // 生成地形网格单元
                auto cell = generate_box(x, y, 0.0f, x + cell_size, y + cell_size, h);
                tris.insert(tris.end(), cell.begin(), cell.end());
            }
        }
    };
    add_mountain_terrain();

    // --------------------------
    // 3. 河流实体（沿特定路径分布，与地形贴合）
    // --------------------------
    auto add_river = [&]() {
        const Vec3 start(-30.0f, 0.0f, 0.0f); // 河流起点
        const Vec3 end(30.0f, 0.0f, 0.0f);   // 河流终点（沿y=0大致水平，可调整）
        const float width = 3.0f;
        const int segments = 20; // 河流分段数
        float dx = (end[0] - start[0]) / segments;

        for (int i = 0; i < segments; ++i) {
            float x1 = start[0] + i * dx;
            float y1 = start[1];
            float x2 = start[0] + (i + 1) * dx;
            float y2 = start[1];

            // 河流高度 = 此处地形高度 - 0.1f（模拟在地形低洼处）
            float h_terrain = get_terrain_height((x1 + x2) / 2, (y1 + y2) / 2);
            float river_z = h_terrain - 0.1f;

            // 生成河流分段
            auto seg = generate_box(
                x1 - width / 2, y1, river_z,
                x2 + width / 2, y2, river_z + 0.1f
            );
            tris.insert(tris.end(), seg.begin(), seg.end());
        }
    };
    add_river();

    // --------------------------
    // 4. 基站及信号塔（建于高处地形）
    // --------------------------
    Vec3 tower_hill_top(10.0f, 10.0f, 0.0f); // 假设基站所在山顶坐标
    tower_hill_top[2] = get_terrain_height(tower_hill_top[0], tower_hill_top[1]); // 获取山顶地形高度

    auto add_base_station = [&]() {
        // 基站建筑主体
        const float len = 4.0f, wid = 3.0f, hgt = 2.5f;
        float build_z = tower_hill_top[2] + 0.5f; // 高于地形一定高度，避免重叠
        auto building = generate_box(
            tower_hill_top[0] - len / 2, tower_hill_top[1] - wid / 2, build_z,
            tower_hill_top[0] + len / 2, tower_hill_top[1] + wid / 2, build_z + hgt
        );
        tris.insert(tris.end(), building.begin(), building.end());

        // 信号塔
        const float tower_rad = 0.4f, tower_hgt = 6.0f;
        auto tower = generate_box(
            tower_hill_top[0] - tower_rad, tower_hill_top[1] - tower_rad, build_z + hgt,
            tower_hill_top[0] + tower_rad, tower_hill_top[1] + tower_rad, build_z + hgt + tower_hgt
        );
        tris.insert(tris.end(), tower.begin(), tower.end());
    };
    add_base_station();

    // --------------------------
    // 5. 山下房屋（独立建筑，与基站区分开）
    // --------------------------
    auto add_hill_house = [&]() {
        Vec3 house_pos(-10.0f, -10.0f, 0.0f); // 房屋所在位置
        float h_terrain = get_terrain_height(house_pos[0], house_pos[1]);
        float house_z = h_terrain + 0.5f; // 高于地形

        // 房屋主体
        const float len = 5.0f, wid = 4.0f, hgt = 3.0f;
        auto house = generate_box(
            house_pos[0] - len / 2, house_pos[1] - wid / 2, house_z,
            house_pos[0] + len / 2, house_pos[1] + wid / 2, house_z + hgt
        );
        tris.insert(tris.end(), house.begin(), house.end());
    };
    add_hill_house();

    // 输出场景信息
    std::cout << "[DFS Optim] Total triangles: " << tris.size() << std::endl;
    return tris;
}
inline std::vector<Tri> generate_large_mountain_scene_300x300() {
    std::vector<Tri> tris;
    const float NEW_SCENE_WIDTH = 300.0f;
    const float NEW_SCENE_HALF = NEW_SCENE_WIDTH / 2.0f; // 150.0f
    const float NEW_PEAK_HEIGHT = 100.0f;
    // 网格密度 (100x100，用于山地)
    const int MOUNTAIN_GRID_SIZE = 100; // 300m / 100 = 3m x 3m 单元格
    auto get_terrain_height = [&](float x, float y) -> float {
        static FastNoiseLite noise;
        // 设置噪声类型 (OpenSimplex2 是一个非常好的现代平滑噪声)
        noise.SetNoiseType(FastNoiseLite::NoiseType_OpenSimplex2);
        // 设置 FBM (Fractal) 参数
        noise.SetFractalType(FastNoiseLite::FractalType_FBm);
        noise.SetFractalOctaves(5);       // OCTAVES (6层叠加)
        noise.SetFractalLacunarity(2.0f); // LACUNARITY (频率 x2)
        noise.SetFractalGain(0.5f);       // PERSISTENCE (振幅 x0.5)
        // 设置噪声频率 (控制山脉的“大小”)
        noise.SetFrequency(0.01f); // BASE_FREQUENCY
        // --- 2. 获取噪声值 ---
        // FastNoiseLite FBM 会返回一个在 [-1, 1] 之间的平滑值
        float noise_val = noise.GetNoise(x, y);
        // --- 3. 映射到 [0, 100] ---
        noise_val = (noise_val + 1.0f) * 0.5f;
        // 最终高度 = 噪声值[0,1] * 最大峰高(100m)
        float h = noise_val * NEW_PEAK_HEIGHT;
        return std::max(0.0f, h);
    };
    auto add_mountain_terrain = [&]() {
        const int grid_size = MOUNTAIN_GRID_SIZE; // 100
        const float size = NEW_SCENE_WIDTH;      // 300
        const float cell_size = size / grid_size;  // 3.0
        const float x_start = -NEW_SCENE_HALF, y_start = -NEW_SCENE_HALF; // -150
        std::vector<std::vector<float>> height_map(grid_size + 1, std::vector<float>(grid_size + 1));
        for (int i = 0; i <= grid_size; ++i) {
            for (int j = 0; j <= grid_size; ++j) {
                float x = x_start + i * cell_size;
                float y = y_start + j * cell_size;
                height_map[i][j] = get_terrain_height(x, y); // 使用 "真" FBM 函数
            }
        }
        for (int i = 0; i < grid_size; ++i) {
            for (int j = 0; j < grid_size; ++j) {
                Vec3 v1(x_start + i * cell_size, y_start + j * cell_size, height_map[i][j]);
                Vec3 v2(x_start + (i + 1) * cell_size, y_start + j * cell_size, height_map[i + 1][j]);
                Vec3 v3(x_start + i * cell_size, y_start + (j + 1) * cell_size, height_map[i][j + 1]);
                Vec3 v4(x_start + (i + 1) * cell_size, y_start + (j + 1) * cell_size, height_map[i + 1][j + 1]);
                tris.push_back(Tri(v1, v2, v3));
                tris.push_back(Tri(v2, v4, v3));
            }
        }
    };
    add_mountain_terrain(); // !! 执行山地生成
    // 3. 河流实体
    auto add_river = [&]() {
        const float SCALE_FACTOR = 3.75; // (300 / 80)
        const Vec3 start(-30.0f * SCALE_FACTOR, -NEW_SCENE_HALF / 2.0f, 0.0f);
        const Vec3 end(30.0f * SCALE_FACTOR, NEW_SCENE_HALF / 2.0f, 0.0f);
        const float width = 3.0f * SCALE_FACTOR;
        const int segments = 20 * (int)std::ceil(SCALE_FACTOR);
        float dx = (end[0] - start[0]) / segments;
        float dy = (end[1] - start[1]) / segments;
        for (int i = 0; i < segments; ++i) {
            float x1 = start[0] + i * dx;
            float y1 = start[1] + i * dy;
            float x2 = start[0] + (i + 1) * dx;
            float y2 = start[1] + (i + 1) * dy;
            float h_terrain = get_terrain_height((x1 + x2) / 2, (y1 + y2) / 2);
            float river_z = h_terrain - 0.5f;
            river_z = std::min(river_z, 0.1f);
            river_z = std::max(river_z, 0.0f);
            auto seg = generate_box(
                (x1 + x2) / 2 - width / 2, (y1 + y2) / 2 - width / 2, river_z,
                (x1 + x2) / 2 + width / 2, (y1 + y2) / 2 + width / 2, river_z + 0.1f
            );
            tris.insert(tris.end(), seg.begin(), seg.end());
        }
    };
    add_river();
    std::cout << "[100m Multi-Peak | FastNoiseLite] Total triangles: "
        << tris.size() << std::endl;
    if (tris.empty()) {
        throw std::runtime_error("No triangles generated. Check function calls.");
    }
    return tris;
}
//new
inline std::vector<Tri> generate_island_scene_dfs_optimized1() {
    std::vector<Tri> tris;
    std::default_random_engine rng(12345); // 固定种子，确保场景可重复
    const float S = 5.0f;                 // 水平缩放因子（40 -> 200）
    const float horizontal_half = 40.0f * S; // 200
    const float scene_size = 80.0f * S;      // 400
    const float vertical_scale = 35.0f;      // 将原来 ~0..2m 的地形放大到 ~0..70m (2*35=70)
    // --------------------------
    // 辅助函数：计算地形高度（保留原始形状，但做垂直放大）
    // 原函数输出约在 [0, 2]，我们乘以 vertical_scale 使峰高接近 70
    // --------------------------
    auto get_terrain_height = [vertical_scale](float x, float y) -> float {
        float h = 2.0f * (std::sin((x + y) / 10.0f) * 0.5f + std::cos((x - y) / 15.0f) * 0.5f);
        h = std::max(0.0f, h);
        return h * vertical_scale; // 垂直放大
    };
    // --------------------------
    // 1. 地面实体（最底层，z∈[-0.5*vertical_scale, 0]）
    // --------------------------
    auto add_ground = [&]() {
        float zmin = -0.5f * vertical_scale;
        float zmax = 0.0f;
        auto ground = generate_box(
            -horizontal_half, -horizontal_half, zmin,
            horizontal_half, horizontal_half, zmax
        );
        tris.insert(tris.end(), ground.begin(), ground.end());
    };
    add_ground();

    // --------------------------
    // 2. 山地地形（z∈[0, ~70]）
    // 使用近似 2m 单元 => grid_size = scene_size / 2 = 200 单元
    // --------------------------
    auto add_mountain_terrain = [&]() {
        const int grid_size = 200; // 200×200 单元 -> 单元长度 ~2m
        const float size = scene_size;           // 400
        const float cell_size = size / grid_size; // ≈2.0
        const float x_start = -horizontal_half;
        const float y_start = -horizontal_half;

        // 生成高度图
        std::vector<std::vector<float>> height_map(grid_size + 1, std::vector<float>(grid_size + 1));
        for (int i = 0; i <= grid_size; ++i) {
            for (int j = 0; j <= grid_size; ++j) {
                float x = x_start + j * cell_size;
                float y = y_start + i * cell_size;
                height_map[i][j] = get_terrain_height(x, y);
            }
        }

        // 每个单元拆成两个三角形
        for (int i = 0; i < grid_size; ++i) {
            for (int j = 0; j < grid_size; ++j) {
                Vec3 v1(x_start + j * cell_size, y_start + i * cell_size, height_map[i][j]);
                Vec3 v2(x_start + (j + 1) * cell_size, y_start + i * cell_size, height_map[i][j + 1]);
                Vec3 v3(x_start + j * cell_size, y_start + (i + 1) * cell_size, height_map[i + 1][j]);
                Vec3 v4(x_start + (j + 1) * cell_size, y_start + (i + 1) * cell_size, height_map[i + 1][j + 1]);

                // 注意 Vec3 参数顺序与你代码库定义保持一致（这里采用 x,y,z）
                tris.push_back(Tri(v1, v2, v3));
                tris.push_back(Tri(v2, v4, v3));
            }
        }
    };
    add_mountain_terrain();

    // --------------------------
    // 3. 河流（按水平放大 S，宽度也放大）
    // --------------------------
    auto add_river = [&]() {
        const Vec3 start(-30.0f * S, 0.0f * S, 0.0f);
        const Vec3 end(30.0f * S, 0.0f * S, 0.0f);
        const float width = 3.0f * S; // 原 3 -> now 15
        const int segments = 20 * (int)std::ceil(S); // more segments for smoothness
        float dx = (end[0] - start[0]) / static_cast<float>(segments);

        for (int i = 0; i < segments; ++i) {
            float x1 = start[0] + i * dx;
            float y1 = start[1];
            float x2 = start[0] + (i + 1) * dx;
            float y2 = start[1];

            float h_terrain = get_terrain_height((x1 + x2) / 2.0f, (y1 + y2) / 2.0f);
            float river_z = h_terrain - 0.1f * vertical_scale;
            // clamp river z to not go above small positive value
            river_z = std::min(river_z, 0.1f * vertical_scale);
            river_z = std::max(river_z, 0.0f);

            auto seg = generate_box(
                (x1 + x2) * 0.5f - width / 2.0f, y1 - width / 2.0f, river_z,
                (x1 + x2) * 0.5f + width / 2.0f, y2 + width / 2.0f, river_z + 0.1f * vertical_scale
            );
            tris.insert(tris.end(), seg.begin(), seg.end());
        }
    };
    add_river();

    // --------------------------
    // 4. 基站及信号塔（位置按 S 放大，高度按 vertical_scale 放大）
    // --------------------------
    //Vec3 tower_hill_top(10.0f * S, 10.0f * S, 0.0f);
    //tower_hill_top[2] = get_terrain_height(tower_hill_top[0], tower_hill_top[1]);
    //auto add_base_station = [&]() {
    //    // --- 修改开始 ---
    //    const float len = 4.0f * S, wid = 3.0f * S;
    //    const float building_h = 3.0f;
    //    float build_z = tower_hill_top[2];
    //    auto building = generate_box(
    //        tower_hill_top[0] - len / 2.0f, tower_hill_top[1] - wid / 2.0f, build_z,
    //        tower_hill_top[0] + len / 2.0f, tower_hill_top[1] + wid / 2.0f, build_z + building_h
    //    );
    //    tris.insert(tris.end(), building.begin(), building.end());
    //    const float tower_rad = 0.4f * S;
    //    const float tower_h = 5.0f;
    //    auto tower = generate_box(
    //        tower_hill_top[0] - tower_rad, tower_hill_top[1] - tower_rad, build_z + building_h,
    //        tower_hill_top[0] + tower_rad, tower_hill_top[1] + tower_rad, build_z + building_h + tower_h
    //    );
    //    tris.insert(tris.end(), tower.begin(), tower.end());
    //    // --- 修改结束 ---
    //};
    //add_base_station();
    auto add_hill_house = [&]() {
        Vec3 house_pos(-10.0f * S, -10.0f * S, 0.0f);
        float h_terrain = get_terrain_height(house_pos[0], house_pos[1]);
        float house_z = h_terrain;
        const float len = 5.0f * S, wid = 4.0f * S;
        const float hgt = 3.5f;
        auto house = generate_box(
            house_pos[0] - len / 2.0f, house_pos[1] - wid / 2.0f, house_z,
            house_pos[0] + len / 2.0f, house_pos[1] + wid / 2.0f, house_z + hgt
        );
        tris.insert(tris.end(), house.begin(), house.end());
        // --- 修改结束 ---
    };
    add_hill_house();
    Vec3 tower_hill_top(10.0f * S, 10.0f * S, 0.0f);
    tower_hill_top[2] = get_terrain_height(tower_hill_top[0], tower_hill_top[1]);
    auto add_base_station = [&]() {
        const float len = 4.0f * S, wid = 3.0f * S, hgt = 2.5f * vertical_scale;
        float build_z = tower_hill_top[2] + 0.5f * vertical_scale;
        auto building = generate_box(
            tower_hill_top[0] - len / 2.0f, tower_hill_top[1] - wid / 2.0f, build_z,
            tower_hill_top[0] + len / 2.0f, tower_hill_top[1] + wid / 2.0f, build_z + hgt
        );
        tris.insert(tris.end(), building.begin(), building.end());
        // 塔体（底面按 S 放大，高度按 vertical_scale 放大）
        const float tower_rad = 0.4f * S, tower_h = 6.0f * vertical_scale;
        auto tower = generate_box(
            tower_hill_top[0] - tower_rad, tower_hill_top[1] - tower_rad, build_z + hgt,
            tower_hill_top[0] + tower_rad, tower_hill_top[1] + tower_rad, build_z + hgt + tower_h
        );
        tris.insert(tris.end(), tower.begin(), tower.end());
    };
    add_base_station();
    /*auto add_hill_house = [&]() {
        Vec3 house_pos(-10.0f * S, -10.0f * S, 0.0f);
        float h_terrain = get_terrain_height(house_pos[0], house_pos[1]);
        float house_z = h_terrain + 0.5f * vertical_scale;

        const float len = 5.0f * S, wid = 4.0f * S, hgt = 3.0f * vertical_scale;
        auto house = generate_box(
            house_pos[0] - len / 2.0f, house_pos[1] - wid / 2.0f, house_z,
            house_pos[0] + len / 2.0f, house_pos[1] + wid / 2.0f, house_z + hgt
        );
        tris.insert(tris.end(), house.begin(), house.end());
    };
    add_hill_house();*/

    // 输出场景信息
    std::cout << "[DFS Optim - Scaled 400m] Total triangles: " << tris.size()
        << "  (scene ≈ " << scene_size << " x " << scene_size << " m, peak ≈ 70m)" << std::endl;

    return tris;
}

// 生成圆盘三角面（用于湖泊、广场等圆形区域）
inline std::vector<Tri> generate_disc(float cx, float cy, float cz, float r, int segments) {
    std::vector<Tri> tris;
    Vec3 center(cx, cy, cz);
    for (int i = 0; i < segments; ++i) {
        float a1 = 2.0f * (float)M_PI * i / segments;
        float a2 = 2.0f * (float)M_PI * (i + 1) / segments;
        tris.emplace_back(center,
            Vec3(cx + r * cos(a1), cy + r * sin(a1), cz),
            Vec3(cx + r * cos(a2), cy + r * sin(a2), cz));
    }
    return tris;
}
// 生成圆柱体三角面（用于树干）
inline std::vector<Tri> generate_cylinder(float cx, float cy, float cz, float r, float h, int segments) {
    std::vector<Tri> tris;
    float hh = h / 2.0f;
    // 上下底面
    auto top = generate_disc(cx, cy, cz + hh, r, segments);
    auto bottom = generate_disc(cx, cy, cz - hh, r, segments);
    tris.insert(tris.end(), top.begin(), top.end());
    tris.insert(tris.end(), bottom.begin(), bottom.end());
    // 侧面
    for (int i = 0; i < segments; ++i) {
        float a1 = 2.0f * (float)M_PI * i / segments;
        float a2 = 2.0f * (float)M_PI * (i + 1) / segments;
        Vec3 p1(cx + r * cos(a1), cy + r * sin(a1), cz - hh);
        Vec3 p2(cx + r * cos(a2), cy + r * sin(a2), cz - hh);
        Vec3 p3(cx + r * cos(a1), cy + r * sin(a1), cz + hh);
        Vec3 p4(cx + r * cos(a2), cy + r * sin(a2), cz + hh);
        tris.emplace_back(p1, p2, p4);
        tris.emplace_back(p1, p4, p3);
    }
    return tris;
}
// 生成球体三角面（用于树冠）
inline std::vector<Tri> generate_sphere(float cx, float cy, float cz, float r, int segments) {
    std::vector<Tri> tris;
    int stacks = segments / 2;
    for (int i = 0; i < stacks; ++i) {
        float t1 = (float)M_PI * i / stacks;
        float t2 = (float)M_PI * (i + 1) / stacks;
        for (int j = 0; j < segments; ++j) {
            float p1 = 2.0f * (float)M_PI * j / segments;
            float p2 = 2.0f * (float)M_PI * (j + 1) / segments;
            tris.emplace_back(
                Vec3(cx + r * sin(t1) * cos(p1), cy + r * sin(t1) * sin(p1), cz + r * cos(t1)),
                Vec3(cx + r * sin(t2) * cos(p1), cy + r * sin(t2) * sin(p1), cz + r * cos(t2)),
                Vec3(cx + r * sin(t2) * cos(p2), cy + r * sin(t2) * sin(p2), cz + r * cos(t2))
            );
            tris.emplace_back(
                Vec3(cx + r * sin(t1) * cos(p1), cy + r * sin(t1) * sin(p1), cz + r * cos(t1)),
                Vec3(cx + r * sin(t2) * cos(p2), cy + r * sin(t2) * sin(p2), cz + r * cos(t2)),
                Vec3(cx + r * sin(t1) * cos(p2), cy + r * sin(t1) * sin(p2), cz + r * cos(t1))
            );
        }
    }
    return tris;
}
// 整合所有学校建筑及场景元素的单一函数 new
inline std::vector<Tri> generate_complete_school_scene() {
    std::vector<Tri> tris;
    const float SCENE_SIZE = 200.0f;  // 场景尺寸
    const float ROAD_WIDTH = 6.0f;    // 道路宽度
    std::default_random_engine rng(456);  // 固定随机种子，保证布局一致
    std::uniform_real_distribution<float> rand_pos(0.0f, SCENE_SIZE);
    std::uniform_real_distribution<float> rand_offset(-2.0f, 2.0f);  // 建筑位置随机偏移

    // -------------------------- 1. 基础地形 --------------------------
    // 地面
    auto ground = generate_box(0, 0, 0, SCENE_SIZE, SCENE_SIZE, 0.01f);
    tris.insert(tris.end(), ground.begin(), ground.end());

    // 十字主干道
    auto road_v = generate_box(SCENE_SIZE / 2 - ROAD_WIDTH / 2, 0, 0.02f,
        SCENE_SIZE / 2 + ROAD_WIDTH / 2, SCENE_SIZE, 0.01f);  // 南北向
    auto road_h = generate_box(0, SCENE_SIZE / 2 - ROAD_WIDTH / 2, 0.02f,
        SCENE_SIZE, SCENE_SIZE / 2 + ROAD_WIDTH / 2, 0.01f);  // 东西向
    tris.insert(tris.end(), road_v.begin(), road_v.end());
    tris.insert(tris.end(), road_h.begin(), road_h.end());


    // -------------------------- 2. 核心区域建筑 --------------------------
    // 中央广场（位于场景中心）
    const float PLAZA_RADIUS = 15.0f;
    auto plaza = generate_disc(SCENE_SIZE / 2, SCENE_SIZE / 2, 0.05f, PLAZA_RADIUS, 32);
    tris.insert(tris.end(), plaza.begin(), plaza.end());

    // 图书馆（广场中心）
    const float LIB_W = 30.0f, LIB_D = 25.0f, LIB_H = 25.0f;
    auto lib_body = generate_box(
        SCENE_SIZE / 2 - LIB_W / 2, SCENE_SIZE / 2 - LIB_D / 2, 0,
        SCENE_SIZE / 2 + LIB_W / 2, SCENE_SIZE / 2 + LIB_D / 2, LIB_H
    );
    auto lib_roof = generate_box(
        SCENE_SIZE / 2 - LIB_W / 2 * 1.05f, SCENE_SIZE / 2 - LIB_D / 2 * 1.05f, LIB_H,
        SCENE_SIZE / 2 + LIB_W / 2 * 1.05f, SCENE_SIZE / 2 + LIB_D / 2 * 1.05f, LIB_H + 2.0f
    );
    tris.insert(tris.end(), lib_body.begin(), lib_body.end());
    tris.insert(tris.end(), lib_roof.begin(), lib_roof.end());


    // -------------------------- 3. 教学区建筑 --------------------------
    // 教学楼群（广场左侧）
    const int TEACH_COUNT = 3;  // 3栋教学楼
    const float TEACH_W = 15.0f, TEACH_D = 10.0f, TEACH_H = 15.0f;
    const float TEACH_BASE_X = (SCENE_SIZE / 2 - PLAZA_RADIUS * 2) - TEACH_W;  // 广场左侧偏移
    for (int i = 0; i < TEACH_COUNT; ++i) {
        float x = TEACH_BASE_X + rand_offset(rng);
        float y = 30.0f + i * 25.0f + rand_offset(rng);  // Y方向间隔排列
        auto teach = generate_box(x, y, 0, x + TEACH_W, y + TEACH_D, TEACH_H);
        tris.insert(tris.end(), teach.begin(), teach.end());
    }


    // -------------------------- 4. 生活区建筑 --------------------------
    // 宿舍楼群（广场左上方）
    const int DORM_ROWS = 2, DORM_COLS = 2;  // 2x2布局
    const float DORM_W = 20.0f, DORM_D = 12.0f, DORM_H = 12.0f;
    const float DORM_BASE_X = TEACH_BASE_X;
    const float DORM_BASE_Y = SCENE_SIZE / 2 + PLAZA_RADIUS + 10.0f;
    for (int i = 0; i < DORM_ROWS; ++i) {
        for (int j = 0; j < DORM_COLS; ++j) {
            float x = DORM_BASE_X + i * (DORM_W + 5.0f) + rand_offset(rng);
            float y = DORM_BASE_Y + j * (DORM_D + 5.0f) + rand_offset(rng);
            auto dorm = generate_box(x, y, 0, x + DORM_W, y + DORM_D, DORM_H);
            tris.insert(tris.end(), dorm.begin(), dorm.end());
        }
    }


    // -------------------------- 5. 运动区建筑 --------------------------
    // 操场（右上角）
    const float STADIUM_W = 60.0f, STADIUM_D = 60.0f;
    const float FIELD_W = 40.0f, FIELD_D = 30.0f;
    const float STADIUM_X = SCENE_SIZE * 0.75f, STADIUM_Y = SCENE_SIZE * 0.75f;
    // 跑道（外围）
    auto stadium_track = generate_box(
        STADIUM_X - STADIUM_W / 2, STADIUM_Y - STADIUM_D / 2, 0.03f,
        STADIUM_X + STADIUM_W / 2, STADIUM_Y + STADIUM_D / 2, 0.01f
    );
    // 足球场（内部）
    auto stadium_field = generate_box(
        STADIUM_X - FIELD_W / 2, STADIUM_Y - FIELD_D / 2, 0.04f,
        STADIUM_X + FIELD_W / 2, STADIUM_Y + FIELD_D / 2, 0.01f
    );
    tris.insert(tris.end(), stadium_track.begin(), stadium_track.end());
    tris.insert(tris.end(), stadium_field.begin(), stadium_field.end());


    // -------------------------- 6. 自然景观 --------------------------
    // 湖泊（右上角）
    const float LAKE_W = 15.0f, LAKE_L = 50.0f;
    const float LAKE_X = SCENE_SIZE * 0.9f, LAKE_Y = SCENE_SIZE * 0.25f;
    auto lake_body = generate_box(  // 矩形主体
        LAKE_X - LAKE_W / 2, LAKE_Y - LAKE_L / 2, 0.02f,
        LAKE_X + LAKE_W / 2, LAKE_Y + LAKE_L / 2, 0.01f
    );
    auto lake_top = generate_disc(LAKE_X, LAKE_Y + LAKE_L / 2, 0.02f, LAKE_W / 2, 24);  // 顶部半圆
    auto lake_bottom = generate_disc(LAKE_X, LAKE_Y - LAKE_L / 2, 0.02f, LAKE_W / 2, 24);  // 底部半圆
    tris.insert(tris.end(), lake_body.begin(), lake_body.end());
    tris.insert(tris.end(), lake_top.begin(), lake_top.end());
    tris.insert(tris.end(), lake_bottom.begin(), lake_bottom.end());

    // 树木（随机分布+林荫道）
    const int TREE_COUNT = 100;
    for (int i = 0; i < TREE_COUNT; ++i) {
        float x = rand_pos(rng), y = rand_pos(rng);
        // 避开核心区域
        if (x > STADIUM_X - STADIUM_W / 2 && x < STADIUM_X + STADIUM_W / 2 &&
            y > STADIUM_Y - STADIUM_D / 2 && y < STADIUM_Y + STADIUM_D / 2) continue;
        if (x > LAKE_X - LAKE_W && x < LAKE_X + LAKE_W &&
            y > LAKE_Y - LAKE_L && y < LAKE_Y + LAKE_L) continue;

        // 树干+树冠
        auto trunk = generate_cylinder(x, y, 2.0f, 0.3f, 4.0f, 12);
        auto leaf = generate_sphere(x, y, 6.0f, 2.0f, 16);
        tris.insert(tris.end(), trunk.begin(), trunk.end());
        tris.insert(tris.end(), leaf.begin(), leaf.end());
    }

    return tris;
}
// 规模测试函数1
inline std::vector<Tri> generate_complete_school_scene1() {
    std::vector<Tri> tris;
    const float SCENE_SIZE = 200.0f;  // 场景尺寸
    const float ROAD_WIDTH = 6.0f;    // 道路宽度
    std::default_random_engine rng(456);  // 固定随机种子
    std::uniform_real_distribution<float> rand_pos(0.0f, SCENE_SIZE);
    std::uniform_real_distribution<float> rand_offset(-2.0f, 2.0f);

    // -------------------------- 1. 基础地形 (保持不变) --------------------------
    auto ground = generate_box(0, 0, 0, SCENE_SIZE, SCENE_SIZE, 0.01f);
    tris.insert(tris.end(), ground.begin(), ground.end());

    auto road_v = generate_box(SCENE_SIZE / 2 - ROAD_WIDTH / 2, 0, 0.02f,
        SCENE_SIZE / 2 + ROAD_WIDTH / 2, SCENE_SIZE, 0.01f);
    auto road_h = generate_box(0, SCENE_SIZE / 2 - ROAD_WIDTH / 2, 0.02f,
        SCENE_SIZE, SCENE_SIZE / 2 + ROAD_WIDTH / 2, 0.01f);
    tris.insert(tris.end(), road_v.begin(), road_v.end());
    tris.insert(tris.end(), road_h.begin(), road_h.end());

    // -------------------------- 2. 核心区域建筑 (保持不变) --------------------------
    const float PLAZA_RADIUS = 15.0f;
    auto plaza = generate_disc(SCENE_SIZE / 2, SCENE_SIZE / 2, 0.05f, PLAZA_RADIUS, 32);
    tris.insert(tris.end(), plaza.begin(), plaza.end());

    const float LIB_W = 30.0f, LIB_D = 25.0f, LIB_H = 25.0f;
    auto lib_body = generate_box(
        SCENE_SIZE / 2 - LIB_W / 2, SCENE_SIZE / 2 - LIB_D / 2, 0,
        SCENE_SIZE / 2 + LIB_W / 2, SCENE_SIZE / 2 + LIB_D / 2, LIB_H
    );
    auto lib_roof = generate_box(
        SCENE_SIZE / 2 - LIB_W / 2 * 1.05f, SCENE_SIZE / 2 - LIB_D / 2 * 1.05f, LIB_H,
        SCENE_SIZE / 2 + LIB_W / 2 * 1.05f, SCENE_SIZE / 2 + LIB_D / 2 * 1.05f, LIB_H + 2.0f
    );
    tris.insert(tris.end(), lib_body.begin(), lib_body.end());
    tris.insert(tris.end(), lib_roof.begin(), lib_roof.end());

    // -------------------------- 3. 教学区建筑 (已削减) --------------------------
    // [修改] 教学楼从 3 栋改为 1 栋
    const int TEACH_COUNT = 2;
    const float TEACH_W = 15.0f, TEACH_D = 10.0f, TEACH_H = 15.0f;
    const float TEACH_BASE_X = (SCENE_SIZE / 2 - PLAZA_RADIUS * 2) - TEACH_W;
    for (int i = 0; i < TEACH_COUNT; ++i) {
        float x = TEACH_BASE_X + rand_offset(rng);
        float y = 30.0f + i * 25.0f + rand_offset(rng);
        auto teach = generate_box(x, y, 0, x + TEACH_W, y + TEACH_D, TEACH_H);
        tris.insert(tris.end(), teach.begin(), teach.end());
    }

    // -------------------------- 4. 生活区建筑 (已削减) --------------------------
    // [修改] 宿舍楼行数从 2 改为 1 (总数 4 -> 2)
    const int DORM_ROWS = 1;
    const int DORM_COLS = 2;
    const float DORM_W = 20.0f, DORM_D = 12.0f, DORM_H = 12.0f;
    const float DORM_BASE_X = TEACH_BASE_X;
    const float DORM_BASE_Y = SCENE_SIZE / 2 + PLAZA_RADIUS + 10.0f;
    for (int i = 0; i < DORM_ROWS; ++i) {
        for (int j = 0; j < DORM_COLS; ++j) {
            float x = DORM_BASE_X + i * (DORM_W + 5.0f) + rand_offset(rng);
            float y = DORM_BASE_Y + j * (DORM_D + 5.0f) + rand_offset(rng);
            auto dorm = generate_box(x, y, 0, x + DORM_W, y + DORM_D, DORM_H);
            tris.insert(tris.end(), dorm.begin(), dorm.end());
        }
    }

    // -------------------------- 5. 运动区建筑 (保持不变) --------------------------
    const float STADIUM_W = 60.0f, STADIUM_D = 60.0f;
    const float FIELD_W = 40.0f, FIELD_D = 30.0f;
    const float STADIUM_X = SCENE_SIZE * 0.75f, STADIUM_Y = SCENE_SIZE * 0.75f;

    auto stadium_track = generate_box(
        STADIUM_X - STADIUM_W / 2, STADIUM_Y - STADIUM_D / 2, 0.03f,
        STADIUM_X + STADIUM_W / 2, STADIUM_Y + STADIUM_D / 2, 0.01f
    );
    auto stadium_field = generate_box(
        STADIUM_X - FIELD_W / 2, STADIUM_Y - FIELD_D / 2, 0.04f,
        STADIUM_X + FIELD_W / 2, STADIUM_Y + FIELD_D / 2, 0.01f
    );
    tris.insert(tris.end(), stadium_track.begin(), stadium_track.end());
    tris.insert(tris.end(), stadium_field.begin(), stadium_field.end());

    // -------------------------- 6. 自然景观 (已削减) --------------------------
    const float LAKE_W = 15.0f, LAKE_L = 50.0f;
    const float LAKE_X = SCENE_SIZE * 0.9f, LAKE_Y = SCENE_SIZE * 0.25f;
    auto lake_body = generate_box(
        LAKE_X - LAKE_W / 2, LAKE_Y - LAKE_L / 2, 0.02f,
        LAKE_X + LAKE_W / 2, LAKE_Y + LAKE_L / 2, 0.01f
    );
    auto lake_top = generate_disc(LAKE_X, LAKE_Y + LAKE_L / 2, 0.02f, LAKE_W / 2, 24);
    auto lake_bottom = generate_disc(LAKE_X, LAKE_Y - LAKE_L / 2, 0.02f, LAKE_W / 2, 24);
    tris.insert(tris.end(), lake_body.begin(), lake_body.end());
    tris.insert(tris.end(), lake_top.begin(), lake_top.end());
    tris.insert(tris.end(), lake_bottom.begin(), lake_bottom.end());

    // [修改] 树木数量从 100 减少到 50 (树木的面数非常多，减少它对验证性能影响最明显)
    const int TREE_COUNT = 50;
    for (int i = 0; i < TREE_COUNT; ++i) {
        float x = rand_pos(rng), y = rand_pos(rng);
        if (x > STADIUM_X - STADIUM_W / 2 && x < STADIUM_X + STADIUM_W / 2 &&
            y > STADIUM_Y - STADIUM_D / 2 && y < STADIUM_Y + STADIUM_D / 2) continue;
        if (x > LAKE_X - LAKE_W && x < LAKE_X + LAKE_W &&
            y > LAKE_Y - LAKE_L && y < LAKE_Y + LAKE_L) continue;

        auto trunk = generate_cylinder(x, y, 2.0f, 0.3f, 4.0f, 12);
        auto leaf = generate_sphere(x, y, 6.0f, 2.0f, 16);
        tris.insert(tris.end(), trunk.begin(), trunk.end());
        tris.insert(tris.end(), leaf.begin(), leaf.end());
    }

    return tris;
}


// 辅助函数：为建筑添加窗户 
inline void add_windows_to_building(std::vector<Tri>& tris, float cx, float cy, float z_base, float w, float d, float h) {
    float win_h = 1.5f;       // 窗高
    float win_w = 1.2f;       // 窗宽
    float win_sp_v = 3.0f;    // 垂直间距
    float win_sp_h = 2.5f;    // 水平间距
    float depth = 0.1f;       // 突出深度

    int num_floors = (int)((h - 1.0f) / win_sp_v);
    if (num_floors < 1) num_floors = 1;

    // 1. 正面 (Y-) 和 背面 (Y+)
    int num_win_x = (int)((w - win_sp_h) / (win_w + win_sp_h));
    if (num_win_x < 1) num_win_x = 1;

    // 计算起始 X (居中)
    float start_x = cx - (num_win_x * (win_w + win_sp_h) - win_sp_h) / 2.0f + win_w / 2.0f;
    // 注意：Python代码里的居中逻辑略有不同，这里采用更通用的居中算法，确保对称

    for (int f = 0; f < num_floors; ++f) {
        float z = z_base + f * win_sp_v + win_sp_v / 2.0f;
        for (int i = 0; i < num_win_x; ++i) {
            float x = start_x + i * (win_w + win_sp_h) - win_w / 2.0f; // 回到左上角坐标用于生成box

            // 正面窗户 (Y = cy - d/2)
            auto wf = generate_box(x, cy - d / 2 - depth, z - win_h / 2, x + win_w, cy - d / 2, z + win_h / 2);
            tris.insert(tris.end(), wf.begin(), wf.end());

            // 背面窗户 (Y = cy + d/2)
            auto wb = generate_box(x, cy + d / 2, z - win_h / 2, x + win_w, cy + d / 2 + depth, z + win_h / 2);
            tris.insert(tris.end(), wb.begin(), wb.end());
        }
    }

    // 2. 左面 (X-) 和 右面 (X+)
    int num_win_y = (int)((d - win_sp_h) / (win_w + win_sp_h));
    if (num_win_y < 1) num_win_y = 1;
    float start_y = cy - (num_win_y * (win_w + win_sp_h) - win_sp_h) / 2.0f + win_w / 2.0f;

    for (int f = 0; f < num_floors; ++f) {
        float z = z_base + f * win_sp_v + win_sp_v / 2.0f;
        for (int i = 0; i < num_win_y; ++i) {
            float y = start_y + i * (win_w + win_sp_h) - win_w / 2.0f;

            // 左面窗户 (X = cx - w/2)
            auto wl = generate_box(cx - w / 2 - depth, y, z - win_h / 2, cx - w / 2, y + win_w, z + win_h / 2);
            tris.insert(tris.end(), wl.begin(), wl.end());

            // 右面窗户 (X = cx + w/2)
            auto wr = generate_box(cx + w / 2, y, z - win_h / 2, cx + w / 2 + depth, y + win_w, z + win_h / 2);
            tris.insert(tris.end(), wr.begin(), wr.end());
        }
    }
}
//规模测试函数2
inline std::vector<Tri> generate_complete_school_scene2() {
    std::vector<Tri> tris;
    const float SCENE_WIDTH = 200.0f;
    const float SCENE_DEPTH = 200.0f;
    const float ROAD_WIDTH = 6.0f;
    std::default_random_engine rng(456); // 对应 Python random.seed(456)
    std::uniform_real_distribution<float> rand_pos(0.0f, SCENE_WIDTH);
    std::uniform_real_distribution<float> rand_offset(-2.0f, 2.0f);

    // ================= 1. 地面与道路 =================
    auto ground = generate_box(0, 0, 0, SCENE_WIDTH, SCENE_DEPTH, 0.01f);
    tris.insert(tris.end(), ground.begin(), ground.end());

    // 南北路
    auto road_ns = generate_box(SCENE_WIDTH / 2 - ROAD_WIDTH / 2, 0, 0.02f, SCENE_WIDTH / 2 + ROAD_WIDTH / 2, SCENE_DEPTH, 0.01f);
    tris.insert(tris.end(), road_ns.begin(), road_ns.end());
    // 东西路
    auto road_ew = generate_box(0, SCENE_DEPTH / 2 - ROAD_WIDTH / 2, 0.02f, SCENE_WIDTH, SCENE_DEPTH / 2 + ROAD_WIDTH / 2, 0.01f);
    tris.insert(tris.end(), road_ew.begin(), road_ew.end());

    // ================= 2. 核心区域 (广场 & 图书馆) =================
    float PLAZA_L = 70.0f, PLAZA_W = 60.0f;
    float PLAZA_X = SCENE_WIDTH / 2, PLAZA_Y = SCENE_DEPTH / 2;
    // 广场 (Python用的是Cube, 这里沿用box)
    auto plaza = generate_box(PLAZA_X - PLAZA_L / 2, PLAZA_Y - PLAZA_W / 2, 0.02f, PLAZA_X + PLAZA_L / 2, PLAZA_Y + PLAZA_W / 2, 0.03f);
    tris.insert(tris.end(), plaza.begin(), plaza.end());

    // 图书馆主体
    float LIB_H = 25.0f, LIB_W = 30.0f, LIB_D = 25.0f;
    auto lib_body = generate_box(PLAZA_X - LIB_W / 2, PLAZA_Y - LIB_D / 2, 0, PLAZA_X + LIB_W / 2, PLAZA_Y + LIB_D / 2, LIB_H);
    tris.insert(tris.end(), lib_body.begin(), lib_body.end());

    // 图书馆屋顶
    auto lib_roof = generate_box(PLAZA_X - LIB_W * 1.05f / 2, PLAZA_Y - LIB_D * 1.05f / 2, LIB_H, PLAZA_X + LIB_W * 1.05f / 2, PLAZA_Y + LIB_D * 1.05f / 2, LIB_H + 2.0f);
    tris.insert(tris.end(), lib_roof.begin(), lib_roof.end());

    // 图书馆大门 (正面 Y-)
    auto lib_door = generate_box(PLAZA_X - 3.0f, PLAZA_Y - LIB_D / 2 - 0.2f, 0, PLAZA_X + 3.0f, PLAZA_Y - LIB_D / 2, 4.0f);
    tris.insert(tris.end(), lib_door.begin(), lib_door.end());

    // 图书馆窗户
    add_windows_to_building(tris, PLAZA_X, PLAZA_Y, 5.0f, LIB_W, LIB_D, LIB_H * 0.75f);

    // ================= 3. 教学楼 (Teaching Bldg) =================
    // Python: random.seed(123) for buildings
    std::default_random_engine rng_bldg(123);
    std::uniform_real_distribution<float> rand_bldg_off(-2.0f, 2.0f);
    std::uniform_real_distribution<float> rand_h(8.0f, 20.0f);

    float TEACH_X = 45.0f; // 100 - 35 - 20
    for (int j = 0; j < 3; ++j) {
        float x = TEACH_X + rand_bldg_off(rng_bldg);
        float y = 30.0f + j * 20.0f + rand_bldg_off(rng_bldg);
        float h = rand_h(rng_bldg);
        float w = 15.0f, d = 10.0f;

        auto bldg = generate_box(x - w / 2, y - d / 2, 0, x + w / 2, y + d / 2, h);
        tris.insert(tris.end(), bldg.begin(), bldg.end());
        add_windows_to_building(tris, x, y, 0, w, d, h);
    }

    // ================= 4. 宿舍楼 (Dormitory) =================
    float DORM_X = 45.0f;
    float DORM_Y = 140.0f;
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            float x = DORM_X + i * 25.0f + rand_bldg_off(rng_bldg);
            float y = DORM_Y + j * 20.0f + rand_bldg_off(rng_bldg);
            float h = std::uniform_real_distribution<float>(8.0f, 15.0f)(rng_bldg);
            float w = 20.0f, d = 12.0f;

            auto bldg = generate_box(x - w / 2, y - d / 2, 0, x + w / 2, y + d / 2, h);
            tris.insert(tris.end(), bldg.begin(), bldg.end());
            add_windows_to_building(tris, x, y, 0, w, d, h);
        }
    }

    // ================= 5. 随机建筑 (Random) =================
    // 对应 Python 中的 10 个随机建筑
    for (int k = 0; k < 10; ++k) {
        float x = rand_pos(rng_bldg); // 注意这里延用 rng_bldg 保持 Python 逻辑
        float y = rand_pos(rng_bldg);

        // 避让逻辑 (简化版包围盒检查)
        bool collision = false;
        // 广场
        if (x > PLAZA_X - PLAZA_L / 2 && x < PLAZA_X + PLAZA_L / 2 && y > PLAZA_Y - PLAZA_W / 2 && y < PLAZA_Y + PLAZA_W / 2) collision = true;
        // 操场
        if (x > 120 && x < 180 && y > 120 && y < 180) collision = true;
        // 宿舍区
        if (x > DORM_X - 30 && x < DORM_X + 60 && y > DORM_Y - 30 && y < DORM_Y + 60) collision = true;
        // 湖泊
        if (x > 172.5f && x < 187.5f && y > 17.5f && y < 82.5f) collision = true;

        if (collision) continue;

        float h = rand_h(rng_bldg);
        float w = std::uniform_real_distribution<float>(10.0f, 15.0f)(rng_bldg);
        float d = std::uniform_real_distribution<float>(10.0f, 15.0f)(rng_bldg);

        auto bldg = generate_box(x - w / 2, y - d / 2, 0, x + w / 2, y + d / 2, h);
        tris.insert(tris.end(), bldg.begin(), bldg.end());
        add_windows_to_building(tris, x, y, 0, w, d, h);
    }

    // ================= 6. 操场 (Stadium) =================
    float STADIUM_X = SCENE_WIDTH * 0.75f;
    float STADIUM_Y = SCENE_DEPTH * 0.75f;
    // 草坪
    auto field = generate_box(STADIUM_X - 25, STADIUM_Y - 15, 0.04f, STADIUM_X + 25, STADIUM_Y + 15, 0.01f);
    tris.insert(tris.end(), field.begin(), field.end());
    // 跑道 (上下直道)
    auto track_top = generate_box(STADIUM_X - 25, STADIUM_Y + 15 + 4, 0.03f, STADIUM_X + 25, STADIUM_Y + 15 + 4 + 4, 0.01f);
    auto track_bot = generate_box(STADIUM_X - 25, STADIUM_Y - 15 - 4 - 4, 0.03f, STADIUM_X + 25, STADIUM_Y - 15 - 4, 0.01f);
    tris.insert(tris.end(), track_top.begin(), track_top.end());
    tris.insert(tris.end(), track_bot.begin(), track_bot.end());
    // 跑道 (左右弯道 - 用圆盘模拟)
    // 左
    auto track_l = generate_disc(STADIUM_X - 25, STADIUM_Y, 0.03f, 15 + 8, 32); // 外径
    tris.insert(tris.end(), track_l.begin(), track_l.end());
    // 右
    auto track_r = generate_disc(STADIUM_X + 25, STADIUM_Y, 0.03f, 15 + 8, 32);
    tris.insert(tris.end(), track_r.begin(), track_r.end());
    // 注意：这里用disc模拟跑道弯道会是实心的，如果需要空心圆环，需要减去内部disc，这里为保持简单直接画实心

    // ================= 7. 湖泊 (Lake) =================
    float LAKE_X = SCENE_WIDTH * 0.9f;
    float LAKE_Y = SCENE_DEPTH * 0.25f; // 50.0
    float LAKE_W = 15.0f;
    float LAKE_LEN = 50.0f;

    // 湖身
    auto lake_body = generate_box(LAKE_X - LAKE_W / 2, LAKE_Y - LAKE_LEN / 2, 0.02f, LAKE_X + LAKE_W / 2, LAKE_Y + LAKE_LEN / 2, 0.01f);
    tris.insert(tris.end(), lake_body.begin(), lake_body.end());
    // 湖顶/底半圆
    auto lake_top = generate_disc(LAKE_X, LAKE_Y + LAKE_LEN / 2, 0.02f, LAKE_W / 2, 24);
    auto lake_bot = generate_disc(LAKE_X, LAKE_Y - LAKE_LEN / 2, 0.02f, LAKE_W / 2, 24);
    tris.insert(tris.end(), lake_top.begin(), lake_top.end());
    tris.insert(tris.end(), lake_bot.begin(), lake_bot.end());

    // ================= 8. 树木 (随机 + 林荫道) =================
    // A. 随机树木 (100棵)
    int tree_count = 100;
    for (int i = 0; i < tree_count; ++i) {
        float x = rand_pos(rng);
        float y = rand_pos(rng);

        // 避让逻辑 (同上)
        bool collision = false;
        if (x > PLAZA_X - PLAZA_L / 2 && x < PLAZA_X + PLAZA_L / 2 && y > PLAZA_Y - PLAZA_W / 2 && y < PLAZA_Y + PLAZA_W / 2) collision = true;
        if (x > 120 && x < 180 && y > 120 && y < 180) collision = true;
        if (x > DORM_X - 30 && x < DORM_X + 60 && y > DORM_Y - 30 && y < DORM_Y + 60) collision = true;
        if (x > 172.5f && x < 187.5f && y > 17.5f && y < 82.5f) collision = true;

        if (collision) continue;

        auto trunk = generate_cylinder(x, y, 2.0f, 0.3f, 4.0f, 12);
        auto leaf = generate_sphere(x, y, 6.0f, 2.0f, 16);
        tris.insert(tris.end(), trunk.begin(), trunk.end());
        tris.insert(tris.end(), leaf.begin(), leaf.end());
    }

    // B. 林荫道 (Avenues)
    float tree_sp = 6.0f;
    float road_off = ROAD_WIDTH / 2 + 4.0f;

    // 垂直路两侧
    float av_x[2] = { SCENE_WIDTH / 2 - road_off, SCENE_WIDTH / 2 + road_off };
    for (float x : av_x) {
        // 下段
        for (float y = 10.0f; y < PLAZA_Y - PLAZA_W / 2; y += tree_sp) {
            auto trunk = generate_cylinder(x, y, 2.5f, 0.4f, 5.0f, 12);
            auto leaf = generate_sphere(x, y, 6.5f, 2.5f, 16);
            tris.insert(tris.end(), trunk.begin(), trunk.end());
            tris.insert(tris.end(), leaf.begin(), leaf.end());
        }
        // 上段
        for (float y = PLAZA_Y + PLAZA_W / 2; y < SCENE_DEPTH - 10.0f; y += tree_sp) {
            auto trunk = generate_cylinder(x, y, 2.5f, 0.4f, 5.0f, 12);
            auto leaf = generate_sphere(x, y, 6.5f, 2.5f, 16);
            tris.insert(tris.end(), trunk.begin(), trunk.end());
            tris.insert(tris.end(), leaf.begin(), leaf.end());
        }
    }
    // 水平路两侧
    float av_y[2] = { SCENE_DEPTH / 2 - road_off, SCENE_DEPTH / 2 + road_off };
    for (float y : av_y) {
        // 左段
        for (float x = 10.0f; x < PLAZA_X - PLAZA_L / 2; x += tree_sp) {
            auto trunk = generate_cylinder(x, y, 2.5f, 0.4f, 5.0f, 12);
            auto leaf = generate_sphere(x, y, 6.5f, 2.5f, 16);
            tris.insert(tris.end(), trunk.begin(), trunk.end());
            tris.insert(tris.end(), leaf.begin(), leaf.end());
        }
        // 右段
        for (float x = PLAZA_X + PLAZA_L / 2; x < SCENE_WIDTH - 10.0f; x += tree_sp) {
            auto trunk = generate_cylinder(x, y, 2.5f, 0.4f, 5.0f, 12);
            auto leaf = generate_sphere(x, y, 6.5f, 2.5f, 16);
            tris.insert(tris.end(), trunk.begin(), trunk.end());
            tris.insert(tris.end(), leaf.begin(), leaf.end());
        }
    }
    return tris;
}

//规模测试函数1-减少三角面数
inline std::vector<Tri> generate_classroom_scene_4k() {
    std::vector<Tri> tris;
    tris.reserve(5000);
    // -------------------------- 核心参数 --------------------------
    const float room_width = 12.0f;
    const float room_length = 16.0f;
    const float room_height = 3.5f;
    // -------------------------- 1. 地面与天花板 (细分适度降低) --------------------------
    generate_grid_plane(tris, 0, 0, 0, room_width, room_length, 24, 30);
    generate_grid_plane(tris, 0, 0, room_height, room_width, room_length, 22, 30);
    // -------------------------- 2. 墙壁 (保持原有细分) --------------------------
    // 墙壁总计约 664 面
    int wall_segs_l = 3;
    int wall_segs_w = 12;
    int wall_segs_h = 4;
    auto left_wall = generate_box_new(0, 0, 0, 0, room_length, room_height, 1, wall_segs_l, wall_segs_h);
    tris.insert(tris.end(), left_wall.begin(), left_wall.end());
    auto right_wall = generate_box_new(room_width, 0, 0, room_width, room_length, room_height, 1, wall_segs_l, wall_segs_h);
    tris.insert(tris.end(), right_wall.begin(), right_wall.end());
    auto back_wall = generate_box_new(0, 0, 0, room_width, 0, room_height, wall_segs_w, 1, wall_segs_h);
    tris.insert(tris.end(), back_wall.begin(), back_wall.end());
    auto front_wall = generate_box_new(0, room_length, 0, room_width, room_length, room_height, wall_segs_w, 1, wall_segs_h);
    tris.insert(tris.end(), front_wall.begin(), front_wall.end());
    // -------------------------- 3. 学生桌椅区 (4x4) --------------------------
    // 16套桌椅 x 72面/套 = 1152 面
    const int rows = 4;
    const int cols = 4;
    const float row_spacing = 2.5f;
    const float col_spacing = 2.2f;
    const float desk_top_w = 1.0f;
    const float desk_top_l = 0.6f;
    const float desk_top_thick = 0.1f;
    const float leg_w = 0.1f;
    const float leg_l = 0.1f;
    const float leg_h = 0.65f;
    const float chair_l = 0.5f;
    const float total_desk_w = (cols - 1) * col_spacing + desk_top_w;
    const float total_desk_l = (rows - 1) * row_spacing + desk_top_l + chair_l;
    const float first_col_x = (room_width - total_desk_w) / 2.0f;
    const float first_row_y = (room_length - total_desk_l) / 2.0f + chair_l;
    for (int r = 0; r < rows; ++r) {
        float row_y = first_row_y + r * row_spacing;
        for (int c = 0; c < cols; ++c) {
            float col_x = first_col_x + c * col_spacing;
            // 桌面
            auto desk_top = generate_box_new(col_x, row_y, leg_h, col_x + desk_top_w, row_y + desk_top_l, leg_h + desk_top_thick);
            tris.insert(tris.end(), desk_top.begin(), desk_top.end());
            // 桌腿
            auto l1 = generate_box_new(col_x, row_y, 0, col_x + leg_w, row_y + leg_l, leg_h);
            auto l2 = generate_box_new(col_x + desk_top_w - leg_w, row_y, 0, col_x + desk_top_w, row_y + leg_l, leg_h);
            auto l3 = generate_box_new(col_x, row_y + desk_top_l - leg_l, 0, col_x + leg_w, row_y + desk_top_l, leg_h);
            auto l4 = generate_box_new(col_x + desk_top_w - leg_w, row_y + desk_top_l - leg_l, 0, col_x + desk_top_w, row_y + desk_top_l, leg_h);
            tris.insert(tris.end(), l1.begin(), l1.end());
            tris.insert(tris.end(), l2.begin(), l2.end());
            tris.insert(tris.end(), l3.begin(), l3.end());
            tris.insert(tris.end(), l4.begin(), l4.end());
            // 椅子
            auto chair = generate_box(col_x + (desk_top_w - 0.4f) / 2.0f, row_y - chair_l, 0, col_x + (desk_top_w - 0.4f) / 2.0f + 0.4f, row_y, 0.7f);
            tris.insert(tris.end(), chair.begin(), chair.end());
        }
    }
    // 讲台
    auto podium_main = generate_box_new(5.0f, 16.5f, 0, 7.0f, 17.7f, 1.0f, 2, 2, 1);
    tris.insert(tris.end(), podium_main.begin(), podium_main.end());
    // 黑板
    auto blackboard = generate_box_new(1.0f, 17.9f, 0.8f, 11.0f, 18.0f, 3.2f, 10, 1, 3);
    tris.insert(tris.end(), blackboard.begin(), blackboard.end());
    // 音响
    auto speaker = generate_box_new(11.0f, 17.8f, 2.8f, 11.8f, 18.0f, 3.2f);
    tris.insert(tris.end(), speaker.begin(), speaker.end());
    // 窗户
    const float win_w_thick = 0.1f;
    const float win_d_len = 1.4f;
    const float win_h = 0.6f;
    for (int row = 0; row < 2; ++row) {
        float win_z0 = 0.9f + row * 0.9f;
        for (int col = 0; col < 3; ++col) {
            float win_y0 = 2.0f + col * 4.5f;
            auto window = generate_box_new(0.0f, win_y0, win_z0, win_w_thick, win_y0 + win_d_len, win_z0 + win_h);
            tris.insert(tris.end(), window.begin(), window.end());
        }
    }
    // 门
    auto back_door = generate_box_new(0.0f, 0.0f, 0.0f, 0.9f, 0.05f, 2.1f);
    tris.insert(tris.end(), back_door.begin(), back_door.end());
    auto front_door = generate_box_new(11.9f, 15.8f, 0.0f, 11.9f + 0.05f, 15.8f + 1.6f, 2.1f);
    tris.insert(tris.end(), front_door.begin(), front_door.end());

    std::cout << "教室场景(4K-5K优化版)生成完成，三角面总数: " << tris.size() << std::endl;
    return tris;
}

inline std::vector<Tri> generate_classroom_scene_2k_final() {
    std::vector<Tri> tris;
    tris.reserve(2500);
    const float room_width = 12.0f;
    const float room_length = 16.0f;
    const float room_height = 3.5f;
    // -------------------------- 1. 地面与天花板 --------------------------
    // 10x14 = 140格 = 280面 * 2 = 560面
    generate_grid_plane(tris, 0, 0, 0, room_width, room_length, 16, 18);
    generate_grid_plane(tris, 0, 0, room_height, room_width, room_length, 16, 18);

    // -------------------------- 2. 墙壁 --------------------------
    // 约 368 面
    int wall_segs_l = 2; int wall_segs_w = 8; int wall_segs_h = 3;
    auto left_wall = generate_box_new(0, 0, 0, 0, room_length, room_height, 1, wall_segs_l, wall_segs_h);
    tris.insert(tris.end(), left_wall.begin(), left_wall.end());
    auto right_wall = generate_box_new(room_width, 0, 0, room_width, room_length, room_height, 1, wall_segs_l, wall_segs_h);
    tris.insert(tris.end(), right_wall.begin(), right_wall.end());
    auto back_wall = generate_box_new(0, 0, 0, room_width, 0, room_height, wall_segs_w, 1, wall_segs_h);
    tris.insert(tris.end(), back_wall.begin(), back_wall.end());
    auto front_wall = generate_box_new(0, room_length, 0, room_width, room_length, room_height, wall_segs_w, 1, wall_segs_h);
    tris.insert(tris.end(), front_wall.begin(), front_wall.end());
    const int rows = 3; const int cols = 3;
    const float row_spacing = 2.5f; const float col_spacing = 2.2f;
    const float desk_top_w = 1.0f; const float desk_top_l = 0.6f; const float desk_top_thick = 0.1f;
    const float leg_w = 0.1f; const float leg_l = 0.1f; const float leg_h = 0.65f; const float chair_l = 0.5f;
    const float total_desk_w = (cols - 1) * col_spacing + desk_top_w;
    const float total_desk_l = (rows - 1) * row_spacing + desk_top_l + chair_l;
    const float first_col_x = (room_width - total_desk_w) / 2.0f;
    const float first_row_y = (room_length - total_desk_l) / 2.0f + chair_l;
    for (int r = 0; r < rows; ++r) {
        float row_y = first_row_y + r * row_spacing;
        for (int c = 0; c < cols; ++c) {
            float col_x = first_col_x + c * col_spacing;
            // 桌面
            auto desk_top = generate_box_new(col_x, row_y, leg_h, col_x + desk_top_w, row_y + desk_top_l, leg_h + desk_top_thick);
            tris.insert(tris.end(), desk_top.begin(), desk_top.end());
            // 桌腿
            auto l1 = generate_box_new(col_x, row_y, 0, col_x + leg_w, row_y + leg_l, leg_h);
            auto l2 = generate_box_new(col_x + desk_top_w - leg_w, row_y, 0, col_x + desk_top_w, row_y + leg_l, leg_h);
            auto l3 = generate_box_new(col_x, row_y + desk_top_l - leg_l, 0, col_x + leg_w, row_y + desk_top_l, leg_h);
            auto l4 = generate_box_new(col_x + desk_top_w - leg_w, row_y + desk_top_l - leg_l, 0, col_x + desk_top_w, row_y + desk_top_l, leg_h);
            tris.insert(tris.end(), l1.begin(), l1.end()); tris.insert(tris.end(), l2.begin(), l2.end());
            tris.insert(tris.end(), l3.begin(), l3.end()); tris.insert(tris.end(), l4.begin(), l4.end());
            // 椅子
            auto chair = generate_box(col_x + (desk_top_w - 0.4f) / 2.0f, row_y - chair_l, 0, col_x + (desk_top_w - 0.4f) / 2.0f + 0.4f, row_y, 0.7f);
            tris.insert(tris.end(), chair.begin(), chair.end());
        }
    }
    // 讲台 (12面)
    auto podium = generate_box_new(5.0f, 16.5f, 0, 7.0f, 17.7f, 1.0f);
    tris.insert(tris.end(), podium.begin(), podium.end());
    // 黑板 (12面)
    auto blackboard = generate_box_new(1.0f, 17.9f, 0.8f, 11.0f, 18.0f, 3.2f);
    tris.insert(tris.end(), blackboard.begin(), blackboard.end());
    // 窗户 (【修改】2行2列 = 4个 = 48面)
    const float win_w_thick = 0.1f; const float win_d_len = 1.4f; const float win_h = 0.6f;
    for (int row = 0; row < 2; ++row) {
        float win_z0 = 1.2f + row * 1.0f; // 高度：1.2m 和 2.2m
        for (int col = 0; col < 2; ++col) {
            float win_y0 = 3.5f + col * 5.0f; // 间距：3.5m 和 8.5m
            auto window = generate_box_new(0.0f, win_y0, win_z0, win_w_thick, win_y0 + win_d_len, win_z0 + win_h);
            tris.insert(tris.end(), window.begin(), window.end());
        }
    }
    // 门 (24面)
    auto bd = generate_box_new(0.0f, 0.0f, 0.0f, 0.9f, 0.05f, 2.1f); tris.insert(tris.end(), bd.begin(), bd.end());
    auto fd = generate_box_new(11.9f, 15.8f, 0.0f, 11.9f + 0.05f, 15.8f + 1.6f, 2.1f); tris.insert(tris.end(), fd.begin(), fd.end());
    std::cout << "教室场景(2K终极版-4窗户)生成完成，三角面总数: " << tris.size() << " (预计 ~2124)" << std::endl;
    return tris;
}
