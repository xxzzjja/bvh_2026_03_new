#pragma once
#include <vector>
#include <bvh/v2/vec.h>
#include <bvh/v2/ray.h>
#include <bvh/v2/node.h>
#include <bvh/v2/tri.h>
#include <bvh/v2/FastNoiseLite.h>
#include <bvh/v2/common.h>
#include<math.h>
#include <random>
#include <unordered_map> 
#define M_PI 3.14159265358979323846
using Tri = bvh::v2::Tri<Scalar, 3>;
using Scalar = float;
using Vec3 = bvh::v2::Vec<Scalar, 3>;
using Tri = bvh::v2::Tri<Scalar, 3>;
enum MaterialType {
    MAT_AIR = 0,
    MAT_CONCRETE = 1,  // 建筑主体、墙体
    MAT_GLASS = 2,     // 窗户（透光）
    MAT_WOOD = 3,      // 门、树干（不透明，有一定反射）
    MAT_ASPHALT = 4,   // 道路（沥青）
    MAT_GRASS = 5,     // 绿地、草地
    MAT_LEAF = 6,       // 树冠（树叶，可自定义半透明特性）
    MAT_PLASTIC = 7,
    MAT_WATER = 8,
    MAT_SOIL = 9
};
struct Material {
    MaterialType type;
    float refractive_index;
    float reflectivity;
    float transmissivity;
    float absorption;
};

std::unordered_map<int, Material> material_table = {
    {0, {MAT_AIR,      1.0f, 0.0f, 1.0f, 0.0f}},       // 空气（完全透明）
    {1, {MAT_CONCRETE, 2.0f, 0.6f, 0.0f, 0.05f}},      // 混凝土（高反射，不透明）
    {2, {MAT_GLASS,    1.5f, 0.05f, 0.95f, 0.01f}},    // 玻璃（高透光，低反射）
    {3, {MAT_WOOD,     1.6f, 0.3f, 0.0f, 0.1f}},       // 木材（中等反射，不透明）
    {4, {MAT_ASPHALT,  1.7f, 0.5f, 0.0f, 0.2f}},       // 沥青（高吸收，低反射）
    {5, {MAT_GRASS,    1.3f, 0.2f, 0.0f, 0.05f}},      // 草地（低反射，不透明）
    {6, {MAT_LEAF,     1.4f, 0.1f, 0.4f, 0.3f}},        // 树叶（半透明，低反射）
    {7, {MAT_PLASTIC, 1.5f, 0.15f, 0.7f, 0.05f}},   // 塑料（以透明塑料为例：中等折射率，中等反射/透光，低吸收）
    {8, {MAT_WATER, 1.33f, 0.02f, 0.9f, 0.02f}},
    {9, {MAT_SOIL,      3.80f,   0.30f, 0.05f, 0.65f}},
};

inline std::vector<Tri> generate_realistic_residential_scene1_with_material() {
    std::vector<Tri> tris;
    std::default_random_engine rng(12345);
    std::uniform_real_distribution<float> pos_jitter(-5.0f, 5.0f);

    // 辅助函数：生成住宅楼（朝向正左面）
    auto add_residential_building = [&](float x, float y) {
        const float length = 15.0f;
        const float width = 8.0f;
        const float height = 12.0f;
        // 主体建筑 material_id = 1
        auto main = generate_box_realistic_material(x, y, 0, x + length, y + width, height, 4, 2, 3, 1);
        tris.insert(tris.end(), main.begin(), main.end());

        // 门 material_id = 3
        const float door_w = 1.2f, door_h = 2.2f;
        for (int i = 0; i < 2; ++i) {
            const float door_x = x + 3.0f + i * 9.0f;
            tris.emplace_back(Vec3(door_x, y, 0), Vec3(door_x + door_w, y, 0), Vec3(door_x, y, door_h), 3);
            tris.emplace_back(Vec3(door_x + door_w, y, 0), Vec3(door_x + door_w, y, door_h), Vec3(door_x, y, door_h), 3);
            tris.emplace_back(Vec3(door_x, y + width, 0), Vec3(door_x + door_w, y + width, 0), Vec3(door_x, y + width, door_h), 3);
            tris.emplace_back(Vec3(door_x + door_w, y + width, 0), Vec3(door_x + door_w, y + width, door_h), Vec3(door_x, y + width, door_h), 3);
        }

        // 窗户 material_id = 2
        const float win_w = 1.5f, win_h = 1.2f, gap = 0.8f;
        const int win_per_side = 6;
        const float win_start = x + gap;
        const float win_step = (length - 2 * gap) / (win_per_side - 1);
        for (int i = 0; i < win_per_side; ++i) {
            const float wx = win_start + i * win_step;
            for (int z = 1; z <= 2; ++z) {
                const float wz = 1.5f + z * 3.0f;
                tris.emplace_back(Vec3(wx, y, wz), Vec3(wx + win_w, y, wz), Vec3(wx, y, wz + win_h), 2);
                tris.emplace_back(Vec3(wx + win_w, y, wz), Vec3(wx + win_w, y, wz + win_h), Vec3(wx, y, wz + win_h), 2);
                tris.emplace_back(Vec3(wx, y + width, wz), Vec3(wx + win_w, y + width, wz), Vec3(wx, y + width, wz + win_h), 2);
                tris.emplace_back(Vec3(wx + win_w, y + width, wz), Vec3(wx + win_w, y + width, wz + win_h), Vec3(wx, y + width, wz + win_h), 2);
            }
        }

        // 平顶女儿墙 material_id = 1
        auto roof = generate_box_realistic_material(x - 0.5f, y - 0.5f, height, x + length + 0.5f, y + width + 0.5f, height + 1.0f, 4, 2, 1);
        for (auto& t : roof) t.material_id = 1;
        tris.insert(tris.end(), roof.begin(), roof.end());
    };

    // 辅助函数：生成社区设施
    auto add_community_facility = [&](const Vec3& center) {
        // 主体 L 型结构 material_id = 1
        const float main_w = 12.0f, main_d = 8.0f, main_h = 6.0f;
        auto main = generate_box_realistic_material(center[0] - main_w / 2, center[1] - main_d / 2, 0,
            center[0] + main_w / 2, center[1] + main_d / 2, main_h,
            3, 2, 2,1);
        tris.insert(tris.end(), main.begin(), main.end());

        // 翼楼 material_id = 1
        const float wing_w = 8.0f, wing_d = 6.0f;
        auto wing = generate_box_realistic_material(center[0] - main_w / 2, center[1] + main_d / 2, 0,
            center[0] - main_w / 2 + wing_w, center[1] + main_d / 2 + wing_d, main_h,
            2, 2, 2,1);
        tris.insert(tris.end(), wing.begin(), wing.end());

        // 广场 material_id = 5 (地面/绿地)
        auto plaza = generate_box_realistic_material(center[0] - main_w, center[1] - main_d * 1.5f, -0.1f,
            center[0] + main_w, center[1], 0.0f,
            6, 3, 1);
        for (auto& t : plaza) t.material_id = 5;
        tris.insert(tris.end(), plaza.begin(), plaza.end());

        // 周边树木
        for (int i = 0; i < 5; ++i) {
            const float x = center[0] + pos_jitter(rng);
            const float y = center[1] + main_d / 2 + 1.0f + i * 2.0f;
            // 树干 material_id = 3
            auto trunk = generate_box_realistic_material(x - 0.3f, y - 0.3f, 0, x + 0.3f, y + 0.3f, 3.0f, 1, 1, 2);
            for (auto& t : trunk) t.material_id = 3;
            tris.insert(tris.end(), trunk.begin(), trunk.end());

            // 树冠 material_id = 6
            const Vec3 top(x, y, 5.0f);
            for (int s = 0; s < 6; ++s) {
                const float theta0 = 2 * M_PI * s / 6;
                const float theta1 = 2 * M_PI * (s + 1) / 6;
                const Vec3 v0(x + 0.8f * cos(theta0), y + 0.8f * sin(theta0), 3.0f);
                const Vec3 v1(x + 0.8f * cos(theta1), y + 0.8f * sin(theta1), 3.0f);
                tris.emplace_back(v0, v1, top, 6);
            }
        }
    };

    const float min_x = 10.0f, max_x = 120.0f;
    const float min_y = 10.0f, max_y = 80.0f;
    add_community_facility(Vec3(20.0f, 40.0f, 0.0f));

    const float building_spacing = 20.0f;
    const float row_offset = 15.0f;
    for (float x = 40.0f; x <= 110.0f; x += building_spacing) add_residential_building(x, 20.0f);
    for (float x = 40.0f + row_offset; x <= 110.0f; x += building_spacing) add_residential_building(x, 45.0f);
    for (float x = 40.0f; x <= 110.0f; x += building_spacing) add_residential_building(x, 70.0f);

    const std::vector<Vec3> pocket_parks = { Vec3(60.0f, 30.0f, 0.0f), Vec3(90.0f, 55.0f, 0.0f), Vec3(50.0f, 65.0f, 0.0f) };
    for (const auto& park : pocket_parks) {
        // 绿地 material_id = 5
        auto green = generate_box_realistic_material(park[0] - 8.0f, park[1] - 8.0f, -0.05f,
            park[0] + 8.0f, park[1] + 8.0f, 0.0f,
            4, 4, 1);
        for (auto& t : green) t.material_id = 5;
        tris.insert(tris.end(), green.begin(), green.end());

        for (int i = 0; i < 3; ++i) {
            const float x = park[0] + pos_jitter(rng);
            const float y = park[1] + pos_jitter(rng);
            auto trunk = generate_box_realistic_material(x - 0.2f, y - 0.2f, 0, x + 0.2f, y + 0.2f, 2.5f, 1, 1, 2);
            for (auto& t : trunk) t.material_id = 6;
            tris.insert(tris.end(), trunk.begin(), trunk.end());

            const Vec3 top(x, y, 4.5f);
            for (int s = 0; s < 6; ++s) {
                const float theta0 = 2 * M_PI * s / 6;
                const float theta1 = 2 * M_PI * (s + 1) / 6;
                const Vec3 v0(x + 0.6f * cos(theta0), y + 0.6f * sin(theta0), 2.5f);
                const Vec3 v1(x + 0.6f * cos(theta1), y + 0.6f * sin(theta1), 2.5f);
                tris.emplace_back(v0, v1, top, 7);
            }
        }
    }

    // 道路 material_id = 4
    const float main_road_width = 6.0f;
    const float sub_road_width = 4.0f;
    auto main_road = generate_box_realistic_material(min_x, 30.0f - main_road_width / 2, 0.01f,
        max_x, 30.0f + main_road_width / 2, 0.05f,
        20, 2, 1);
    for (auto& t : main_road) t.material_id = 4;
    tris.insert(tris.end(), main_road.begin(), main_road.end());

    for (const float x : {25.0f, 50.0f, 75.0f, 100.0f}) {
        auto sub_road = generate_box_realistic_material(x - sub_road_width / 2, min_y, 0.01f,
            x + sub_road_width / 2, max_y, 0.05f,
            2, 10, 1);
        for (auto& t : sub_road) t.material_id = 4;
        tris.insert(tris.end(), sub_road.begin(), sub_road.end());
    }

    // 道路铺砖/地面 material_id = 1
    const int tiles = 30;
    const float tile_size_x = (max_x - min_x) / tiles;
    const float tile_size_y = (max_y - min_y) / tiles;
    for (int i = 0; i < tiles; ++i) {
        for (int j = 0; j < tiles; ++j) {
            const float x = min_x + i * tile_size_x;
            const float y = min_y + j * tile_size_y;
            std::vector<Tri> plane;
            add_grid_plane_mat(plane, { x, y, 0 }, { tile_size_x, 0, 0 }, { 0, tile_size_y, 0 }, 1, 1, 1);
            for (auto& t : plane) t.material_id = 1;
            tris.insert(tris.end(), plane.begin(), plane.end());
        }
    }
    std::cout << "[Info] Total triangles (with material): " << tris.size() << std::endl;
    return tris;
}

inline std::vector<Tri> generate_box_class(float x_min, float y_min, float z_min,
    float x_max, float y_max, float z_max,
    int segs_x = 1, int segs_y = 1, int segs_z = 1, int material_id = 0)
{
    std::vector<Tri> tris;
    // 计算尺寸
    float len_x = x_max - x_min;
    float len_y = y_max - y_min;
    float len_z = z_max - z_min;
    // 1. +Z (顶面, 法线 0,0,1)
    add_grid_plane_mat(tris, { x_min, y_min, z_max }, { len_x, 0, 0 }, { 0, len_y, 0 }, segs_x, segs_y, material_id);
    // 2. -Z (底面, 法线 0,0,-1)
    add_grid_plane_mat(tris, { x_min, y_min, z_min }, { 0, len_y, 0 }, { len_x, 0, 0 }, segs_y, segs_x, material_id);
    // 3. +Y (前, 法线 0,1,0)
    add_grid_plane_mat(tris, { x_min, y_max, z_min }, { len_x, 0, 0 }, { 0, 0, len_z }, segs_x, segs_z, material_id);
    // 4. -Y (后, 法线 0,-1,0)
    add_grid_plane_mat(tris, { x_min, y_min, z_min }, { 0, 0, len_z }, { len_x, 0, 0 }, segs_z, segs_x, material_id);
    // 5. +X (右, 法线 1,0,0)
    add_grid_plane_mat(tris, { x_max, y_min, z_min }, { 0, len_y, 0 }, { 0, 0, len_z }, segs_y, segs_z, material_id);
    // 6. -X (左, 法线 -1,0,0)
    add_grid_plane(tris, { x_min, y_min, z_min }, { 0, 0, len_z }, { 0, len_y, 0 }, segs_z, segs_y);
    return tris;
}

inline std::vector<Tri> generate_classroom_scene_material() {
    std::vector<Tri> tris;
    tris.reserve(9000);
    // 房间参数
    const float room_width = 12.0f;
    const float room_length = 16.0f;
    const float room_height = 3.5f;
    // -------------------------- 1. 地面（混凝土） --------------------------
    add_grid_plane_mat(tris, { 0,0,0 }, { room_width,0,0 }, { 0,room_length,0 }, 24, 36, 1);
    // -------------------------- 2. 墙壁 + 天花板（混凝土） --------------------------
    int wall_segs_l = 3;
    int wall_segs_w = 12;
    int wall_segs_h = 4;
    // 左墙
    auto left_wall = generate_box_class(0, 0, 0, 0, room_length, room_height, 1, wall_segs_l, wall_segs_h, 1);
    tris.insert(tris.end(), left_wall.begin(), left_wall.end());

    // 右墙
    auto right_wall = generate_box_class(room_width, 0, 0, room_width, room_length, room_height, 1, wall_segs_l, wall_segs_h, 1);
    tris.insert(tris.end(), right_wall.begin(), right_wall.end());

    // 后墙
    auto back_wall = generate_box_class(0, 0, 0, room_width, 0, room_height, wall_segs_w, 1, wall_segs_h, 1);
    tris.insert(tris.end(), back_wall.begin(), back_wall.end());
    // 前墙
    auto front_wall = generate_box_class(0, room_length, 0, room_width, room_length, room_height, wall_segs_w, 1, wall_segs_h, 1);
    tris.insert(tris.end(), front_wall.begin(), front_wall.end());
    // 天花板
    add_grid_plane_mat(tris, { 0,0,room_height }, { room_width,0,0 }, { 0,room_length,0 }, 24, 36, 1);
    // -------------------------- 3. 学生桌椅（木材） --------------------------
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
    float total_desk_w = (cols - 1) * col_spacing + desk_top_w;
    float total_desk_l = (rows - 1) * row_spacing + desk_top_l + chair_l;
    float first_col_x = (room_width - total_desk_w) / 2.0f;
    float first_row_y = (room_length - total_desk_l) / 2.0f + chair_l;
    for (int r = 0; r < rows; ++r) {
        float row_y = first_row_y + r * row_spacing;
        for (int c = 0; c < cols; ++c) {
            float col_x = first_col_x + c * col_spacing;
            // 1. 桌面（木材）
            auto desk_top = generate_box_class(col_x, row_y, leg_h,
                col_x + desk_top_w, row_y + desk_top_l, leg_h + desk_top_thick,
                1, 1, 1, 3);
            tris.insert(tris.end(), desk_top.begin(), desk_top.end());
            // 2. 四条桌腿（木材）
            auto leg1 = generate_box_class(col_x, row_y, 0,
                col_x + leg_w, row_y + leg_l, leg_h,
                1, 1, 1, 3);
            tris.insert(tris.end(), leg1.begin(), leg1.end());

            auto leg2 = generate_box_class(col_x + desk_top_w - leg_w, row_y, 0,
                col_x + desk_top_w, row_y + leg_l, leg_h,
                1, 1, 1, 3);
            tris.insert(tris.end(), leg2.begin(), leg2.end());

            auto leg3 = generate_box_class(col_x, row_y + desk_top_l - leg_l, 0,
                col_x + leg_w, row_y + desk_top_l, leg_h,
                1, 1, 1, 3);
            tris.insert(tris.end(), leg3.begin(), leg3.end());

            auto leg4 = generate_box_class(col_x + desk_top_w - leg_w, row_y + desk_top_l - leg_l, 0,
                col_x + desk_top_w, row_y + desk_top_l, leg_h,
                1, 1, 1, 3);
            tris.insert(tris.end(), leg4.begin(), leg4.end());

            // 3. 椅子（木材）
            auto chair = generate_box_class(
                col_x + (desk_top_w - 0.4f) / 2.0f,
                row_y - chair_l, 0,
                col_x + (desk_top_w - 0.4f) / 2.0f + 0.4f,
                row_y, 0.7f,
                1, 1, 1, 3);
            tris.insert(tris.end(), chair.begin(), chair.end());
        }
    }

    // -------------------------- 4. 讲台（木材） --------------------------
    auto podium_main = generate_box_class(5.0f, 16.5f, 0, 7.0f, 17.7f, 1.0f, 2, 2, 1, 3);
    tris.insert(tris.end(), podium_main.begin(), podium_main.end());
    // -------------------------- 5. 黑板（木质框） --------------------------
    auto blackboard = generate_box_class(1.0f, 17.9f, 0.8f,
        11.0f, 18.0f, 3.2f,
        10, 1, 3, 3);  // 作为木材
    tris.insert(tris.end(), blackboard.begin(), blackboard.end());

    // 音响（木材/塑料 → 用木材）
    auto speaker = generate_box_class(11.0f, 17.8f, 2.8f,
        11.8f, 18.0f, 3.2f,
        1, 1, 1, 7);
    tris.insert(tris.end(), speaker.begin(), speaker.end());

    // -------------------------- 6. 窗户（玻璃） --------------------------
    const float win_w_thick = 0.1f;
    const float win_d_len = 1.4f;
    const float win_h = 0.6f;
    for (int row = 0; row < 2; ++row) {
        float win_z0 = 0.9f + row * 0.9f;
        for (int col = 0; col < 3; ++col) {
            float win_y0 = 2.0f + col * 4.5f;
            auto window = generate_box_class(
                0.0f, win_y0, win_z0,
                win_w_thick, win_y0 + win_d_len, win_z0 + win_h,
                1, 1, 1, 2);
            tris.insert(tris.end(), window.begin(), window.end());
        }
    }

    // -------------------------- 7. 门（木材） --------------------------
    auto back_door = generate_box_class(0.0f, 0.0f, 0.0f,
        0.9f, 0.05f, 2.1f,
        1, 1, 1, 3);
    tris.insert(tris.end(), back_door.begin(), back_door.end());

    auto front_door = generate_box_class(11.9f, 15.8f, 0.0f,
        11.95f, 17.4f, 2.1f,
        1, 1, 1, 3);
    tris.insert(tris.end(), front_door.begin(), front_door.end());
    std::cout << "教室场景生成完成，三角面总数: "
        << tris.size() << std::endl;
    return tris;
}


inline std::vector<Tri> generate_disc_mat(
    float cx, float cy, float cz,
    float r, int segments,
    int material_id)
{
    std::vector<Tri> tris;
    Vec3 center(cx, cy, cz);
    for (int i = 0; i < segments; ++i) {
        float a1 = 2.0f * (float)M_PI * i / segments;
        float a2 = 2.0f * (float)M_PI * (i + 1) / segments;
        tris.emplace_back(center,
            Vec3(cx + r * cos(a1), cy + r * sin(a1), cz),
            Vec3(cx + r * cos(a2), cy + r * sin(a2), cz),
            material_id);
    }
    return tris;
}
inline std::vector<Tri> generate_cylinder_mat(
    float cx, float cy, float cz,
    float r, float h, int segments,
    int material_id)
{
    std::vector<Tri> tris;
    float hh = h / 2.0f;
    // 上下底面
    auto top = generate_disc_mat(cx, cy, cz + hh, r, segments, material_id);
    auto bottom = generate_disc_mat(cx, cy, cz - hh, r, segments, material_id);
    tris.insert(tris.end(), top.begin(), top.end());
    tris.insert(tris.end(), bottom.begin(), bottom.end());
    // 侧壁
    for (int i = 0; i < segments; ++i) {
        float a1 = 2.0f * (float)M_PI * i / segments;
        float a2 = 2.0f * (float)M_PI * (i + 1) / segments;
        Vec3 p1(cx + r * cos(a1), cy + r * sin(a1), cz - hh);
        Vec3 p2(cx + r * cos(a2), cy + r * sin(a2), cz - hh);
        Vec3 p3(cx + r * cos(a1), cy + r * sin(a1), cz + hh);
        Vec3 p4(cx + r * cos(a2), cy + r * sin(a2), cz + hh);
        tris.emplace_back(p1, p2, p4, material_id);
        tris.emplace_back(p1, p4, p3, material_id);
    }
    return tris;
}
inline std::vector<Tri> generate_sphere_mat(
    float cx, float cy, float cz,
    float r, int segments,
    int material_id)
{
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
                Vec3(cx + r * sin(t2) * cos(p2), cy + r * sin(t2) * sin(p2), cz + r * cos(t2)),
                material_id
            );
            tris.emplace_back(
                Vec3(cx + r * sin(t1) * cos(p1), cy + r * sin(t1) * sin(p1), cz + r * cos(t1)),
                Vec3(cx + r * sin(t2) * cos(p2), cy + r * sin(t2) * sin(p2), cz + r * cos(t2)),
                Vec3(cx + r * sin(t1) * cos(p2), cy + r * sin(t1) * sin(p2), cz + r * cos(t1)),
                material_id
            );
        }
    }
    return tris;
}
inline std::vector<Tri> generate_complete_school_scene_mat() {
    std::vector<Tri> tris;
    const float SCENE_SIZE = 200.0f;  // 场景尺寸
    const float ROAD_WIDTH = 6.0f;    // 道路宽度
    std::default_random_engine rng(456);  // 固定随机种子，保证布局一致
    std::uniform_real_distribution<float> rand_pos(0.0f, SCENE_SIZE);
    std::uniform_real_distribution<float> rand_offset(-2.0f, 2.0f);  // 建筑位置随机偏移
    // -------------------------- 1. 基础地形 --------------------------
    // 地面（混凝土 / ground）
    auto ground = generate_box_realistic_material(0, 0, 0, SCENE_SIZE, SCENE_SIZE, 0.01f, 1, 1, 1, 1);
    tris.insert(tris.end(), ground.begin(), ground.end());

    // 十字主干道（沥青 / road）
    auto road_v = generate_box_realistic_material(
        SCENE_SIZE / 2 - ROAD_WIDTH / 2, 0, 0.02f,
        SCENE_SIZE / 2 + ROAD_WIDTH / 2, SCENE_SIZE, 0.01f,
        1, 1, 1, 4);
    auto road_h = generate_box_realistic_material(
        0, SCENE_SIZE / 2 - ROAD_WIDTH / 2, 0.02f,
        SCENE_SIZE, SCENE_SIZE / 2 + ROAD_WIDTH / 2, 0.01f,
        1, 1, 1, 4);
    tris.insert(tris.end(), road_v.begin(), road_v.end());
    tris.insert(tris.end(), road_h.begin(), road_h.end());

    // -------------------------- 2. 核心区域建筑 --------------------------
    // 中央广场（位于场景中心） -> use PLAZA / ground material
    const float PLAZA_RADIUS = 15.0f;
    auto plaza = generate_disc_mat(SCENE_SIZE / 2, SCENE_SIZE / 2, 0.05f, PLAZA_RADIUS, 32, 1);
    tris.insert(tris.end(), plaza.begin(), plaza.end());

    // 图书馆（广场中心） body + roof (building material)
    const float LIB_W = 30.0f, LIB_D = 25.0f, LIB_H = 25.0f;
    auto lib_body = generate_box_realistic_material(
        SCENE_SIZE / 2 - LIB_W / 2, SCENE_SIZE / 2 - LIB_D / 2, 0,
        SCENE_SIZE / 2 + LIB_W / 2, SCENE_SIZE / 2 + LIB_D / 2, LIB_H,
        2, 2, 2, 1);
    auto lib_roof = generate_box_realistic_material(
        SCENE_SIZE / 2 - LIB_W / 2 * 1.05f, SCENE_SIZE / 2 - LIB_D / 2 * 1.05f, LIB_H,
        SCENE_SIZE / 2 + LIB_W / 2 * 1.05f, SCENE_SIZE / 2 + LIB_D / 2 * 1.05f, LIB_H + 2.0f,
        1, 1, 1, 1);
    tris.insert(tris.end(), lib_body.begin(), lib_body.end());
    tris.insert(tris.end(), lib_roof.begin(), lib_roof.end());

    // -------------------------- 3. 教学区建筑 --------------------------
    const int TEACH_COUNT = 3;  // 3栋教学楼
    const float TEACH_W = 15.0f, TEACH_D = 10.0f, TEACH_H = 15.0f;
    const float TEACH_BASE_X = (SCENE_SIZE / 2 - PLAZA_RADIUS * 2) - TEACH_W;  // 广场左侧偏移
    for (int i = 0; i < TEACH_COUNT; ++i) {
        float x = TEACH_BASE_X + rand_offset(rng);
        float y = 30.0f + i * 25.0f + rand_offset(rng);  // Y方向间隔排列
        auto teach = generate_box_realistic_material(x, y, 0, x + TEACH_W, y + TEACH_D, TEACH_H, 2, 2, 2, 1);
        tris.insert(tris.end(), teach.begin(), teach.end());
    }

    // -------------------------- 4. 生活区建筑 --------------------------
    const int DORM_ROWS = 2, DORM_COLS = 2;  // 2x2布局
    const float DORM_W = 20.0f, DORM_D = 12.0f, DORM_H = 12.0f;
    const float DORM_BASE_X = TEACH_BASE_X;
    const float DORM_BASE_Y = SCENE_SIZE / 2 + PLAZA_RADIUS + 10.0f;
    for (int i = 0; i < DORM_ROWS; ++i) {
        for (int j = 0; j < DORM_COLS; ++j) {
            float x = DORM_BASE_X + i * (DORM_W + 5.0f) + rand_offset(rng);
            float y = DORM_BASE_Y + j * (DORM_D + 5.0f) + rand_offset(rng);
            auto dorm = generate_box_realistic_material(x, y, 0, x + DORM_W, y + DORM_D, DORM_H, 2, 2, 2, 1);
            tris.insert(tris.end(), dorm.begin(), dorm.end());
        }
    }

    // -------------------------- 5. 运动区建筑 --------------------------
    const float STADIUM_W = 60.0f, STADIUM_D = 60.0f;
    const float FIELD_W = 40.0f, FIELD_D = 30.0f;
    const float STADIUM_X = SCENE_SIZE * 0.75f, STADIUM_Y = SCENE_SIZE * 0.75f;
    auto stadium_track = generate_box_realistic_material(
        STADIUM_X - STADIUM_W / 2, STADIUM_Y - STADIUM_D / 2, 0.03f,
        STADIUM_X + STADIUM_W / 2, STADIUM_Y + STADIUM_D / 2, 0.01f,
        1, 1, 1, 4);
    auto stadium_field = generate_box_realistic_material(
        STADIUM_X - FIELD_W / 2, STADIUM_Y - FIELD_D / 2, 0.04f,
        STADIUM_X + FIELD_W / 2, STADIUM_Y + FIELD_D / 2, 0.01f,
        1, 1, 1, 5);
    tris.insert(tris.end(), stadium_track.begin(), stadium_track.end());
    tris.insert(tris.end(), stadium_field.begin(), stadium_field.end());

    // -------------------------- 6. 自然景观 --------------------------
    // 湖泊（矩形主体 + 两端半圆） -> water material
    const float LAKE_W = 15.0f, LAKE_L = 50.0f;
    const float LAKE_X = SCENE_SIZE * 0.9f, LAKE_Y = SCENE_SIZE * 0.25f;
    auto lake_body = generate_box_realistic_material(
        LAKE_X - LAKE_W / 2, LAKE_Y - LAKE_L / 2, 0.02f,
        LAKE_X + LAKE_W / 2, LAKE_Y + LAKE_L / 2, 0.01f,
        1, 1, 1, 8);
    auto lake_top = generate_disc_mat(LAKE_X, LAKE_Y + LAKE_L / 2, 0.02f, LAKE_W / 2, 24, 8);
    auto lake_bottom = generate_disc_mat(LAKE_X, LAKE_Y - LAKE_L / 2, 0.02f, LAKE_W / 2, 24, 8);
    tris.insert(tris.end(), lake_body.begin(), lake_body.end());
    tris.insert(tris.end(), lake_top.begin(), lake_top.end());
    tris.insert(tris.end(), lake_bottom.begin(), lake_bottom.end());

    // Trees (trunk: wood, leaf: leaf)
    const int TREE_COUNT = 100;
    for (int i = 0; i < TREE_COUNT; ++i) {
        float x = rand_pos(rng), y = rand_pos(rng);
        // 避开操场与湖泊区域（与原逻辑相同）
        if (x > STADIUM_X - STADIUM_W / 2 && x < STADIUM_X + STADIUM_W / 2 &&
            y > STADIUM_Y - STADIUM_D / 2 && y < STADIUM_Y + STADIUM_D / 2) continue;
        if (x > LAKE_X - LAKE_W && x < LAKE_X + LAKE_W &&
            y > LAKE_Y - LAKE_L && y < LAKE_Y + LAKE_L) continue;

        auto trunk = generate_cylinder_mat(x, y, 2.0f, 0.3f, 4.0f, 12, 3);
        auto leaf = generate_sphere_mat(x, y, 6.0f, 2.0f, 16, 6);
        tris.insert(tris.end(), trunk.begin(), trunk.end());
        tris.insert(tris.end(), leaf.begin(), leaf.end());
    }

    return tris;
}

inline std::vector<Tri> generate_island_scene_dfs_optimized_material()
{
    std::vector<Tri> tris;
    std::default_random_engine rng(12345);
    const float S = 5.0f;
    const float horizontal_half = 40.0f * S;
    const float scene_size = 80.0f * S;
    const float vertical_scale = 35.0f;
    auto get_terrain_height = [vertical_scale](float x, float y) -> float {
        float h = 2.0f * (std::sin((x + y) / 10.0f) * 0.5f +
            std::cos((x - y) / 15.0f) * 0.5f);
        h = std::max(0.0f, h);
        return h * vertical_scale;
    };
    // 1. 地面（草地）
    {
        float zmin = -0.5f * vertical_scale;
        float zmax = 0.0f;
        auto ground = generate_box_realistic_material(
            -horizontal_half, -horizontal_half, zmin,
            horizontal_half, horizontal_half, zmax,
            1, 1, 1,5
        );
        tris.insert(tris.end(), ground.begin(), ground.end());
    }
    // 2. 山地网格（裸岩/泥土：用 WOOD 或 CONCRETE 都不合适 → 设 GRASS）
    {
        const int grid_size = 200;
        const float cell_size = scene_size / grid_size;
        const float x_start = -horizontal_half;
        const float y_start = -horizontal_half;
        std::vector<std::vector<float>> height(grid_size + 1,
            std::vector<float>(grid_size + 1));
        for (int i = 0; i <= grid_size; ++i) {
            for (int j = 0; j <= grid_size; ++j) {
                float x = x_start + j * cell_size;
                float y = y_start + i * cell_size;
                height[i][j] = get_terrain_height(x, y);
            }
        }
        for (int i = 0; i < grid_size; ++i) {
            for (int j = 0; j < grid_size; ++j) {
                Vec3 v1(x_start + j * cell_size,
                    y_start + i * cell_size,
                    height[i][j]);
                Vec3 v2(x_start + (j + 1) * cell_size,
                    y_start + i * cell_size,
                    height[i][j + 1]);
                Vec3 v3(x_start + j * cell_size,
                    y_start + (i + 1) * cell_size,
                    height[i + 1][j]);
                Vec3 v4(x_start + (j + 1) * cell_size,
                    y_start + (i + 1) * cell_size,
                    height[i + 1][j + 1]);
                tris.emplace_back(v1, v2, v3, 9);
                tris.emplace_back(v2, v4, v3, 9);
            }
        }
    }
    // 3. 河流（水）
    {
        const Vec3 start(-30.0f * S, 0.0f, 0.0f);
        const Vec3 end(30.0f * S, 0.0f, 0.0f);
        const float width = 3.0f * S;
        const int segments = 20 * (int)std::ceil(S);
        float dx = (end[0] - start[0]) / float(segments);
        for (int i = 0; i < segments; ++i) {
            float x1 = start[0] + i * dx;
            float x2 = start[0] + (i + 1) * dx;
            float y = 0.0f;
            float h = get_terrain_height((x1 + x2) * 0.5f, y);
            float z = std::max(0.0f, std::min(h - 0.1f * vertical_scale,
                0.1f * vertical_scale));
            auto river_seg = generate_box_realistic_material(
                (x1 + x2) * 0.5f - width / 2, y - width / 2, z,
                (x1 + x2) * 0.5f + width / 2, y + width / 2, z + 0.1f * vertical_scale,
                1, 1, 1,8);
            tris.insert(tris.end(), river_seg.begin(), river_seg.end());
        }
    }
    // 4. 基站 + 信号塔（塑料/金属）
    Vec3 tower_pos(10.0f * S, 10.0f * S, 0.0f);
    tower_pos[2] = get_terrain_height(tower_pos[0], tower_pos[1]);
    {
        float base_z = tower_pos[2] + 0.5f * vertical_scale;
        auto station = generate_box_realistic_material(
            tower_pos[0] - 2.0f * S, tower_pos[1] - 1.5f * S, base_z,
            tower_pos[0] + 2.0f * S, tower_pos[1] + 1.5f * S, base_z + 2.5f * vertical_scale,
            1, 1, 1,1);
        tris.insert(tris.end(), station.begin(), station.end());
        auto tower = generate_box_realistic_material(
            tower_pos[0] - 0.4f * S, tower_pos[1] - 0.4f * S, base_z + 2.5f * vertical_scale,
            tower_pos[0] + 0.4f * S, tower_pos[1] + 0.4f * S, base_z + 2.5f * vertical_scale + 6.0f * vertical_scale,
            1, 1, 1,7 );
        tris.insert(tris.end(), tower.begin(), tower.end());
    }
    // 5. 山下房屋（混凝土）
    {
        Vec3 hpos(-10.0f * S, -10.0f * S, 0.0f);
        float z = get_terrain_height(hpos[0], hpos[1]) + 0.5f * vertical_scale;
        auto house = generate_box_realistic_material(
            hpos[0] - 2.5f * S, hpos[1] - 2.0f * S, z,
            hpos[0] + 2.5f * S, hpos[1] + 2.0f * S, z + 3.0f * vertical_scale,
            1, 1, 1,1);
        tris.insert(tris.end(), house.begin(), house.end());
    }
    std::cout << "[DFS Optim Material] Triangles = " << tris.size() << std::endl;
    return tris;
}
