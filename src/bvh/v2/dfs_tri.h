#pragma once

#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <stack>
#include <functional>
#include <utility>
#include <map>
#include "bvh/v2/vec.h"
#include "bvh/v2/tri.h"

using Scalar = float;
using Vec3 = bvh::v2::Vec<Scalar, 3>;
using Tri = bvh::v2::Tri<Scalar, 3>;

// =================== Vec3 工具 ===================

// Vec3 比较
inline bool operator==(const Vec3& a, const Vec3& b) {
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}

inline bool operator<(const Vec3& a, const Vec3& b) {
    if (a[0] != b[0]) return a[0] < b[0];
    if (a[1] != b[1]) return a[1] < b[1];
    return a[2] < b[2];
}

// =================== Edge 类型 ===================

struct Edge {
    Vec3 a, b;

    Edge(const Vec3& p1, const Vec3& p2) {
        if (p1 < p2) {
            a = p1;
            b = p2;
        }
        else {
            a = p2;
            b = p1;
        }
    }

    bool operator==(const Edge& other) const {
        return a == other.a && b == other.b;
    }
};

struct EdgeHash {
    std::size_t operator()(const Edge& e) const {
        std::hash<float> h;
        return h(e.a[0]) ^ (h(e.a[1]) << 1) ^ (h(e.a[2]) << 2)
            ^ (h(e.b[0]) << 3) ^ (h(e.b[1]) << 4) ^ (h(e.b[2]) << 5);
    }
};

// =================== DFS 排序主函数 ===================

inline std::vector<size_t> dfs_geometric_sort(const std::vector<Tri>& tris) {
    // Step 1: 构建边映射
    std::unordered_map<Edge, std::vector<size_t>, EdgeHash> edge_map;
    for (size_t i = 0; i < tris.size(); ++i) {
        const Tri& t = tris[i];
        edge_map[Edge(t.p0, t.p1)].push_back(i);
        edge_map[Edge(t.p1, t.p2)].push_back(i);
        edge_map[Edge(t.p2, t.p0)].push_back(i);
    }

    // Step 2: 构建邻接表
    std::unordered_map<size_t, std::vector<size_t>> adjacency;
    for (const auto& [edge, faces] : edge_map) {
        if (faces.size() == 2) {
            size_t a = faces[0], b = faces[1];
            adjacency[a].push_back(b);
            adjacency[b].push_back(a);
        }
    }

    // Step 3: DFS 遍历
    std::vector<size_t> sorted_indices;
    std::vector<bool> visited(tris.size(), false);

    for (size_t i = 0; i < tris.size(); ++i) {
        if (visited[i]) continue;

        std::stack<size_t> stk;
        stk.push(i);

        while (!stk.empty()) {
            size_t curr = stk.top(); stk.pop();
            if (visited[curr]) continue;
            visited[curr] = true;
            sorted_indices.push_back(curr);

            for (size_t nei : adjacency[curr]) {
                if (!visited[nei])
                    stk.push(nei);
            }
        }
    }

    return sorted_indices;
}

// =========== 局部 DFS 排序 ============
inline std::vector<size_t> local_dfs_sort(const std::vector<Tri>& tris, const std::vector<size_t>& indices) {
    std::unordered_map<Edge, std::vector<size_t>, EdgeHash> edge_map;
    for (size_t local_idx = 0; local_idx < indices.size(); ++local_idx) {
        const Tri& t = tris[indices[local_idx]];
        edge_map[Edge(t.p0, t.p1)].push_back(local_idx);
        edge_map[Edge(t.p1, t.p2)].push_back(local_idx);
        edge_map[Edge(t.p2, t.p0)].push_back(local_idx);
    }

    std::unordered_map<size_t, std::vector<size_t>> adjacency;
    for (const auto& [edge, face_ids] : edge_map) {
        if (face_ids.size() == 2) {
            size_t a = face_ids[0], b = face_ids[1];
            adjacency[a].push_back(b);
            adjacency[b].push_back(a);
        }
    }

    std::vector<bool> visited(indices.size(), false);
    std::vector<size_t> result;

    for (size_t i = 0; i < indices.size(); ++i) {
        if (visited[i]) continue;
        std::stack<size_t> stk;
        stk.push(i);
        while (!stk.empty()) {
            size_t curr = stk.top(); stk.pop();
            if (visited[curr]) continue;
            visited[curr] = true;
            result.push_back(indices[curr]);
            for (size_t nei : adjacency[curr]) {
                if (!visited[nei]) stk.push(nei);
            }
        }
    }
    return result;
}

inline std::vector<size_t> global_dfs_sort(const std::vector<Tri>& tris) {
    // Step 1: 建立全局边到三角面映射
    std::unordered_map<Edge, std::vector<size_t>, EdgeHash> edge_map;
    for (size_t i = 0; i < tris.size(); ++i) {
        const Tri& t = tris[i];
        edge_map[Edge(t.p0, t.p1)].push_back(i);
        edge_map[Edge(t.p1, t.p2)].push_back(i);
        edge_map[Edge(t.p2, t.p0)].push_back(i);
    }

    // Step 2: 构建邻接图（每个三角形为节点）
    std::unordered_map<size_t, std::vector<size_t>> adjacency;
    for (const auto& [edge, face_ids] : edge_map) {
        if (face_ids.size() == 2) {
            size_t a = face_ids[0], b = face_ids[1];
            adjacency[a].push_back(b);
            adjacency[b].push_back(a);
        }
    }

    // Step 3: DFS 遍历整张图，得到排序
    std::vector<bool> visited(tris.size(), false);
    std::vector<size_t> result;
    for (size_t i = 0; i < tris.size(); ++i) {
        if (visited[i]) continue;
        std::stack<size_t> stk;
        stk.push(i);
        while (!stk.empty()) {
            size_t curr = stk.top(); stk.pop();
            if (visited[curr]) continue;
            visited[curr] = true;
            result.push_back(curr);
            for (size_t nei : adjacency[curr]) {
                if (!visited[nei]) stk.push(nei);
            }
        }
    }

    return result;
}


inline std::vector<size_t> local_bfs_sort(const std::vector<Tri>& tris, const std::vector<size_t>& indices) {
    std::unordered_map<Edge, std::vector<size_t>, EdgeHash> edge_map;
    for (size_t local_idx = 0; local_idx < indices.size(); ++local_idx) {
        const Tri& t = tris[indices[local_idx]];
        edge_map[Edge(t.p0, t.p1)].push_back(local_idx);
        edge_map[Edge(t.p1, t.p2)].push_back(local_idx);
        edge_map[Edge(t.p2, t.p0)].push_back(local_idx);
    }

    std::unordered_map<size_t, std::vector<size_t>> adjacency;
    for (const auto& [edge, face_ids] : edge_map) {
        if (face_ids.size() == 2) {
            size_t a = face_ids[0], b = face_ids[1];
            adjacency[a].push_back(b);
            adjacency[b].push_back(a);
        }
    }

    std::vector<bool> visited(indices.size(), false);
    std::vector<size_t> result;

    for (size_t i = 0; i < indices.size(); ++i) {
        if (visited[i]) continue;

        std::queue<size_t> q;
        q.push(i);

        while (!q.empty()) {
            size_t curr = q.front(); q.pop();
            if (visited[curr]) continue;

            visited[curr] = true;
            result.push_back(indices[curr]);

            for (size_t nei : adjacency[curr]) {
                if (!visited[nei]) {
                    q.push(nei);
                }
            }
        }
    }

    return result;
}

inline std::vector<size_t> local_bfs_sort1(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const std::vector<size_t>& indices,
    int num_layers = 5
) {
    if (indices.empty()) return {};

    // 1. 计算当前 block 的几何中心
    BBox block_bbox;
    for (size_t idx : indices)
        block_bbox.extend(centers[idx]);
    Vec3 block_center = block_bbox.get_center();

    // 2. 计算每个三角面中心与 block_center 的距离
    std::vector<std::pair<float, size_t>> dist_pairs;
    dist_pairs.reserve(indices.size());
    for (size_t idx : indices) {
        float d = length(centers[idx] - block_center);
        dist_pairs.emplace_back(d, idx);
    }

    // 3. 按距离排序（从中心向外层层展开）
    std::sort(dist_pairs.begin(), dist_pairs.end(),
        [](auto& a, auto& b) { return a.first < b.first; });

    // 4. 按距离分层（BFS-like 层次展开）
    float max_dist = dist_pairs.back().first;
    float layer_step = max_dist / num_layers;

    std::vector<size_t> result;
    result.reserve(indices.size());
    for (int l = 0; l < num_layers; ++l) {
        float layer_min = l * layer_step;
        float layer_max = (l + 1) * layer_step;
        for (auto& [d, idx] : dist_pairs) {
            if (d >= layer_min && d < layer_max)
                result.push_back(idx);
        }
    }
    return result;
}






inline std::vector<size_t> local_dfs_with_centroid_proximity(
    const std::vector<Tri>& tris,
    const std::vector<size_t>& indices,
    float epsilon = 3.0f) // 可调节的距离阈值
{
    const float eps2 = epsilon * epsilon;
    const size_t N = indices.size();

    // 预计算每个三角形的重心
    std::vector<Vec3> centroids(N);
    for (size_t i = 0; i < N; ++i) {
        const Tri& tri = tris[indices[i]];
        centroids[i] = (tri.p0 + tri.p1 + tri.p2) / 3.0f;
    }

    // 构建邻接图（弱邻接：重心距离 < epsilon）
    std::vector<std::vector<size_t>> adjacency(N);
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = i + 1; j < N; ++j) {
            if (squared_norm(centroids[i] - centroids[j]) < eps2) {
                adjacency[i].push_back(j);
                adjacency[j].push_back(i);
            }

        }
    }

    // DFS 遍历邻接图
    std::vector<size_t> result;
    std::vector<bool> visited(N, false);
    for (size_t i = 0; i < N; ++i) {
        if (visited[i]) continue;
        std::stack<size_t> stk;
        stk.push(i);
        while (!stk.empty()) {
            size_t curr = stk.top(); stk.pop();
            if (visited[curr]) continue;
            visited[curr] = true;
            result.push_back(indices[curr]);
            for (size_t nei : adjacency[curr]) {
                if (!visited[nei]) stk.push(nei);
            }
        }
    }
    return result;
}

// =========== 主函数：Morton + 块内 DFS ============
inline std::vector<size_t> semantic_morton_dfs_sort(const std::vector<Tri>& tris, int block_res = 16) {
    // Compute global bounding box
    BBox bbox;
    for (const auto& tri : tris)
        bbox.extend(tri.p0), bbox.extend(tri.p1), bbox.extend(tri.p2);

    // Step 1: 聚类（块） -> morton_code -> face_ids
    std::map<uint32_t, std::vector<size_t>> morton_blocks;
    for (size_t i = 0; i < tris.size(); ++i) {
        Vec3 center = (tris[i].p0 + tris[i].p1 + tris[i].p2) / 3.0f;
        uint32_t code = compute_morton_code(center, bbox);
        //uint32_t reduced_code = code >> (30 - 18);  // 保留高 18 bits
        //morton_blocks[reduced_code].push_back(i);
        morton_blocks[code].push_back(i);
    }

    // Step 2: 每个 block 内部做 DFS 几何排序
    std::vector<size_t> final_sorted;
    for (auto& [code, face_ids] : morton_blocks) {
        /*auto sorted = local_bfs_sort(tris, face_ids);*/
        auto sorted = local_bfs_sort(tris, face_ids);
        final_sorted.insert(final_sorted.end(), sorted.begin(), sorted.end());
    }

    return final_sorted;
}

// 输入参数：
// - centers：每个三角形中心点
// - normals：每个三角形法向量
// - tx_pos：发射源位置
// - tx_dir（可选）：主传播方向（可选用于角度引导）
// 返回值：排序后的 triangle 索引

inline std::vector<size_t> tx_aware_morton_clustered_sort(
    const std::vector<Vec3>& centers,
    const std::vector<Vec3>& normals,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt,
    int num_clusters = 8 // 分几个方向段
) {
    assert(centers.size() == normals.size());
    size_t n = centers.size();
    std::vector<size_t> indices;

    // 每个 cluster 存储一个 bucket
    std::vector<std::vector<std::pair<uint64_t, size_t>>> clusters(num_clusters);

    for (size_t i = 0; i < n; ++i) {
        Vec3 to_center = centers[i] - tx_pos;
        float proj = tx_dir.has_value() ? dot(normalize(to_center), normalize(*tx_dir)) : 0.f;

        // 将角度投影值映射到 [0, num_clusters-1]
        int cluster_idx = static_cast<int>(std::clamp((proj * 0.5f + 0.5f) * num_clusters, 0.f, float(num_clusters - 1)));

        // Morton 编码（归一化 center）
        Vec3 normed = (centers[i] - tx_pos); // 可改为场景归一化
        Vec3 p = normed * 512.f; // 假设归一化场景边界在 [-1, 1]，放大精度
        uint64_t morton_code = morton3D(p[0], p[1], p[2]);

        clusters[cluster_idx].emplace_back(morton_code, i);
    }

    // 每个 cluster 内做 Morton 排序
    for (auto& cluster : clusters) {
        std::sort(cluster.begin(), cluster.end());
        for (const auto& [_, idx] : cluster) {
            indices.push_back(idx);
        }
    }

    return indices;
}


inline std::vector<size_t> tx_aware_morton_dfs_sort(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const std::vector<Vec3>& normals,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt,
    int num_clusters = 8
) {
    assert(centers.size() == normals.size());
    size_t n = centers.size();
    std::vector<size_t> final_sorted;

    // 每个 cluster 存储一个 bucket（face ids）
    std::vector<std::vector<size_t>> clusters(num_clusters);

    for (size_t i = 0; i < n; ++i) {
        Vec3 to_center = centers[i] - tx_pos;
        float proj = tx_dir.has_value() ? dot(normalize(to_center), normalize(*tx_dir)) : 0.f;
        int cluster_idx = static_cast<int>(std::clamp((proj * 0.5f + 0.5f) * num_clusters, 0.f, float(num_clusters - 1)));
        clusters[cluster_idx].push_back(i);
    }

    // 全局包围盒用于 Morton 编码归一化
    BBox global_bbox;
    for (const auto& c : centers) global_bbox.extend(c);

    for (auto& face_ids : clusters) {
        // Step 1: Morton 排序 face_ids
        std::vector<std::pair<uint32_t, size_t>> morton_sorted;
        for (size_t idx : face_ids) {
            uint32_t code = compute_morton_code(centers[idx], global_bbox);
            morton_sorted.emplace_back(code, idx);
        }
        std::sort(morton_sorted.begin(), morton_sorted.end());

        // Step 2: 提取排序后的 indices
        std::vector<size_t> ordered_face_ids;
        for (auto& [_, idx] : morton_sorted)
            ordered_face_ids.push_back(idx);

        // Step 3: 在 Morton 排序结果上做 DFS 几何排序
        auto sorted = local_bfs_sort(tris, ordered_face_ids);
        final_sorted.insert(final_sorted.end(), sorted.begin(), sorted.end());
    }

    return final_sorted;
}


inline std::vector<size_t> tx_weighted_morton_dfs_sort(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt,
    int window_size = 256 // 滑动窗口大小
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();
    // 1. 计算 Morton 编码
    BBox scene_bbox;
    for (const auto& c : centers)
        scene_bbox.extend(c);
    std::vector<std::pair<uint64_t, size_t>> morton_codes(n);
    for (size_t i = 0; i < n; ++i) {
        uint32_t code = compute_morton_code(centers[i], scene_bbox);
        morton_codes[i] = { code, i };
    }
    // 2. 方向权重打分
    std::vector<float> tx_scores(n, 0.f);
    if (tx_dir.has_value()) {
        for (size_t i = 0; i < n; ++i) {
            Vec3 to_center = centers[i] - tx_pos;
            float dot_val = dot(normalize(to_center), normalize(*tx_dir));
            tx_scores[i] = 1.f - dot_val; // 小角度优先
        }
    }
    // 3. Morton 编码排序
    std::sort(morton_codes.begin(), morton_codes.end());
    std::vector<size_t> final_sorted;
    for (size_t base = 0; base < n; base += window_size) {
        size_t end = std::min(base + window_size, n);
        std::vector<size_t> block_indices;
        for (size_t i = base; i < end; ++i)
            block_indices.push_back(morton_codes[i].second);
        auto dfs_sorted = local_bfs_sort(tris, block_indices);
        //std::vector<size_t> dfs_sorted = block_indices;
        if (tx_dir.has_value()) {
            std::stable_sort(dfs_sorted.begin(), dfs_sorted.end(),
                [&](size_t a, size_t b) {
                    return tx_scores[a] < tx_scores[b];
                });
        }
        final_sorted.insert(final_sorted.end(), dfs_sorted.begin(), dfs_sorted.end());
        //final_sorted.insert(final_sorted.end(), block_indices.begin(), block_indices.end());
    }
    return final_sorted;
}

//M+G
inline std::vector<size_t> tx_morton_dfs_sort(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt,
    int window_size = 256
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();
    // 1. 计算场景包围盒
    BBox scene_bbox;
    for (const auto& c : centers)
        scene_bbox.extend(c);
    // 2. 计算 Morton 编码
    std::vector<std::pair<uint64_t, size_t>> morton_codes(n);
    for (size_t i = 0; i < n; ++i) {
        uint32_t code = compute_morton_code(centers[i], scene_bbox);
        morton_codes[i] = { code, i };
    }
    // 3. 全局 Morton 排序
    std::sort(morton_codes.begin(), morton_codes.end());
    // 4. 提取排序索引
    std::vector<size_t> morton_sorted_indices;
    morton_sorted_indices.reserve(n);
    for (size_t i = 0; i < n; ++i)
        morton_sorted_indices.push_back(morton_codes[i].second);
    // 5. 全局 DFS 重排（无窗口、无 TX 权重）
    std::vector<size_t> final_sorted =
        local_bfs_sort(tris, morton_sorted_indices);
    return final_sorted;
}

//M+D  只在山地场景用了
inline std::vector<size_t> tx_morton_direction_sort(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();
    // 1. 计算 Morton 编码
    BBox scene_bbox;
    for (const auto& c : centers)
        scene_bbox.extend(c);
    std::vector<std::pair<uint64_t, size_t>> morton_codes(n);
    for (size_t i = 0; i < n; ++i) {
        uint32_t code = compute_morton_code(centers[i], scene_bbox);
        morton_codes[i] = { code, i };
    }
    // Morton 全局排序
    std::sort(morton_codes.begin(), morton_codes.end());
    // 通过 Morton 排序得到初步序列
    std::vector<size_t> sorted(n);
    for (size_t i = 0; i < n; ++i)
        sorted[i] = morton_codes[i].second;
    // -----------------------------
    // 2. 全局方向权重排序 (D)
    // -----------------------------
    if (tx_dir.has_value()) {
        Vec3 dir = normalize(*tx_dir);
        std::stable_sort(sorted.begin(), sorted.end(),
            [&](size_t a, size_t b) {
                Vec3 da = normalize(centers[a] - tx_pos);
                Vec3 db = normalize(centers[b] - tx_pos);
                float scoreA = 1.f - dot(da, dir);
                float scoreB = 1.f - dot(db, dir);
                return scoreA < scoreB;
            });
    }
    return sorted;
}

//M
inline std::vector<size_t> tx_morton_sort(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();
    // -----------------------------
    // 1. 计算 Morton 编码
    // -----------------------------
    BBox scene_bbox;
    for (const auto& c : centers)
        scene_bbox.extend(c);

    std::vector<std::pair<uint64_t, size_t>> morton_codes(n);
    for (size_t i = 0; i < n; ++i) {
        uint32_t code = compute_morton_code(centers[i], scene_bbox);
        morton_codes[i] = { code, i };
    }
    // Morton 全局排序
    std::sort(morton_codes.begin(), morton_codes.end());
    // 通过 Morton 排序得到初步序列
    std::vector<size_t> sorted(n);
    for (size_t i = 0; i < n; ++i)
        sorted[i] = morton_codes[i].second;
    return sorted;
}

//G
inline std::vector<size_t> tx_weighted_dfs_sort(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt,
    int window_size = 124 // 参数保留但不会用到
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();
    std::vector<size_t> all_indices(n);
    std::iota(all_indices.begin(), all_indices.end(), 0);
    auto dfs_sorted = local_bfs_sort(tris, all_indices);
    return dfs_sorted;
}


//D
inline std::vector<size_t> tx_direction_only_sort(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();

    // 方向权重打分
    std::vector<float> tx_scores(n, 0.f);
    if (tx_dir.has_value()) {
        for (size_t i = 0; i < n; ++i) {
            Vec3 to_center = centers[i] - tx_pos;
            float dot_val = dot(normalize(to_center), normalize(*tx_dir));
            tx_scores[i] = 1.f - dot_val; // 小角度优先
        }
    }
    // 根据方向权重排序
    std::vector<size_t> indices(n);
    std::iota(indices.begin(), indices.end(), 0);
    if (tx_dir.has_value()) {
        std::stable_sort(indices.begin(), indices.end(),
            [&](size_t a, size_t b) {
                return tx_scores[a] < tx_scores[b]; // 小角度优先
            });
    }
    return indices;
}

inline std::vector<size_t> tx_direction_only_sort_window(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt,
    int window_size = 256
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();
    // 1. 计算方向权重
    std::vector<float> tx_scores(n, 0.f);
    if (tx_dir.has_value()) {
        Vec3 dir_norm = normalize(*tx_dir);
        for (size_t i = 0; i < n; ++i) {
            Vec3 to_center = centers[i] - tx_pos;
            float dot_val = dot(normalize(to_center), dir_norm);
            tx_scores[i] = 1.f - dot_val; // 越小越优先
        }
    }

    // 2. 全局顺序（原顺序）
    std::vector<size_t> base_indices(n);
    std::iota(base_indices.begin(), base_indices.end(), 0);
    // 3. 滑动窗口局部排序
    std::vector<size_t> final_sorted;
    final_sorted.reserve(n);
    for (size_t start = 0; start < n; start += window_size) {
        size_t end = std::min(start + window_size, n);
        // 收集当前窗口的 index
        std::vector<size_t> block;
        block.reserve(end - start);
        for (size_t i = start; i < end; ++i)
            block.push_back(base_indices[i]);

        // 按方向权重排序（仅窗口内）
        if (tx_dir.has_value()) {
            std::stable_sort(block.begin(), block.end(),
                [&](size_t a, size_t b) {
                    return tx_scores[a] < tx_scores[b];
                });
        }
        final_sorted.insert(final_sorted.end(), block.begin(), block.end());
    }
    return final_sorted;
}



//G+D
inline std::vector<size_t> tx_weighted_dfs_sort_no_morton(
    const std::vector<Tri>& tris,
    const std::vector<Vec3>& centers,
    const Vec3& tx_pos,
    const std::optional<Vec3>& tx_dir = std::nullopt,
    int window_size = 124
) {
    assert(tris.size() == centers.size());
    size_t n = tris.size();
    // 1. 方向权重
    std::vector<float> tx_scores(n, 0.f);
    if (tx_dir.has_value()) {
        for (size_t i = 0; i < n; ++i) {
            Vec3 to_center = centers[i] - tx_pos;
            float dot_val = dot(normalize(to_center), normalize(*tx_dir));
            tx_scores[i] = 1.f - dot_val;     // 小角度优先
        }
    }
    std::vector<size_t> final_sorted;
    final_sorted.reserve(n);
    // 2. 按窗口处理（保持输入的几何局部性）
    for (size_t base = 0; base < n; base += window_size) {
        size_t end = std::min(base + window_size, n);
        std::vector<size_t> block_indices;
        block_indices.reserve(end - base);
        for (size_t i = base; i < end; ++i)
            block_indices.push_back(i);
        // 3. block 内局部 DFS 排序（几何访问序）
        auto dfs_sorted = local_bfs_sort(tris, block_indices);
        // 4. block 内按发射机方向微调
        if (tx_dir.has_value()) {
            std::stable_sort(dfs_sorted.begin(), dfs_sorted.end(),
                [&](size_t a, size_t b) {
                    return tx_scores[a] < tx_scores[b];
                });
        }
        final_sorted.insert(final_sorted.end(), dfs_sorted.begin(), dfs_sorted.end());
    }
    return final_sorted;
}


