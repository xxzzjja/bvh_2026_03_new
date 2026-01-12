#pragma once
//#ifndef BVH_V2_LBVH_BUILDER_H
//#define BVH_V2_LBVH_BUILDER_H
//
//#include "bvh/v2/bvh.h"
//#include "bvh/v2/vec.h"
//#include "bvh/v2/bbox.h"
//#include "bvh/v2/split_heuristic.h"
//#include <vector>
//#include <algorithm>
//#include <numeric>
//#include <cstdint>
//#include <cassert>
//
//namespace bvh::v2 {
//
//    /// 自底向上的LBVH构建器，基于Morton码排序
//    template <typename Node>
//    class LbvhBuilder {
//    protected:
//        using Scalar = typename Node::Scalar;
//        using Vec = bvh::v2::Vec<Scalar, Node::dimension>;
//        using BBox = bvh::v2::BBox<Scalar, Node::dimension>;
//        using Config = typename TopDownSahBuilder<Node>::Config;
//
//        std::span<const BBox> bboxes_;
//        std::span<const Vec> centers_;
//        const Config& config_;
//        std::vector<size_t> prim_ids_;
//        BBox scene_bbox_;
//
//    public:
//        /// 静态构建接口，与SAH-BVH保持一致
//        static Bvh<Node> build(
//            std::span<const BBox> bboxes,
//            std::span<const Vec> centers,
//            const Config& config = {}) {
//            return LbvhBuilder(bboxes, centers, config).build_impl();
//        }
//
//    private:
//        LbvhBuilder(
//            std::span<const BBox> bboxes,
//            std::span<const Vec> centers,
//            const Config& config)
//            : bboxes_(bboxes), centers_(centers), config_(config) {
//            assert(bboxes.size() == centers.size());
//            prim_ids_.resize(bboxes.size());
//            std::iota(prim_ids_.begin(), prim_ids_.end(), 0);
//            scene_bbox_ = compute_scene_bbox();
//        }
//
//        /// 计算场景全局包围盒
//        BBox compute_scene_bbox() const {
//            BBox bbox = BBox::make_empty();
//            for (const auto& b : bboxes_)
//                bbox.extend(b);
//            return bbox;
//        }
//
//        /// 计算Morton码（3D坐标→64位位交错编码）
//        uint64_t morton_code(size_t prim_id) const {
//            const Vec& c = centers_[prim_id];
//
//            // 计算包围盒尺寸（避免除以零）
//            Vec size = scene_bbox_.max - scene_bbox_.min;
//            for (size_t i = 0; i < Node::dimension; ++i) {
//                if (size[i] < 1e-6f)
//                    size[i] = 1e-6f;
//            }
//
//            // 归一化到[0,1)区间
//            Vec scaled;
//            for (size_t i = 0; i < Node::dimension; ++i) {
//                scaled[i] = (c[i] - scene_bbox_.min[i]) / size[i];
//                scaled[i] = std::clamp(scaled[i], Scalar(0.0), Scalar(1.0));
//            }
//
//            // 量化到20位整数
//            auto quantize = [](Scalar x) {
//                return static_cast<uint64_t>(x * (1ULL << 20) - 1e-6f);
//            };
//            uint64_t x = quantize(scaled[0]);
//            uint64_t y = quantize(scaled[1]);
//            uint64_t z = quantize(scaled[2]);
//
//            // 位交错（x0 y0 z0 x1 y1 z1...）
//            return interleave(x) | (interleave(y) << 1) | (interleave(z) << 2);
//        }
//
//        /// 位交错辅助函数（将20位整数展开为60位）
//        static uint64_t interleave(uint64_t x) {
//            x &= 0xFFFFF; // 保留20位
//            x = (x | x << 32) & 0x001F00000000FFFF;
//            x = (x | x << 16) & 0x001F0000FF0000FF;
//            x = (x | x << 8) & 0x100F00F00F00F00F;
//            x = (x | x << 4) & 0x10C30C30C30C30C3;
//            x = (x | x << 2) & 0x1249249249249249;
//            return x;
//        }
//
//        /// 内部构建实现
//        Bvh<Node> build_impl() {
//            Bvh<Node> bvh;
//            size_t n = bboxes_.size();
//            if (n == 0) return bvh;
//
//            // 1. 按Morton码排序图元
//            std::sort(prim_ids_.begin(), prim_ids_.end(),
//                [&](size_t a, size_t b) {
//                    return morton_code(a) < morton_code(b);
//                });
//
//            // 2. 初始化叶子节点
//            std::vector<Node> nodes;
//            nodes.reserve(2 * n); // 预留足够空间
//            for (size_t id : prim_ids_) {
//                Node leaf;
//                leaf.set_bbox(bboxes_[id]);
//                leaf.index = Node::Index::make_leaf(id, 1);
//                nodes.push_back(leaf);
//            }
//
//            // 3. 自底向上合并节点（保留所有节点，避免索引越界）
//            size_t current_level_start = 0;
//            size_t current_level_size = nodes.size();
//            while (current_level_size > 1) {
//                size_t next_level_start = nodes.size();
//                size_t next_level_size = (current_level_size + 1) / 2;
//
//                for (size_t i = 0; i < next_level_size; ++i) {
//                    // 计算当前层级的左右子节点索引（全局索引）
//                    size_t left = current_level_start + 2 * i;
//                    size_t right = current_level_start + 2 * i + 1;
//
//                    // 合并包围盒
//                    BBox merged_bbox = BBox::make_empty();
//                    merged_bbox.extend(nodes[left].get_bbox());
//                    if (right < current_level_start + current_level_size) {
//                        merged_bbox.extend(nodes[right].get_bbox());
//                    }
//
//                    // 创建父节点（只存储左子节点索引，右子节点通过左+1获取）
//                    Node parent;
//                    parent.set_bbox(merged_bbox);
//                    parent.index = Node::Index::make_inner(left);
//                    nodes.push_back(parent);
//                }
//
//                // 移动到下一层级
//                current_level_start = next_level_start;
//                current_level_size = next_level_size;
//            }
//
//            // 4. 赋值给BVH（根节点为最后一层级的第一个节点）
//            bvh.nodes = std::move(nodes);
//            bvh.prim_ids = std::move(prim_ids_);
//            return bvh;
//        }
//    };
//
//} // namespace bvh::v2
//
//#endif // BVH_V2_LBVH_BUILDER_H


#ifndef BVH_V2_LBVH_BUILDER_H
#define BVH_V2_LBVH_BUILDER_H

#include "bvh/v2/bvh.h"
#include "bvh/v2/vec.h"
#include "bvh/v2/bbox.h"
#include <vector>
#include <algorithm>
#include <numeric>
#include <cassert>
#include <functional>
#include <limits>
#include <cmath>
#include <iostream>
#include <sstream>

namespace bvh::v2 {

    template <typename Node>
    class LbvhBuilder {
    public:
        using Scalar = typename Node::Scalar;
        using Vec = bvh::v2::Vec<Scalar, Node::dimension>;
        using BBox = bvh::v2::BBox<Scalar, Node::dimension>;
        using Index = typename Node::Index;
        using Config = typename TopDownSahBuilder<Node>::Config;

    private:
        std::span<const BBox> bboxes_;
        std::span<const Vec> centers_;
        const Config& config_;
        std::vector<size_t> prim_ids_;
        BBox scene_bbox_;

    public:
        LbvhBuilder(std::span<const BBox> bboxes, std::span<const Vec> centers, const Config& config)
            : bboxes_(bboxes), centers_(centers), config_(config) {
            assert(bboxes.size() == centers.size());
            prim_ids_.resize(bboxes.size());
            std::iota(prim_ids_.begin(), prim_ids_.end(), 0);
            scene_bbox_ = compute_scene_bbox();
        }

        static Bvh<Node> build(std::span<const BBox> bboxes,
            std::span<const Vec> centers,
            const Config& config = {}) {
            return LbvhBuilder(bboxes, centers, config).build_impl();
        }

    private:
        BBox compute_scene_bbox() const {
            BBox bbox = BBox::make_empty();
            for (const auto& b : bboxes_)
                bbox.extend(b);
            return bbox;
        }

        uint64_t morton_code(size_t prim_id) const {
            const Vec& c = centers_[prim_id];

            Vec size = scene_bbox_.max - scene_bbox_.min;
            for (size_t i = 0; i < Node::dimension; ++i) {
                if (size[i] < Scalar(1e-6f)) size[i] = Scalar(1e-6f);
            }

            Vec scaled;
            for (size_t i = 0; i < Node::dimension; ++i) {
                scaled[i] = (c[i] - scene_bbox_.min[i]) / size[i];
                if (scaled[i] < Scalar(0)) scaled[i] = Scalar(0);
                if (scaled[i] >= Scalar(1)) scaled[i] = std::nextafter(Scalar(1), Scalar(0));
            }

            auto quantize = [](Scalar x) -> uint64_t {
                return static_cast<uint64_t>(x * ((1ULL << 20) - 1));
            };

            uint64_t x = quantize(scaled[0]);
            uint64_t y = quantize(scaled[1]);
            uint64_t z = quantize(scaled[2]);

            auto interleave64 = [](uint64_t v) -> uint64_t {
                v &= 0xFFFFFULL;  // 20 bits
                v = (v | (v << 32)) & 0x001F00000000FFFFULL;
                v = (v | (v << 16)) & 0x001F0000FF0000FFULL;
                v = (v | (v << 8)) & 0x100F00F00F00F00FULL;
                v = (v | (v << 4)) & 0x10C30C30C30C30C3ULL;
                v = (v | (v << 2)) & 0x1249249249249249ULL;
                return v;
            };

            return interleave64(x) | (interleave64(y) << 1) | (interleave64(z) << 2);
        }

        inline int clz64(uint64_t x) {
            if (x == 0) return 64;
#if defined(_MSC_VER)
            unsigned long index;
            _BitScanReverse64(&index, x);
            return 63 - static_cast<int>(index);
#else
            return __builtin_clzll(x);
#endif
        }

        Bvh<Node> build_impl() {

            Bvh<Node> bvh;
            const size_t n = bboxes_.size();
            if (n == 0) return bvh;

            // 1) Morton code & stable sort
            std::vector<uint64_t> morton_codes(n);
            for (size_t i = 0; i < n; ++i) morton_codes[i] = morton_code(i);

            std::vector<size_t> sorted_ids(n);
            std::iota(sorted_ids.begin(), sorted_ids.end(), 0);
            std::stable_sort(sorted_ids.begin(), sorted_ids.end(), [&](size_t a, size_t b) {
                if (morton_codes[a] != morton_codes[b]) return morton_codes[a] < morton_codes[b];
                return a < b;
                });

            std::vector<uint64_t> sorted_codes(n);
            for (size_t i = 0; i < n; ++i) sorted_codes[i] = morton_codes[sorted_ids[i]];
           
            //新盖的
            std::vector<int> left_child, right_child, parent;
            int internal_count = n - 1;       // 内部节点数量
            int total_nodes = 2 * n - 1;      // 总节点数量（内部+叶子）
            left_child.assign(internal_count, -1);
            right_child.assign(internal_count, -1);
            parent.assign(total_nodes, -1);   // 父节点初始化为-1（无父节点）

            // 记录每个内部节点的覆盖范围[first, last]
            std::vector<std::pair<int, int>> node_ranges(internal_count, { -1, -1 });

            // 计算两个叶子索引的莫顿码最长公共前缀（LCP）
            auto lcp = [&](int i, int j) -> int {
                if (i < 0 || j < 0 || i >= n || j >= n) return -1;
                if (i == j) return 64;  // 相同节点前缀长度为64（64位莫顿码）
                uint64_t xor_code = sorted_codes[i] ^ sorted_codes[j];
                return (xor_code == 0) ? 64 : clz64(xor_code);  // 用内置函数计算前导零
            };

            // 构建所有内部节点
            for (int i = 0; i < internal_count; ++i) {
                // 1. 确定扩展方向（向LCP更长的方向扩展）
                int delta_next = lcp(i, i + 1);  // 与右侧叶子的LCP
                int delta_prev = lcp(i, i - 1);  // 与左侧叶子的LCP
                int d = (delta_next > delta_prev) ? 1 : -1;  // 扩展方向

                // 2. 指数扩展找最大覆盖范围
                int min_lcp = lcp(i, i - d);  // 扩展的最小LCP阈值
                int l = 1;  // 扩展长度
                while (true) {
                    int next_l = l * 2;
                    int probe_idx = i + next_l * d;  // 探测位置
                    if (probe_idx < 0 || probe_idx >= n) break;  // 超出叶子范围
                    if (lcp(i, probe_idx) <= min_lcp) break;     // LCP不足，停止扩展
                    l = next_l;
                }

                // 3. 二分搜索精确范围终点j
                int left = 0, right = l;
                while (left < right) {
                    int mid = (left + right + 1) / 2;  // 向上取整二分
                    int probe_idx = i + mid * d;
                    if (probe_idx < 0 || probe_idx >= n) {
                        right = mid - 1;
                        continue;
                    }
                    if (lcp(i, probe_idx) > min_lcp) {
                        left = mid;  // 继续扩展
                    }
                    else {
                        right = mid - 1;
                    }
                }
                int j = i + left * d;  // 范围终点
                int first = std::min(i, j);  // 范围左边界
                int last = std::max(i, j);   // 范围右边界
                node_ranges[i] = { first, last };  // 记录当前节点范围

                // 4. 二分搜索分割点k（确保子范围无重叠）
                int k = first;
                int prefix_node = lcp(i, j);  // 当前范围的LCP
                int s = 0;
                int t = last - first;
                do {
                    t = (t + 1) >> 1;  // 二分步长
                    int probe_k = first + s + t;
                    if (probe_k < last && lcp(i, probe_k) > prefix_node) {
                        s += t;
                    }
                } while (t > 1);
                k = first + s;
                // 强制k在[first, last-1]内（确保左右子范围有效）
                k = std::max(k, first);
                k = std::min(k, last - 1);

                // 5. 查找已有的、覆盖左子范围[first, k]的内部节点（优先复用）
                int left_candidate = -1;
                for (int c = 0; c < i; ++c) {  // 遍历已构建的内部节点
                    if (node_ranges[c].first == first && node_ranges[c].second == k) {
                        left_candidate = c;  // 找到完全匹配的内部节点
                        break;
                    }
                }
                // 确定左子节点（叶子或内部节点）
                int left_child_idx;
                if (left_candidate != -1) {
                    left_child_idx = left_candidate;  // 复用已有内部节点
                }
                else {
                    left_child_idx = (first == k) ? (internal_count + k) : k;  // 新节点
                }

                // 6. 查找已有的、覆盖右子范围[k+1, last]的内部节点
                int right_candidate = -1;
                for (int c = 0; c < i; ++c) {
                    if (node_ranges[c].first == k + 1 && node_ranges[c].second == last) {
                        right_candidate = c;
                        break;
                    }
                }
                // 确定右子节点
                int right_child_idx;
                if (right_candidate != -1) {
                    right_child_idx = right_candidate;  // 复用已有内部节点
                }
                else {
                    right_child_idx = (k + 1 == last) ? (internal_count + (k + 1)) : (k + 1);
                }

                // 7. 设置子节点的父节点（核心：确保子节点有父节点）
                parent[left_child_idx] = i;
                parent[right_child_idx] = i;

                // 8. 记录当前节点的子节点
                left_child[i] = left_child_idx;
                right_child[i] = right_child_idx;

                // 调试日志：当前节点信息
                std::cout << "内部节点i=" << i
                    << " 范围[" << first << "," << last << "]"
                    << " 分割k=" << k
                    << " 左子节点=" << left_child_idx << "(父=" << i << ")"
                    << " 右子节点=" << right_child_idx << "(父=" << i << ")" << std::endl;
            }

            // 9. 修复根节点：确保只有一个根节点（覆盖所有叶子[0, n-1]）
            int root = -1;
            // 寻找覆盖所有叶子的节点作为根节点
            for (int i = 0; i < internal_count; ++i) {
                if (node_ranges[i].first == 0 && node_ranges[i].second == n - 1) {
                    root = i;
                    break;
                }
            }
            // 若未找到，选择覆盖范围最大的节点作为根节点
            if (root == -1) {
                int max_coverage = -1;
                for (int i = 0; i < internal_count; ++i) {
                    int coverage = node_ranges[i].second - node_ranges[i].first;
                    if (coverage > max_coverage) {
                        max_coverage = coverage;
                        root = i;
                    }
                }
            }
            // 强制所有孤立节点（无父节点）的父节点为root
            for (int i = 0; i < internal_count; ++i) {
                if (parent[i] == -1 && i != root) {
                    parent[i] = root;
                    // 关键：将孤立节点作为根节点的子节点（若根节点有空闲子节点）
                    if (left_child[root] == -1) {
                        left_child[root] = i;  // 更新left_child数组
                    }
                    else if (right_child[root] == -1) {
                        right_child[root] = i;  // 更新right_child数组
                    }
                    else {
                        // 若根节点子节点已满，挂到根节点的左子节点下（保持二叉树特性）
                        int root_left = left_child[root];
                        if (left_child[root_left] == -1) {
                            left_child[root_left] = i;
                        }
                        else {
                            right_child[root_left] = i;
                        }
                    }
                    std::cout << "修复孤立节点：节点" << i << "的父节点设为根节点" << root
                        << "，子节点引用已更新" << std::endl;
                }
            }

            // 10. 验证最终根节点
            std::vector<int> final_roots;
            for (int i = 0; i < total_nodes; ++i) {
                if (parent[i] == -1 && i < internal_count) {  // 内部节点且无父节点
                    final_roots.push_back(i);
                }
            }
            if (final_roots.size() != 1) {
                std::cerr << "警告：最终根节点数量=" << final_roots.size() << "（预期1）" << std::endl;
            }
            else {
                std::cout << "LBVH构建成功！唯一根节点：" << final_roots[0] << std::endl;
            }
            // 2) Karras: internal nodes left/right child (temp index)
            /*int internal_count = static_cast<int>(n) - 1;
            int total_nodes = static_cast<int>(n) * 2 - 1;

            std::vector<int> left_child(internal_count, -1);
            std::vector<int> right_child(internal_count, -1);*/

            /*auto lcp = [&](int i, int j) -> int {
                if (i < 0 || j < 0 || i >= (int)n || j >= (int)n) return -1;
                if (i == j) return 64;
                uint64_t x = sorted_codes[i] ^ sorted_codes[j];
                return (x == 0) ? 64 : clz64(x);
            };*/

            //for (int i = 0; i < internal_count; ++i) {
            //    // 1. 计算莫顿码公共前缀（LCP）
            //    auto lcp_local = [&](int a, int b) -> int {
            //        if (a < 0 || b < 0 || a >= (int)n || b >= (int)n) return -1;
            //        if (a == b) return 64;
            //        uint64_t x = sorted_codes[a] ^ sorted_codes[b];
            //        return (x == 0) ? 64 : clz64(x);
            //    };

            //    // 2. 确定扩展方向d
               /* int delta_next = lcp_local(i, i + 1);
                int delta_prev = lcp_local(i, i - 1);
                int d = (delta_next > delta_prev) ? 1 : -1;*/

            //    // 3. 指数扩展找到最大范围[j]
                /*int min_lcp = lcp_local(i, i - d);
                int l = 1;
                while (true) {
                    int next_l = l * 2;
                    int idx = i + next_l * d;
                    if (idx < 0 || idx >= (int)n) break;
                    if (lcp_local(i, idx) <= min_lcp) break;
                    l = next_l;
                }*/

            //    // 4. 二分搜索确定范围终点j
                /*int left = 0, right = l;
                while (left < right) {
                    int mid = (left + right + 1) / 2;
                    int idx = i + mid * d;
                    if (idx < 0 || idx >= (int)n) {
                        right = mid - 1;
                        continue;
                    }
                    if (lcp_local(i, idx) > min_lcp) {
                        left = mid;
                    }
                    else {
                        right = mid - 1;
                    }
                }
                int j = i + left * d;
                int first = std::min(i, j);
                int last = std::max(i, j);*/

            //    // 5. 二分搜索确定分割点k
                /*int32_t k = first;
                int32_t prefix_node = lcp_local(i, j);
                int32_t s = 0;
                int32_t t = last - first;
                do {
                    t = (t + 1) >> 1;
                    int32_t probe = first + s + t;
                    if (probe < last && lcp_local(i, probe) > prefix_node) {
                        s += t;
                    }
                } while (t > 1);
                k = first + s;*/

            //    // 6. 分配左右子节点索引
                //int left_child_idx;
                //if (first == k) { // 左子范围是单个叶子
                //    left_child_idx = internal_count + k;
                //}
                //else {
                //    left_child_idx = k;
                //}

                //int right_child_idx;
                //if (k + 1 == last) { // 右子范围是单个叶子
                //    right_child_idx = internal_count + (k + 1);
                //}
                //else {
                //    right_child_idx = k + 1;
                //}

                //left_child[i] = left_child_idx;
                //right_child[i] = right_child_idx;

            //    // 输出调试信息
                /*std::cout << "Node " << i
                    << ": range=[" << first << "," << last << "], split k=" << k
                    << ", left_child=" << left_child_idx
                    << ", right_child=" << right_child_idx << std::endl;
            }ting*/



            // 校验父节点，检查多重父节点及多个根节点
            //std::vector<int> parent(total_nodes, -1);
            /*for (int i = 0; i < internal_count; ++i) {
                int l = left_child[i];
                int r = right_child[i];
                if (l >= 0 && l < total_nodes) {
                    if (parent[l] != -1) {
                        std::cout << "Warning: Node " << l << " has multiple parents: " << parent[l] << " and " << i << std::endl;
                    }
                    parent[l] = i;
                }
                if (r >= 0 && r < total_nodes) {
                    if (parent[r] != -1) {
                        std::cout << "Warning: Node " << r << " has multiple parents: " << parent[r] << " and " << i << std::endl;
                    }
                    parent[r] = i;
                }
            }*/

            //int root_count = 0;
            /*for (int i = 0; i < total_nodes; ++i) {
                if (parent[i] == -1) {
                    std::cout << "Node " << i << " has no parent, candidate root node.\n";
                    root_count++;
                }
            }*/
            //std::cout << "Total root candidates: " << root_count << std::endl;




            //    // Compute upper bound for the length of the range
            //    int min_lcp = lcp(i, i - d);
            //    int l = 2;
            //    while (lcp(i, i + l * d) > min_lcp) {
            //        l *= 2;
            //        if (i + l * d < 0 || i + l * d >= (int)n) break;
            //    }

            //    // Binary search to find the other end of the range
            //    int left = 0;
            //    int right = l;
            //    while (left < right) {
            //        int mid = (left + right) / 2;
            //        if (lcp(i, i + mid * d) > min_lcp)
            //            left = mid + 1;
            //        else
            //            right = mid;
            //    }
            //    int j = i + (left - 1) * d;

            //    int first = std::min(i, j);
            //    int last = std::max(i, j);
            //    if (i == 0) {
            //        std::cout << "[根节点范围] i=0, j=" << j
            //            << ", first=" << first
            //            << ", last=" << last
            //            << "（应覆盖0~11，共12个叶子）" << std::endl;
            //    }
            //    // Find split point to divide [first, last] into two children
            //    int split = first;
            //    int split_min = -1;
            //    int split_max = last - 1;
            //    while (split_min < split_max) {
            //        int mid = (split_min + split_max + 1) / 2;
            //        int delta_mid = lcp(i, mid);
            //        int delta_mid_plus = lcp(i, mid + 1);
            //        if (delta_mid > delta_mid_plus)
            //            split_max = mid - 1;
            //        else
            //            split_min = mid;
            //    }
            //    split = split_min;

            //    // Determine child indices
            //    /*int left_child_idx = (split == first) ? (internal_count + split) : split;
            //    int right_child_idx = (split + 1 == last) ? (internal_count + split + 1) : (split + 1);*/
            //    int left_child_idx = (split == first) ? split : (n + split);
            //    int right_child_idx = (split + 1 == last) ? (split + 1) : (n + split + 1);


            //    // Debug print
            //    std::cout << "[LBVH build] internal node i=" << i
            //        << " left_temp=" << left_child_idx
            //        << " right_temp=" << right_child_idx
            //        << std::endl;

            //    left_child[i] = left_child_idx;
            //    right_child[i] = right_child_idx;
            //}


            // 3) Build temp nodes and assign leaf bounding boxes
            struct TempNode {
                BBox bbox;
                bool is_leaf = false;
                int child0 = -1; // leaf: sorted position index, internal: temp child idx
                int child1 = -1; // leaf: prim count(1), internal: temp child idx
                size_t orig_prim = size_t(-1); // only valid for leaf
            };
            std::vector<TempNode> temp_nodes(total_nodes);

            // 1. 初始化叶子节点
            for (int i = 0; i < (int)n; ++i) {
                int t_idx = internal_count + i;
                temp_nodes[t_idx].is_leaf = true;
                temp_nodes[t_idx].child0 = i;                 // sorted position
                temp_nodes[t_idx].child1 = 1;                 // prim count
                temp_nodes[t_idx].orig_prim = sorted_ids[i]; // original primitive id
                temp_nodes[t_idx].bbox = bboxes_[sorted_ids[i]];

                // leaf debug print
                const auto& bb = temp_nodes[t_idx].bbox;
                std::cout << "[leaf init] temp_idx=" << t_idx
                    << " sorted_pos=" << i
                    << " orig_prim=" << temp_nodes[t_idx].orig_prim
                    << " bbox_min=(" << bb.min[0] << "," << bb.min[1] << "," << bb.min[2] << ")"
                    << " bbox_max=(" << bb.max[0] << "," << bb.max[1] << "," << bb.max[2] << ")"
                    << std::endl;
            }

            // 2. 初始化内部节点（只执行一次）
            for (int i = 0; i < internal_count; ++i) {
                temp_nodes[i].is_leaf = false;
                temp_nodes[i].child0 = left_child[i];
                temp_nodes[i].child1 = right_child[i];
            }


            std::cout << "三角形数量 n = " << n << std::endl;
            std::cout << "sorted_ids.size() = " << sorted_ids.size() << std::endl;
            //这段代码是自检，用来确认树的叶子节点数量是否正确。
            int leaf_count = 0;
            for (int i = 0; i < total_nodes; ++i)
                if (temp_nodes[i].is_leaf)
                    ++leaf_count;
            if (leaf_count != (int)n) {
                std::ostringstream oss;
                oss << "叶子节点数量不对 leaf_count=" << leaf_count << " expected=" << n;
                throw std::runtime_error(oss.str());
            }
            std::vector<bool> has_parent(total_nodes, false);

            // 标记所有节点的父节点状态
            for (int i = 0; i < internal_count; ++i) {
                int l = temp_nodes[i].child0;
                int r = temp_nodes[i].child1;
                if (l >= 0 && l < total_nodes) has_parent[l] = true;
                if (r >= 0 && r < total_nodes) has_parent[r] = true;
            }

            // 找出没有父节点的节点（根节点候选）
            for (int i = 0; i < total_nodes; ++i) {
                if (!has_parent[i]) {
                    std::cout << "Node " << i << " has no parent, candidate root node." << std::endl;
                }
            }



            // 4) Post-order compute bbox with debug print
            std::vector<char> bbox_done(total_nodes, 0);
            std::function<void(int)> compute_bbox = [&](int ti) {
                if (bbox_done[ti]) return;
                if (temp_nodes[ti].is_leaf) {
                    bbox_done[ti] = 1;
                    // leaf bbox already set
                }
                else {
                    int l = temp_nodes[ti].child0;
                    int r = temp_nodes[ti].child1;
                    if (l < 0 || l >= total_nodes || r < 0 || r >= total_nodes) {
                        std::ostringstream oss;
                        std::cerr << "Invalid child indices at node " << ti << ": " << l << ", " << r << std::endl;
                        oss << "LBVH compute_bbox: invalid child index ti=" << ti << " l=" << l << " r=" << r;
                        throw std::runtime_error(oss.str());
                    }
                    compute_bbox(l);
                    compute_bbox(r);
                    BBox bb = BBox::make_empty();
                    bb.extend(temp_nodes[l].bbox);
                    bb.extend(temp_nodes[r].bbox);
                    temp_nodes[ti].bbox = bb;
                    bbox_done[ti] = 1;
                }
                const auto& bb = temp_nodes[ti].bbox;
                std::cout << "[bbox] node=" << ti
                    << (temp_nodes[ti].is_leaf ? " LEAF" : " INTERNAL")
                    << " min=(" << bb.min[0] << "," << bb.min[1] << "," << bb.min[2] << ")"
                    << " max=(" << bb.max[0] << "," << bb.max[1] << "," << bb.max[2] << ")"
                    << "\n";
            };

            compute_bbox(0); // root is temp index 0
            for (int i = 0; i < total_nodes; ++i) {
                if (!bbox_done[i]) {
                    std::cout << "[MISSING] node=" << i << " not visited\n";
                }
            }

            // 5) Preorder emit nodes & fill bvh.prim_ids
            std::vector<Node> out_nodes;
            out_nodes.reserve(total_nodes);
            std::vector<int> temp_to_out(total_nodes, -1);

            std::vector<size_t> out_prim_ids;
            out_prim_ids.reserve(n);

            std::function<void(int)> emit_preorder = [&](int ti) {
                if (ti < 0 || ti >= total_nodes) {
                    std::cerr << "[emit_preorder] ERROR: invalid temp_node index ti=" << ti << std::endl;
                    return;
                }
                int out_idx = static_cast<int>(out_nodes.size());
                temp_to_out[ti] = out_idx;

                Node node;
                node.set_bbox(temp_nodes[ti].bbox);

                if (temp_nodes[ti].is_leaf) {
                    size_t orig = temp_nodes[ti].orig_prim;
                    size_t prim_pos = out_prim_ids.size();
                    out_prim_ids.push_back(orig);

                    const auto& bb = temp_nodes[ti].bbox;
                    std::cout << "[emit_preorder] leaf temp_idx=" << ti
                        << " orig_prim=" << orig
                        << " prim_pos=" << prim_pos
                        << " bbox_min=(" << bb.min[0] << "," << bb.min[1] << "," << bb.min[2] << ")"
                        << " bbox_max=(" << bb.max[0] << "," << bb.max[1] << "," << bb.max[2] << ")"
                        << std::endl;

                    node.index = Index::make_leaf(prim_pos, 1);
                    out_nodes.push_back(node);
                    return;
                }

                node.index = Index::make_inner(0);
                out_nodes.push_back(node);

                int left_t = temp_nodes[ti].child0;
                int right_t = temp_nodes[ti].child1;
                if (left_t < 0 || left_t >= total_nodes || right_t < 0 || right_t >= total_nodes) {
                    std::ostringstream oss;
                    oss << "LBVH emit_preorder: invalid children ti=" << ti << " left_t=" << left_t << " right_t=" << right_t;
                    throw std::runtime_error(oss.str());
                }

                emit_preorder(left_t);
                emit_preorder(right_t);

                int left_out_idx = temp_to_out[left_t];
                int right_out_idx = temp_to_out[right_t];
                if (left_out_idx < 0 || right_out_idx < 0) {
                    std::ostringstream oss;
                    oss << "LBVH emit_preorder: child not emitted ti=" << ti
                        << " left_out=" << left_out_idx
                        << " right_out=" << right_out_idx;
                    throw std::runtime_error(oss.str());
                }

                out_nodes[out_idx].index = Index::make_inner(static_cast<size_t>(left_out_idx), static_cast<size_t>(right_out_idx));

                std::cout << "[emit_preorder] inner ti=" << ti
                    << " out_idx=" << out_idx
                    << " children_out=(" << left_out_idx << "," << right_out_idx << ")"
                    << std::endl;
            };
     

            emit_preorder(0);

            std::cout << "out_prim_ids count: " << out_prim_ids.size() << std::endl;
            if (out_prim_ids.size() != n) {
                std::ostringstream oss;
                oss << "LBVH build: prim count mismatch out_prim_ids=" << out_prim_ids.size() << " expected=" << n;
                std::cerr << "DEBUG: temp_to_out mapping:\n";
                for (int i = 0; i < total_nodes; ++i) {
                    std::cerr << " temp_idx=" << i
                        << " is_leaf=" << temp_nodes[i].is_leaf
                        << " temp_to_out=" << temp_to_out[i]
                        << " orig_prim=" << (temp_nodes[i].is_leaf ? std::to_string(temp_nodes[i].orig_prim) : "-")
                        << "\n";
                }
                throw std::runtime_error(oss.str());
            }

            bvh.nodes = std::move(out_nodes);
            bvh.prim_ids = std::move(out_prim_ids);

            return bvh;
        }
    };

} // namespace bvh::v2

#endif

