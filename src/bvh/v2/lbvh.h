#ifndef BVH_V2_LBVH_BUILDER_H
#define BVH_V2_LBVH_BUILDER_H

#include "bvh/v2/top_down_sah_builder.h"
#include "bvh/v2/bvh.h"
#include "bvh/v2/vec.h"
#include "bvh/v2/bbox.h"
#include <vector>
#include <algorithm>
#include <numeric>
#include <cstdint>
#include <cassert>
#include <intrin.h>

namespace bvh::v2 {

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

template <typename Node>
class LbvhBuilder : public TopDownSahBuilder<Node> {
    using Base = TopDownSahBuilder<Node>;
    using Scalar = typename Base::Scalar;
    using Vec = typename Base::Vec;
    using BBox = typename Base::BBox;
    using Index = typename Node::Index;
    using Config = typename Base::Config;
    using Code = uint64_t;

    LbvhBuilder(
        std::span<const BBox> bboxes,
        std::span<const Vec> centers,
        const Config& config)
        : Base(bboxes, centers, config)
        , prim_ids_(bboxes.size()) {
        std::iota(prim_ids_.begin(), prim_ids_.end(), 0);
    }

public:
    static Bvh<Node> build(
        std::span<const BBox> bboxes,
        std::span<const Vec> centers,
        const Config& config) {
        LbvhBuilder builder(bboxes, centers, config);
        return builder.build_impl();
    }

protected:
    std::vector<size_t>& get_prim_ids() override {
        return prim_ids_;
    }

    std::optional<size_t> try_split(const BBox&, size_t, size_t) override {
        return std::nullopt;
    }

private:
    std::vector<size_t> prim_ids_;
    std::vector<Code> morton_codes_;

    Bvh<Node> build_impl() {
        const size_t prim_count = this->bboxes_.size();
        if (prim_count == 0) return {};

        compute_morton_codes_and_sort();

        Bvh<Node> bvh;
        const size_t internal_count = prim_count - 1;
        const size_t total_nodes = prim_count + internal_count;
        bvh.nodes.resize(total_nodes);
        bvh.prim_ids = prim_ids_;

        // 初始化叶子节点（每个叶子对应排序后的一个三角形）
        for (size_t i = 0; i < prim_count; ++i) {
            size_t leaf_idx = internal_count + i;
            assert(leaf_idx < total_nodes && "叶子节点索引越界");

            auto& leaf = bvh.nodes[leaf_idx];
            leaf.index = Index::make_leaf(i, 1);
            // 1. 先计算包围盒并临时存储
            BBox computed_bbox = this->compute_bbox(i, i + 1);
            // 3. 再设置到叶子节点
            leaf.set_bbox(computed_bbox);
        }

        // 打印叶子节点范围时，使用 Index 类提供的 first_id() 和 prim_count()
        for (size_t i = 0; i < prim_count; ++i) {
            size_t leaf_idx = internal_count + i;
            const auto& leaf = bvh.nodes[leaf_idx];
            assert(leaf.is_leaf() && "非叶子节点出现在叶子节点位置");

            // 正确接口：first_id() 对应起始索引，prim_count() 对应数量
            size_t begin = leaf.index.first_id();   // 替代 get_leaf_offset()
            size_t count = leaf.index.prim_count(); // 替代 get_leaf_count()

            /*std::cout << "Leaf " << i << " (index " << leaf_idx << "): "
                << "begin=" << begin << ", count=" << count << ", "
                << "prim_ids=[";*/
            /*for (size_t j = begin; j < begin + count && j < bvh.prim_ids.size(); ++j) {
                std::cout << bvh.prim_ids[j] << (j + 1 < begin + count ? ", " : "");
            }*/
            /*std::cout << "]\n";*/
        }

        if (prim_count > 1) {
            build_internal_nodes(bvh, prim_count, internal_count);
        }
        // 在初始化叶子节点后添加
        for (size_t i = 0; i < prim_count; ++i) {
            size_t leaf_idx = internal_count + i;
            const auto& leaf = bvh.nodes[leaf_idx];
            const auto& bbox = leaf.get_bbox();
            std::cout << "Leaf " << i << " bbox: min=(" << bbox.min[0] << "," << bbox.min[1] << "," << bbox.min[2]
                << "), max=(" << bbox.max[0] << "," << bbox.max[1] << "," << bbox.max[2] << ")\n";
        }
        /*for (size_t i = 0; i < internal_count; ++i) {
            auto& node = bvh.nodes[i];
            auto bbox = node.get_bbox();
            std::cout << "Internal node " << i << " bbox: min=("
                << bbox.min[0] << ", " << bbox.min[1] << ", " << bbox.min[2]
                << "), max=(" << bbox.max[0] << ", " << bbox.max[1] << ", " << bbox.max[2] << ")\n";
        }*/
        for (size_t i = internal_count; i < bvh.nodes.size(); ++i) {
            auto& node = bvh.nodes[i];
            if (node.is_leaf()) {
                std::cout << "Leaf node " << i << ": tri range = [" << node.index.first_id() << ", "
                    << node.index.first_id() + node.index.prim_count() << ")\n";
            }
        }
        update_bvh_bboxes(0, bvh.nodes.data());
        // 在build_internal_nodes构建根节点后添加（确认存储的索引）
        auto& root = bvh.nodes[0];
        std::cout << "根节点存储的value=" << root.index.value << "\n";
        std::cout << "根节点左子节点存储值（预期3）：" << (root.index.value >> Index::prim_count_bits) << "\n";
        return bvh;
    }

    void update_bvh_bboxes(size_t node_index, Node* nodes) {
        auto& node = nodes[node_index];

        if (node.is_leaf()) return;

        // 这里改成你们内部节点的子节点索引获取方式
        size_t left_index = node.index.first_id();
        size_t right_index = left_index + 1;

        update_bvh_bboxes(left_index, nodes);
        update_bvh_bboxes(right_index, nodes);

        auto left_bbox = nodes[left_index].get_bbox();
        auto right_bbox = nodes[right_index].get_bbox();
        BBox merged_bbox = nodes[left_index].get_bbox();
        merged_bbox.extend(nodes[right_index].get_bbox());
        node.set_bbox(merged_bbox);
    }

    void compute_morton_codes_and_sort() {
        const size_t n = prim_ids_.size();
        morton_codes_.resize(n);

        BBox global_bbox = this->compute_bbox(0, n);
        Vec inv_extent;
        for (int d = 0; d < Node::dimension; ++d) {
            Scalar extent = global_bbox.max[d] - global_bbox.min[d];
            inv_extent[d] = (extent < 1e-9f) ? 0 : Scalar(1) / extent;
        }

        // 计算每个原始三角形的莫顿码
        for (size_t i = 0; i < n; ++i) {
            size_t prim_id = i;
            const Vec& center = this->centers_[prim_id];
            Vec u;
            for (int d = 0; d < Node::dimension; ++d) {
                u[d] = std::clamp((center[d] - global_bbox.min[d]) * inv_extent[d], Scalar(0), Scalar(1));
            }
            morton_codes_[i] = encode_morton(u);
        }

        // 按莫顿码排序原始三角形索引
        std::sort(prim_ids_.begin(), prim_ids_.end(), [&](size_t a, size_t b) {
            return morton_codes_[a] < morton_codes_[b];
        });

        std::cout << "Corrected LBVH sorted prim_ids: ";
        for (size_t id : prim_ids_) {
            std::cout << id << " ";
        }
        std::cout << std::endl;
    }

    Code encode_morton(const Vec& u) {
        constexpr int bits_per_dim = 20;
        auto quantize = [](Scalar x) {
            return static_cast<uint64_t>(std::min(std::max(x, Scalar(0)), Scalar(1)) * (1ULL << bits_per_dim - 1));
        };

        uint64_t x = quantize(u[0]);
        uint64_t y = (Node::dimension >= 2) ? quantize(u[1]) : 0;
        uint64_t z = (Node::dimension >= 3) ? quantize(u[2]) : 0;

        // 标准Z-order位分散
        x = (x | (x << 16)) & 0x0000ffff0000ffff;
        x = (x | (x << 8))  & 0x00ff00ff00ff00ff;
        x = (x | (x << 4))  & 0x0f0f0f0f0f0f0f0f;
        x = (x | (x << 2))  & 0x3333333333333333;
        x = (x | (x << 1))  & 0x5555555555555555;

        y = (y | (y << 16)) & 0x0000ffff0000ffff;
        y = (y | (y << 8))  & 0x00ff00ff00ff00ff;
        y = (y | (y << 4))  & 0x0f0f0f0f0f0f0f0f;
        y = (y | (y << 2))  & 0x3333333333333333;
        y = (y | (y << 1))  & 0x5555555555555555;
        y <<= 1;

        z = (z | (z << 16)) & 0x0000ffff0000ffff;
        z = (z | (z << 8))  & 0x00ff00ff00ff00ff;
        z = (z | (z << 4))  & 0x0f0f0f0f0f0f0f0f;
        z = (z | (z << 2))  & 0x3333333333333333;
        z = (z | (z << 1))  & 0x5555555555555555;
        z <<= 2;

        return x | y | z;
    }

    int longest_common_prefix(size_t i, size_t j) const {
        if (i >= prim_ids_.size() || j >= prim_ids_.size()) return -1;
        Code a = morton_codes_[prim_ids_[i]];
        Code b = morton_codes_[prim_ids_[j]];
        if (a == b) return 64;
        return clz64(a ^ b);
        
    }

    void build_internal_nodes(Bvh<Node>& bvh, size_t prim_count, size_t internal_count) {
        assert(internal_count == prim_count - 1);

        for (size_t i = 0; i < internal_count; ++i) {
            int lcp_prev = (i > 0) ? longest_common_prefix(i, i - 1) : -1;
            int lcp_next = (i + 1 < prim_count) ? longest_common_prefix(i, i + 1) : -1;

            int dir = (lcp_next > lcp_prev) ? 1 : -1;
            if (i == 0) dir = 1;
            if (i == prim_count - 1) dir = -1;

            int min_lcp = std::min(lcp_prev, lcp_next);
            if (min_lcp < 0) min_lcp = 0;

            size_t lmax = 1;
            while (true) {
                size_t next_lmax = lmax * 2;
                int probe = static_cast<int>(i) + dir * static_cast<int>(next_lmax);
                if (probe < 0 || static_cast<size_t>(probe) >= prim_count) break;
                if (longest_common_prefix(i, probe) <= min_lcp) break;
                lmax = next_lmax;
            }

            size_t l = 0;
            for (size_t t = lmax / 2; t > 0; t /= 2) {
                int probe = static_cast<int>(i) + dir * static_cast<int>(l + t);
                if (probe >= 0 && static_cast<size_t>(probe) < prim_count &&
                    longest_common_prefix(i, probe) > min_lcp) {
                    l += t;
                }
            }

            size_t j = i + dir * l;
            j = std::clamp(j, size_t(0), prim_count - 1);

            size_t first = std::min(i, j);
            size_t last = std::max(i, j);
            if (first >= last) last = first + 1;

            int node_lcp = longest_common_prefix(i, j);
            if (node_lcp < 0) node_lcp = 0;

            size_t s = 0;
            size_t t = last - first;
            do {
                t = (t + 1) / 2;
                size_t probe = first + s + t;
                if (probe < last && longest_common_prefix(i, probe) > node_lcp) {
                    s += t;
                }
            } while (t > 1);

            size_t k = first + s;
            k = std::clamp(k, first, last - 1);

            // 左右子节点索引，指向叶子节点或内部节点
            size_t left = internal_count + k;
            size_t right = internal_count + (k + 1);
            /*size_t left = (k < internal_count) ? k : internal_count + (k - internal_count);
            size_t right = ((k + 1) < internal_count) ? (k + 1) : internal_count + ((k + 1) - internal_count);*/

            assert(left < bvh.nodes.size());
            assert(right < bvh.nodes.size());

            // 合并左右子节点包围盒
            BBox merged_bbox = bvh.nodes[left].get_bbox();
            merged_bbox.extend(bvh.nodes[right].get_bbox());

            // 填写当前内部节点
            auto& internal_node = bvh.nodes[i];
            internal_node.set_bbox(merged_bbox);

            // 仅存储左子节点索引，右子节点为 left + 1
            internal_node.index = Index::make_inner(left);
        }
    }


    //void build_internal_nodes(Bvh<Node>& bvh, size_t prim_count, size_t internal_count) {
    //    for (size_t i = 0; i < internal_count; ++i) {
    //        int lcp_prev = (i > 0) ? longest_common_prefix(i, i - 1) : -1;
    //        int lcp_next = (i < prim_count - 1) ? longest_common_prefix(i, i + 1) : -1;
    //        int dir = (lcp_next > lcp_prev) ? 1 : -1;
    //        if (i == 0) dir = 1;
    //        if (i == prim_count - 1) dir = -1;
    //        int min_lcp = std::min(lcp_prev, lcp_next);
    //        if (min_lcp < 0) min_lcp = 0;
    //        size_t lmax = 1;
    //        while (true) {
    //            size_t next_lmax = lmax * 2;
    //            int probe = static_cast<int>(i) + dir * static_cast<int>(next_lmax);
    //            if (probe < 0 || static_cast<size_t>(probe) >= prim_count) break;
    //            if (longest_common_prefix(i, probe) <= min_lcp) break;
    //            lmax = next_lmax;
    //        }
    //        size_t l = 0;
    //        for (size_t t = lmax / 2; t > 0; t /= 2) {
    //            int probe = static_cast<int>(i) + dir * static_cast<int>(l + t);
    //            if (probe >= 0 && static_cast<size_t>(probe) < prim_count && 
    //                longest_common_prefix(i, probe) > min_lcp) {
    //                l += t;
    //            }
    //        }
    //        size_t j = i + dir * l;
    //        j = std::clamp(j, size_t(0), prim_count - 1);
    //        size_t first = std::min(i, j);
    //        size_t last = std::max(i, j);
    //        if (first >= last) last = first + 1;
    //        int node_lcp = longest_common_prefix(i, j);
    //        if (node_lcp < 0) node_lcp = 0;
    //        size_t s = 0;
    //        size_t t = last - first;
    //        do {
    //            t = (t + 1) / 2;
    //            size_t probe = first + s + t;
    //            if (probe < last && longest_common_prefix(i, probe) > node_lcp) {
    //                s += t;
    //            }
    //        } while (t > 1);
    //        size_t k = first + s;
    //        k = std::clamp(k, first, last - 1);
    //        //size_t k = i; // 关键修改：k值精确对应当前内部节点索引i
    //        //k = std::clamp(k, first, last - 1); // 确保不越界
    ////        // 计算左右子节点索引
    //        /*size_t left = (first == k) ? (internal_count + k) : k;
    //        size_t right = (k + 1 == last) ? (internal_count + (k + 1)) : (k + 1);*/
    //        // 修复后的代码：强制指向叶子节点索引
    //        size_t left = internal_count + k;  // 左子节点是叶子节点，索引=internal_count + k
    //        size_t right = internal_count + (k + 1);  // 右子节点是叶子节点，索引=internal_count + k+1
    //        assert(left < bvh.nodes.size() && "左子节点索引越界");
    //        assert(right < bvh.nodes.size() && "右子节点索引越界");
    //        auto& internal_node = bvh.nodes[i];
    //        BBox merged_bbox = bvh.nodes[left].get_bbox();
    //        merged_bbox.extend(bvh.nodes[right].get_bbox());
    //        internal_node.set_bbox(merged_bbox);
    //        internal_node.index = Index::make_inner(left);
    //    }
    //}
    


};

} // namespace bvh::v2

#endif // BVH_V2_LBVH_BUILDER_H
    