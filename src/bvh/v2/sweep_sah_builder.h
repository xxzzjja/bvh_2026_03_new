#ifndef BVH_V2_SWEEP_SAH_BUILDER_H
#define BVH_V2_SWEEP_SAH_BUILDER_H

#include "bvh/v2/top_down_sah_builder.h"
#include <stack>
#include <tuple>
#include <algorithm>
#include <optional>
#include <numeric>
#include <cassert>
namespace bvh::v2 {

/// Single-threaded top-down builder that partitions primitives based on the Surface
/// Area Heuristic (SAH). Primitives are only sorted once along each axis.
template <typename Node>
class SweepSahBuilder : public TopDownSahBuilder<Node> {
    using typename TopDownSahBuilder<Node>::Scalar;
    using typename TopDownSahBuilder<Node>::Vec;
    using typename TopDownSahBuilder<Node>::BBox;

    using TopDownSahBuilder<Node>::build;
    using TopDownSahBuilder<Node>::config_;
    using TopDownSahBuilder<Node>::bboxes_;
    using TopDownSahBuilder<Node>::centers_;

public:
    using typename TopDownSahBuilder<Node>::Config;
    static size_t sweep_right_counter;
    static size_t sweep_left_counter;
    BVH_ALWAYS_INLINE static Bvh<Node> build(
        std::span<const BBox> bboxes,
        std::span<const Vec> centers,
        const Config& config = {})
    {
        return SweepSahBuilder(bboxes, centers, config).build();
    }

protected:
    struct Split {
        size_t pos;
        Scalar cost;
        size_t axis;
    };

    std::vector<bool> marks_;
    std::vector<Scalar> accum_;
    std::vector<size_t> prim_ids_[Node::dimension];


    BVH_ALWAYS_INLINE SweepSahBuilder(
        std::span<const BBox> bboxes,
        std::span<const Vec> centers,
        const Config& config)
        : TopDownSahBuilder<Node>(bboxes, centers, config)
    {
        marks_.resize(bboxes.size());
        accum_.resize(bboxes.size());
        for (size_t axis = 0; axis < Node::dimension; ++axis) {
            prim_ids_[axis].resize(bboxes.size());
            std::iota(prim_ids_[axis].begin(), prim_ids_[axis].end(), 0);
            std::sort(prim_ids_[axis].begin(), prim_ids_[axis].end(), [&] (size_t i, size_t j) {
                return centers[i][axis] < centers[j][axis];
            });
        }
    }

    std::vector<size_t>& get_prim_ids() override { return prim_ids_[0]; }

    void find_best_split(size_t axis, size_t begin, size_t end, Split& best_split) {
        size_t first_right = begin;

        // Sweep from the right to the left, computing the partial SAH cost
        auto right_bbox = BBox::make_empty();
        for (size_t i = end - 1; i > begin;) {
            static constexpr size_t chunk_size = 32;
            size_t next = i - std::min(i - begin, chunk_size);
            auto right_cost = static_cast<Scalar>(0.);
            for (; i > next; --i) {
                right_bbox.extend(bboxes_[prim_ids_[axis][i]]);
                accum_[i] = right_cost = config_.sah.get_leaf_cost(i, end, right_bbox);
                sweep_right_counter++;
            }
            // Every `chunk_size` elements, check that we are not above the maximum cost
            if (right_cost > best_split.cost) {
                first_right = i;
                break;
            }
        }

        // Sweep from the left to the right, computing the full cost
        auto left_bbox = BBox::make_empty();
        for (size_t i = begin; i < first_right; ++i)
            left_bbox.extend(bboxes_[prim_ids_[axis][i]]);
        for (size_t i = first_right; i < end - 1; ++i) {
            left_bbox.extend(bboxes_[prim_ids_[axis][i]]);
            auto left_cost = config_.sah.get_leaf_cost(begin, i + 1, left_bbox);
            auto cost = left_cost + accum_[i + 1];
            sweep_left_counter++;
            if (cost < best_split.cost)
                best_split = Split { i + 1, cost, axis };
            else if (left_cost > best_split.cost)
                break;
        }
    }
    void find_best_split_binned(size_t axis, size_t begin, size_t end, Split& best_split) {
        constexpr int bins_count = 16;  // 分箱数量，可调

        if (end <= begin + 1) return; // 一个三角形没法划分

        // 1. 计算当前区间的包围盒范围
        Vec min_coord = centers_[prim_ids_[axis][begin]];
        Vec max_coord = min_coord;
        for (size_t i = begin + 1; i < end; ++i) {
            auto& c = centers_[prim_ids_[axis][i]];
            for (int d = 0; d < Node::dimension; ++d) {
                if (c[d] < min_coord[d]) min_coord[d] = c[d];
                if (c[d] > max_coord[d]) max_coord[d] = c[d];
            }
        }
        float min_c = min_coord[axis];
        float max_c = max_coord[axis];
        if (max_c - min_c < 1e-5f) return; // 几乎重合，不能划分

        // 2. 定义一个 Bin 结构
        struct Bin {
            BBox bbox;
            int count = 0;
            Bin() : bbox(BBox::make_empty()), count(0) {}
        };

        std::vector<Bin> bins(bins_count);

        float bin_size = (max_c - min_c) / bins_count;

        // 3. 将三角形放进对应 bin，统计包围盒和数量
        for (size_t i = begin; i < end; ++i) {
            size_t prim_id = prim_ids_[axis][i];
            float center_c = centers_[prim_id][axis];
            int bin_idx = std::min(int((center_c - min_c) / bin_size), bins_count - 1);
            bins[bin_idx].count++;
            bins[bin_idx].bbox.extend(bboxes_[prim_id]);
        }

        // 4. 计算 prefix 的包围盒和数量
        std::vector<BBox> prefix_bbox(bins_count);
        std::vector<int> prefix_count(bins_count);
        BBox cur_bbox = bins[0].bbox;
        int cur_count = bins[0].count;
        prefix_bbox[0] = cur_bbox;
        prefix_count[0] = cur_count;
        for (int i = 1; i < bins_count; ++i) {
            cur_bbox.extend(bins[i].bbox);
            cur_count += bins[i].count;
            prefix_bbox[i] = cur_bbox;
            prefix_count[i] = cur_count;
        }

        // 5. 计算 suffix 的包围盒和数量
        std::vector<BBox> suffix_bbox(bins_count);
        std::vector<int> suffix_count(bins_count);
        cur_bbox = bins[bins_count - 1].bbox;
        cur_count = bins[bins_count - 1].count;
        suffix_bbox[bins_count - 1] = cur_bbox;
        suffix_count[bins_count - 1] = cur_count;
        for (int i = bins_count - 2; i >= 0; --i) {
            cur_bbox.extend(bins[i].bbox);
            cur_count += bins[i].count;
            suffix_bbox[i] = cur_bbox;
            suffix_count[i] = cur_count;
        }

        // 6. 计算当前节点包围盒面积
        float total_area = this->compute_bbox(begin, end).surface_area();

        // 7. 遍历每个 bin 分割点，计算 SAH 代价，找最优
        for (int i = 0; i < bins_count - 1; ++i) {
            if (prefix_count[i] == 0 || suffix_count[i + 1] == 0) continue;

            float cost = (prefix_count[i] * prefix_bbox[i].surface_area() +
                suffix_count[i + 1] * suffix_bbox[i + 1].surface_area()) / total_area;

            if (cost < best_split.cost) {
                // 计算全局 split 位置索引（bin 转 prim_id 索引需要在 try_split 里调整）
                // 这里记录 axis 和分割 bin 索引，实际 prim_ids 的划分在 try_split
                best_split.cost = cost;
                best_split.axis = axis;
                best_split.pos = begin;  // pos 这里先占位，后面在 try_split 细分
                best_split.pos = size_t(i); // 传递 bin 索引，用于 try_split 判断
            }
        }
    }

    BVH_ALWAYS_INLINE void mark_primitives(size_t axis, size_t begin, size_t split_pos, size_t end) {
        for (size_t i = begin; i < split_pos; ++i) marks_[prim_ids_[axis][i]] = true;
        for (size_t i = split_pos; i < end; ++i)   marks_[prim_ids_[axis][i]] = false;
    }
    
    std::optional<size_t> try_split(const BBox& bbox, size_t begin, size_t end) override {
        // Find the best split over all axes
        auto leaf_cost = config_.sah.get_non_split_cost(begin, end, bbox);
        auto best_split = Split { (begin + end + 1) / 2, leaf_cost, 0 };
        for (size_t axis = 0; axis < Node::dimension; ++axis)
            find_best_split(axis, begin, end, best_split);
        // Make sure that the split is good before proceeding with it
        if (best_split.cost >= leaf_cost) {
            if (end - begin <= config_.max_leaf_size)
                return std::nullopt;

            // If the number of primitives is too high, fallback on a split at the
            // median on the largest axis.
            best_split.pos = (begin + end + 1) / 2;
            best_split.axis = bbox.get_diagonal().get_largest_axis();
        }

        // Partition primitives (keeping the order intact so that the next recursive calls do not
        // need to sort primitives again).
        mark_primitives(best_split.axis, begin, best_split.pos, end);
        for (size_t axis = 0; axis < Node::dimension; ++axis) {
            if (axis == best_split.axis)
                continue;
            std::stable_partition(
                prim_ids_[axis].begin() + begin,
                prim_ids_[axis].begin() + end,
                [&] (size_t i) { return marks_[i]; });
        }
        return std::make_optional(best_split.pos);
    }
};

template<typename Node>
size_t SweepSahBuilder<Node>::sweep_right_counter = 0;

template<typename Node>
size_t SweepSahBuilder<Node>::sweep_left_counter = 0;

} // namespace bvh::v2

#endif
