#pragma once
#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
#include "bvh/v2/bvh.h"

namespace bvh::v2 {

    template<typename Scalar>
    inline Scalar compute_overlap_volume(const BBox<Scalar, 3>& a, const BBox<Scalar, 3>& b) {
        Scalar x = std::max(Scalar(0), std::min(a.max[0], b.max[0]) - std::max(a.min[0], b.min[0]));
        Scalar y = std::max(Scalar(0), std::min(a.max[1], b.max[1]) - std::max(a.min[1], b.min[1]));
        Scalar z = std::max(Scalar(0), std::min(a.max[2], b.max[2]) - std::max(a.min[2], b.min[2]));
        return x * y * z;
    }

    template<typename Node>
    float compute_overlap_volume(const bvh::v2::BBox<typename Node::Scalar, Node::dimension>& a,
        const bvh::v2::BBox<typename Node::Scalar, Node::dimension>& b) {
        if (!a.overlaps(b))
            return 0.0f;

        auto min_corner = bvh::v2::Vec<typename Node::Scalar, Node::dimension>::generate([&](size_t i) {
            return std::max(a.min[i], b.min[i]);
            });

        auto max_corner = bvh::v2::Vec<typename Node::Scalar, Node::dimension>::generate([&](size_t i) {
            return std::min(a.max[i], b.max[i]);
            });

        auto diff = max_corner - min_corner;

        typename Node::Scalar vol = 1;
        for (size_t i = 0; i < Node::dimension; ++i) {
            if (diff[i] < 0)
                return 0.0f;
            vol *= diff[i];
        }
        return vol;
    }

    template<typename Node>
    float compute_bvh_overlap(const std::vector<Node>& nodes, size_t idx = 0) {
        const Node& node = nodes[idx];
        if (node.is_leaf()) {
            return 0.0f;  // 叶子节点没有子节点重叠
        }

        size_t left_idx = node.index.first_id();
        size_t right_idx = left_idx + 1;

        float left_overlap = compute_bvh_overlap(nodes, left_idx);
        float right_overlap = compute_bvh_overlap(nodes, right_idx);

        float cross_overlap = 0.0f;
        auto left_bbox = nodes[left_idx].get_bbox();
        auto right_bbox = nodes[right_idx].get_bbox();
        if (left_bbox.overlaps(right_bbox)) {
            cross_overlap = compute_overlap_volume<Node>(left_bbox, right_bbox);
        }

        return left_overlap + right_overlap + cross_overlap;
    }

} // namespace bvh::v2
