#ifndef BVH_V2_INDEX_H
#define BVH_V2_INDEX_H

#include "bvh/v2/utils.h"

#include <cassert>
#include <cstddef>
#include<iostream>
namespace bvh::v2 {

/// Packed index data structure. This index can either refer to a range of primitives for a BVH
/// leaf, or to the children of a BVH node. In either case, the index corresponds to a contiguous
/// range, which means that:
///
/// - For leaves, primitives in a BVH node should be accessed via:
///
///     size_t begin = index.first_id();
///     size_t end   = begin + index.prim_count();
///     for (size_t i = begin; i < end; ++i) {
///         size_t prim_id = bvh.prim_ids[i];
///         // ...
///     }
///
///   Note that for efficiency, reordering the original data to avoid the indirection via
///   `bvh.prim_ids` is preferable.
///
/// - For inner nodes, children should be accessed via:
///
///   auto& left_child = bvh.nodes[index.first_id()];
///   auto& right_child = bvh.nodes[index.first_id() + 1];
///
template <size_t Bits, size_t PrimCountBits>
struct Index {
    using Type = UnsignedIntType<Bits>;

    static constexpr size_t bits = Bits;
    static constexpr size_t prim_count_bits = PrimCountBits;
    /*static constexpr size_t prim_count_bits = 4;*/
    static constexpr Type max_prim_count = make_bitmask<Type>(prim_count_bits);
    static constexpr Type max_first_id   = make_bitmask<Type>(bits - prim_count_bits);

    static_assert(PrimCountBits < Bits);
    //static constexpr size_t prim_count_bits = 4;
    static constexpr Type prim_count_mask = (1 << 4) - 1; // 0b1111（低位4位掩码）
    static constexpr Type inner_mask = ~prim_count_mask; // 高位掩码（清除低位4位）

    Type value;

    Index() = default;
    explicit Index(Type value) : value(value) {}

    bool operator == (const Index&) const = default;
    bool operator != (const Index&) const = default;

    BVH_ALWAYS_INLINE Type first_id() const { return value >> prim_count_bits; }
    //Type first_id() const {
    //    // 解码规则：先清除低位4位，再右移4位
    //    Type masked_value = value & inner_mask; // 48 & ~15 = 48（清除低位后仍为48）
    //    Type left_child = masked_value >> prim_count_bits; // 48 >> 4 = 3（正确提取）
    //    std::cout << "解码：value=" << value << " → masked=" << masked_value << " → left_child=" << left_child << "\n";
    //    return left_child;
    //}
    BVH_ALWAYS_INLINE Type prim_count() const { return value & max_prim_count; }
    BVH_ALWAYS_INLINE bool is_leaf() const { return prim_count() != 0; }
    BVH_ALWAYS_INLINE bool is_inner() const { return !is_leaf(); }

    BVH_ALWAYS_INLINE void set_first_id(size_t first_id) {
        *this = Index { first_id, prim_count() };
    }

    BVH_ALWAYS_INLINE void set_prim_count(size_t prim_count) {
        *this = Index { first_id(), prim_count };
    }

    static BVH_ALWAYS_INLINE Index make_leaf(size_t first_prim, size_t prim_count) {
        assert(prim_count != 0);
        return Index { first_prim, prim_count };
    }

    static BVH_ALWAYS_INLINE Index make_inner(size_t first_child) {
        return Index { first_child, 0 };
    }
    /// 新增：双参数版本的make_inner，显式存储左右子节点索引
    /// 注意：右子节点索引存储在左子节点的高位（需要确保Bits足够存储两个索引）
    static BVH_ALWAYS_INLINE Index make_inner(size_t left_child, size_t right_child) {
        constexpr size_t child_bits = Bits - PrimCountBits;
        constexpr size_t max_child = (1ULL << (child_bits / 2)) - 1; // 每个子节点的最大索引
        constexpr size_t max_packed = (max_child << (child_bits / 2)) | max_child; // 最大打包值

        // 提前检查子节点索引是否超出范围
        assert(left_child <= max_child && "Left child index too large");
        assert(right_child <= max_child && "Right child index too large");
        assert(max_packed <= max_first_id && "Packed index exceeds max_first_id");

        size_t packed = (right_child << (child_bits / 2)) | left_child;
        return Index{ packed, 0 };
    }

    /// 新增：获取右子节点索引（与双参数make_inner配套）
    BVH_ALWAYS_INLINE size_t right_child() const {
        constexpr size_t child_bits = Bits - PrimCountBits;
        return (first_id() >> child_bits) & ((1ULL << child_bits) - 1);
    }

    /// 原有获取左子节点索引的方法（保持不变，现在专指左子节点）
    BVH_ALWAYS_INLINE size_t left_child() const {
        constexpr size_t child_bits = Bits - PrimCountBits;
        return first_id() & ((1ULL << child_bits) - 1);
    }

private:
    explicit Index(size_t first_id, size_t prim_count)
        : Index(
            (static_cast<Type>(first_id) << prim_count_bits) |
            (static_cast<Type>(prim_count) & max_prim_count))
    {
        assert(first_id   <= static_cast<size_t>(max_first_id));
        assert(prim_count <= static_cast<size_t>(max_prim_count));
    }
};

} // namespace bvh::v2

#endif
