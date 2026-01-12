#ifndef BVH_V2_TRI_H
#define BVH_V2_TRI_H

#include "bvh/v2/vec.h"
#include "bvh/v2/ray.h"
#include "bvh/v2/bbox.h"

#include <limits>
#include <utility>
#include <optional>

namespace bvh::v2 {

template <typename T, size_t N>
struct Tri {
    Vec<T, N> p0, p1, p2;
    int material_id = 0; // 默认材质
    Tri() = default;

    /*BVH_ALWAYS_INLINE Tri(const Vec<T, N>& p0, const Vec<T, N>& p1, const Vec<T, N>& p2)
        : p0(p0), p1(p1), p2(p2)
    {}*/
    BVH_ALWAYS_INLINE Tri(const Vec<T, N>& p0, const Vec<T, N>& p1, const Vec<T, N>& p2, int material_id = 0)
        : p0(p0), p1(p1), p2(p2), material_id(material_id)
    {}

    BVH_ALWAYS_INLINE BBox<T, N> get_bbox() const { return BBox<T, N>(p0).extend(p1).extend(p2); }
    BVH_ALWAYS_INLINE Vec<T, N> get_center() const { return (p0 + p1 + p2) * static_cast<T>(1. / 3.); }
};

/// A 3d triangle, represented as two edges and a point, with an (unnormalized, left-handed) normal.
template <typename T>
struct PrecomputedTri {
    Vec<T, 3> p0, e1, e2, n;
    int material_id = 0;   // 新增材质 ID 字段

    PrecomputedTri() = default;

    // 原始构造函数
    BVH_ALWAYS_INLINE PrecomputedTri(const Vec<T, 3>& p0, const Vec<T, 3>& p1, const Vec<T, 3>& p2, int mat_id = 0)
        : p0(p0), e1(p0 - p1), e2(p2 - p0), n(cross(e1, e2)), material_id(mat_id)
    {}

    // 从 Tri 构造
    BVH_ALWAYS_INLINE PrecomputedTri(const Tri<T, 3>& triangle)
        : PrecomputedTri(triangle.p0, triangle.p1, triangle.p2, triangle.material_id)
    {}

    BVH_ALWAYS_INLINE Tri<T, 3> convert_to_tri() const { return Tri<T, 3>(p0, p0 - e1, e2 + p0, material_id); }
    BVH_ALWAYS_INLINE BBox<T, 3> get_bbox() const { return convert_to_tri().get_bbox(); }
    BVH_ALWAYS_INLINE Vec<T, 3> get_center() const { return convert_to_tri().get_center(); }
    BVH_ALWAYS_INLINE Vec<T, 3> normal() const { return normalize(n); }

    BVH_ALWAYS_INLINE std::optional<std::pair<T, T>> intersect(
        Ray<T, 3>& ray,
        T tolerance = -std::numeric_limits<T>::epsilon()) const;
};
//struct PrecomputedTri {
//    Vec<T, 3> p0, e1, e2, n;
//    //构造函数
//    PrecomputedTri() = default;
//    //带参数 边向量、边向量、法向量
//    BVH_ALWAYS_INLINE PrecomputedTri(const Vec<T, 3>& p0, const Vec<T, 3>& p1, const Vec<T, 3>& p2)
//        : p0(p0), e1(p0 - p1), e2(p2 - p0), n(cross(e1, e2))
//    {}
//
//    BVH_ALWAYS_INLINE PrecomputedTri(const Tri<T, 3>& triangle)
//        : PrecomputedTri(triangle.p0, triangle.p1, triangle.p2)
//    {}
//
//    BVH_ALWAYS_INLINE Tri<T, 3> convert_to_tri() const { return Tri<T, 3>(p0, p0 - e1, e2 + p0); }
//    BVH_ALWAYS_INLINE BBox<T, 3> get_bbox() const { return convert_to_tri().get_bbox(); }
//    BVH_ALWAYS_INLINE Vec<T, 3> get_center() const { return convert_to_tri().get_center(); }
//    BVH_ALWAYS_INLINE Vec<T, 3> normal() const {
//        return normalize(n);
//    }
//
//    /// Returns a pair containing the barycentric coordinates of the hit point if the given ray
//    /// intersects the triangle, otherwise returns nothing. The distance at which the ray intersects
//    /// the triangle is set in `ray.tmax`. The tolerance can be adjusted to account for numerical
//    /// precision issues.
//    BVH_ALWAYS_INLINE std::optional<std::pair<T, T>> intersect(
//        Ray<T, 3>& ray,
//        T tolerance = -std::numeric_limits<T>::epsilon()) const;
//};

template <typename T>
std::optional<std::pair<T, T>> PrecomputedTri<T>::intersect(Ray<T, 3>& ray, T tolerance) const {
    auto c = p0 - ray.org;
    auto r = cross(ray.dir, c);
    auto inv_det = static_cast<T>(1.) / dot(n, ray.dir);

    auto u = dot(r, e2) * inv_det;
    auto v = dot(r, e1) * inv_det;
    auto w = static_cast<T>(1.) - u - v;

    // These comparisons are designed to return false
    // when one of t, u, or v is a NaN
    if (u >= tolerance && v >= tolerance && w >= tolerance) {
        auto t = dot(n, c) * inv_det;
        if (t >= ray.tmin && t <= ray.tmax) {
            ray.tmax = t;
            return std::make_optional(std::pair<T, T> { u, v });
        }
    }

    return std::nullopt;
}

} // namespace bvh::v2

#endif



//#ifndef BVH_V2_TRI_H
//#define BVH_V2_TRI_H
//#include "bvh/v2/vec.h"
//#include "bvh/v2/ray.h"
//#include "bvh/v2/bbox.h"
//#include <limits>
//#include <utility>
//#include <optional>
//namespace bvh::v2 {
//    template <typename T, size_t N>
//    struct Tri {
//        Vec<T, N> p0, p1, p2;
//        int material_id = 0; // Ĭ�ϲ���
//        Tri() = default;
//        /*BVH_ALWAYS_INLINE Tri(const Vec<T, N>& p0, const Vec<T, N>& p1, const Vec<T, N>& p2)
//            : p0(p0), p1(p1), p2(p2)
//        {}*/
//        BVH_ALWAYS_INLINE Tri(const Vec<T, N>& p0, const Vec<T, N>& p1, const Vec<T, N>& p2, int material_id = 0)
//            : p0(p0), p1(p1), p2(p2), material_id(material_id)
//        {}
//        BVH_ALWAYS_INLINE BBox<T, N> get_bbox() const { return BBox<T, N>(p0).extend(p1).extend(p2); }
//        BVH_ALWAYS_INLINE Vec<T, N> get_center() const { return (p0 + p1 + p2) * static_cast<T>(1. / 3.); }
//    };
//    /// A 3d triangle, represented as two edges and a point, with an (unnormalized, left-handed) normal.
//    template <typename T>
//    struct PrecomputedTri {
//        Vec<T, 3> p0, e1, e2, n;
//        //���캯��
//        PrecomputedTri() = default;
//        //������ ����������������������
//        BVH_ALWAYS_INLINE PrecomputedTri(const Vec<T, 3>& p0, const Vec<T, 3>& p1, const Vec<T, 3>& p2)
//            : p0(p0), e1(p0 - p1), e2(p2 - p0), n(cross(e1, e2))
//        {}
//        BVH_ALWAYS_INLINE PrecomputedTri(const Tri<T, 3>& triangle)
//            : PrecomputedTri(triangle.p0, triangle.p1, triangle.p2)
//        {}
//        BVH_ALWAYS_INLINE Tri<T, 3> convert_to_tri() const { return Tri<T, 3>(p0, p0 - e1, e2 + p0); }
//        BVH_ALWAYS_INLINE BBox<T, 3> get_bbox() const { return convert_to_tri().get_bbox(); }
//        BVH_ALWAYS_INLINE Vec<T, 3> get_center() const { return convert_to_tri().get_center(); }
//        BVH_ALWAYS_INLINE Vec<T, 3> normal() const {
//            return normalize(n);
//        }
//        /// Returns a pair containing the barycentric coordinates of the hit point if the given ray
//        /// intersects the triangle, otherwise returns nothing. The distance at which the ray intersects
//        /// the triangle is set in `ray.tmax`. The tolerance can be adjusted to account for numerical
//        /// precision issues.
//        BVH_ALWAYS_INLINE std::optional<std::pair<T, T>> intersect(
//            Ray<T, 3>& ray,
//            T tolerance = -std::numeric_limits<T>::epsilon()) const;
//    };
//
//    template <typename T>
//    std::optional<std::pair<T, T>> PrecomputedTri<T>::intersect(Ray<T, 3>& ray, T tolerance) const {
//        auto c = p0 - ray.org;
//        auto r = cross(ray.dir, c);
//        auto inv_det = static_cast<T>(1.) / dot(n, ray.dir);
//        auto u = dot(r, e2) * inv_det;
//        auto v = dot(r, e1) * inv_det;
//        auto w = static_cast<T>(1.) - u - v;
//        // These comparisons are designed to return false
//        // when one of t, u, or v is a NaN
//        if (u >= tolerance && v >= tolerance && w >= tolerance) {
//            auto t = dot(n, c) * inv_det;
//            if (t >= ray.tmin && t <= ray.tmax) {
//                ray.tmax = t;
//                return std::make_optional(std::pair<T, T> { u, v });
//            }
//        }
//        return std::nullopt;
//    }
//} // namespace bvh::v2
//
//#endif
