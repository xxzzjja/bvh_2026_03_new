#pragma once
#include <bvh/v2/bvh.h>
#include <bvh/v2/vec.h>
#include <bvh/v2/ray.h>
#include <bvh/v2/node.h>
#include <bvh/v2/default_builder.h>
#include <bvh/v2/thread_pool.h>
#include <bvh/v2/executor.h>
#include <bvh/v2/stack.h>
#include <bvh/v2/tri.h>
#include <bvh/v2/sweep_sah_builder.h>
#include "bvh/v2/bvh_stats.h"
#include "bvh/v2/bvh_overlap_eval.h"
#include "bvh/v2/lbvh.h"
#include <chrono>  // 用于时间测量
#include <iostream>
#include <sstream>
#include <iomanip>
#include <random>
#include <thread>
#include <mutex>
#include <algorithm>
#include <complex>
#include <cmath>
#include <fstream>
using Scalar = float;
using Vec3 = bvh::v2::Vec<Scalar, 3>;//3是维度
using BBox = bvh::v2::BBox<Scalar, 3>;
using Tri = bvh::v2::Tri<Scalar, 3>;
using Node = bvh::v2::Node<Scalar, 3>;
using Bvh = bvh::v2::Bvh<Node>;
using Ray = bvh::v2::Ray<Scalar, 3>;
using Bvh = bvh::v2::Bvh<Node>;
using PrecomputedTri = bvh::v2::PrecomputedTri<Scalar>;
using MyNode = bvh::v2::Node<float, 3>;
using MyBuilder = bvh::v2::SweepSahBuilder<MyNode>;
using complexf = std::complex<float>;
struct ReceiverHit {
    float time;    // ms
    float energy;  // 单位归一化
    size_t bounce; // reflection times
    float freq;    // Hz
    size_t ray_id;    // rat ID
    Vec3   hit_point; // hit point
};
struct WorkerContext {
    const std::vector<Ray>& rays;
    const std::vector<PrecomputedTri>& precomputed_tris;
    bool should_permute;
    Vec3 receiver_pos;
    float receiver_radius;
    const std::vector<float>& freqs;
    float reflection_coeff;
    float c; // 光速
    std::atomic<size_t>& total_aabb_tests;
    std::atomic<size_t>& total_tri_tests;
    std::atomic<size_t>& hit_count;
    std::vector<ReceiverHit>& receiver_hits;
    std::mutex& hit_mutex;
};