#pragma once
#ifndef BVH_STATS_H
#define BVH_STATS_H

struct RayTraversalStats {
    int aabb_tests = 0;
    int tri_tests = 0;
};

#endif // BVH_STATS_H
