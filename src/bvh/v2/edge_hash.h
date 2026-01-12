#pragma once
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <stack>
#include <utility>
#include <functional>
struct EdgeHash {
    std::size_t operator()(const Edge& e) const {
        std::hash<float> h;
        return h(e.first[0]) ^ (h(e.first[1]) << 1) ^ (h(e.first[2]) << 2)
            ^ (h(e.second[0]) << 3) ^ (h(e.second[1]) << 4) ^ (h(e.second[2]) << 5);
    }
};
