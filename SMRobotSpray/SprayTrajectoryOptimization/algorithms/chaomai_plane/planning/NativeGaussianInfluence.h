#pragma once
#include <array>
#include <atomic>
#include <functional>
#include <vector>
namespace native_gaussian {
struct Influence {int sample; double rate; bool active;};
using Influences=std::vector<std::vector<Influence>>;
// Same Gaussian/efficiency/occlusion equations and mm units as predict_row.
// Rate is mm/second, before time-dependent heat history correction.
Influences buildInfluences(const double* triangles,int triangleCount,
    const double* positions,const double* normals,int vertexCount,
    const double* samples,int sampleCount,const double* parameters,int threads,
    const std::atomic_bool& cancelled,const std::function<void(int,int)>& progress);
}
