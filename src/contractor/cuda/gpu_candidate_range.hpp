#ifndef OSRM_GPU_RESEARCH_CANDIDATE_RANGE_HPP
#define OSRM_GPU_RESEARCH_CANDIDATE_RANGE_HPP
#include <cstdint>
#if defined(__CUDACC__)
#define OSRM_GPU_RANGE_HD __host__ __device__
#else
#define OSRM_GPU_RANGE_HD
#endif
namespace osrm_gpu_research
{
// Preconditions: offsets[0..n] is nondecreasing, ordinal < offsets[n].
// Duplicate prefixes belong to zero-product centers and are skipped by upper_bound.
OSRM_GPU_RANGE_HD inline std::uint32_t
candidateCenter(const std::uint64_t *offsets, std::uint32_t n, std::uint64_t ordinal)
{
    std::uint64_t low = 0, high = std::uint64_t(n) + 1;
    while (low < high)
    {
        const std::uint64_t middle = low + (high - low) / 2;
        if (offsets[middle] <= ordinal)
            low = middle + 1;
        else
            high = middle;
    }
    return std::uint32_t(low - 1);
}
// Preconditions: base <= total, capacity > 0. Subtraction avoids overflowing
// base+capacity even when total approaches the uint64 representational limit.
OSRM_GPU_RANGE_HD inline std::uint64_t
candidateTileSize(std::uint64_t total, std::uint64_t base, std::uint64_t capacity)
{
    const std::uint64_t left = total - base;
    return left < capacity ? left : capacity;
}
} // namespace osrm_gpu_research
#undef OSRM_GPU_RANGE_HD
#endif
