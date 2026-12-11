#ifndef OSRM_CONTRACTOR_GPU_CONTRACTOR_ABI_H
#define OSRM_CONTRACTOR_GPU_CONTRACTOR_ABI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define OSRM_GPU_CONTRACT_ABI_VERSION 1u
#define OSRM_GPU_EDGE_SHORTCUT 1u
#define OSRM_GPU_EDGE_FORWARD 2u
#define OSRM_GPU_EDGE_BACKWARD 4u

    struct OsrmGpuEdge
    {
        uint32_t source;
        uint32_t target;
        int32_t weight;
        int32_t duration;
        float distance;
        uint32_t id;
        uint32_t original_edges;
        uint32_t flags;
    };

    struct OsrmGpuOptions
    {
        uint32_t abi_version;
        uint32_t hops;
        uint32_t frontier_capacity;
        uint32_t scan_budget;
        uint64_t max_candidates;
        uint64_t max_live_edges;
        uint64_t max_output_edges;
        uint64_t max_rounds;
    };

    struct OsrmGpuResult
    {
        struct OsrmGpuEdge *edges;
        uint8_t *is_core;
        uint32_t *ranks;
        uint64_t edge_count;
        uint64_t rounds;
        uint64_t candidates;
        uint64_t witnesses;
        uint64_t retained;
        uint64_t max_live_edges;
        uint64_t observed_device_used_bytes;
        double total_seconds;
    };

    // Input/output records use native adjacency orientation. Input mirrors may repeat
    // a logical arc; the GPU canonicalizes by weight and a coherent whole-record tie.
    // Non-core input vertices must have empty adjacency. Output retains original IDs.
    // The result is published only on success; failures never run CPU search.
    int osrm_gpu_contract_v1(const struct OsrmGpuEdge *edges,
                             uint64_t edge_count,
                             uint32_t node_count,
                             const uint8_t *is_core,
                             const uint8_t *is_contractible,
                             double core_factor,
                             const struct OsrmGpuOptions *options,
                             struct OsrmGpuResult *result,
                             char *error,
                             size_t error_capacity);

    void osrm_gpu_release_v1(struct OsrmGpuResult *result);

#ifdef __cplusplus
}
#endif

#endif
