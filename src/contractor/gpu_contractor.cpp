#include "contractor/gpu_contractor.hpp"

#include "contractor/gpu_contractor_abi.h"
#include "util/exception.hpp"
#include "util/log.hpp"

#include <tbb/parallel_sort.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <dlfcn.h>
#endif

namespace osrm::contractor::gpu
{
namespace
{
std::uint64_t readOption(const char *name, const std::uint64_t fallback)
{
    const char *value = std::getenv(name);
    if (!value)
        return fallback;
    const std::string text(value);
    std::uint64_t parsed = 0;
    const auto result = std::from_chars(text.data(), text.data() + text.size(), parsed);
    if (result.ec != std::errc{} || result.ptr != text.data() + text.size() || parsed == 0)
        throw util::exception(std::string("Invalid positive GPU option: ") + name);
    return parsed;
}

#if defined(__unix__) || defined(__APPLE__)
std::uint32_t readSmallOption(const char *name, const std::uint32_t fallback)
{
    const auto value = readOption(name, fallback);
    if (value > std::numeric_limits<std::uint32_t>::max())
        throw util::exception(std::string("GPU option exceeds uint32: ") + name);
    return static_cast<std::uint32_t>(value);
}

class GpuLibrary
{
  public:
    explicit GpuLibrary(const char *path)
    {
        m_handle = dlopen(path, RTLD_NOW | RTLD_LOCAL);
        if (!m_handle)
            throw util::exception(std::string("Cannot load GPU contractor: ") + dlerror());
        m_contract = reinterpret_cast<decltype(&osrm_gpu_contract_v1)>(
            dlsym(m_handle, "osrm_gpu_contract_v1"));
        m_release = reinterpret_cast<decltype(&osrm_gpu_release_v1)>(
            dlsym(m_handle, "osrm_gpu_release_v1"));
        if (!m_contract || !m_release)
        {
            dlclose(m_handle);
            m_handle = nullptr;
            throw util::exception("GPU contractor has no compatible v1 ABI");
        }
    }
    GpuLibrary(const GpuLibrary &) = delete;
    GpuLibrary &operator=(const GpuLibrary &) = delete;
    ~GpuLibrary()
    {
        if (m_handle)
        {
            m_release(&Result);
            dlclose(m_handle);
        }
    }
    int run(const std::vector<OsrmGpuEdge> &edges,
            const std::uint32_t node_count,
            const std::vector<std::uint8_t> &core,
            const std::vector<std::uint8_t> &contractible,
            const double core_factor,
            const OsrmGpuOptions &options,
            char *error,
            const std::size_t error_capacity)
    {
        return m_contract(edges.data(),
                          edges.size(),
                          node_count,
                          core.data(),
                          contractible.data(),
                          core_factor,
                          &options,
                          &Result,
                          error,
                          error_capacity);
    }
    OsrmGpuResult Result{};

  private:
    void *m_handle = nullptr;
    decltype(&osrm_gpu_contract_v1) m_contract = nullptr;
    decltype(&osrm_gpu_release_v1) m_release = nullptr;
};
#endif
} // namespace

bool isEnabled()
{
    const char *path = std::getenv("OSRM_CONTRACT_GPU_LIBRARY");
    if (!path)
        return false;
#if !defined(__unix__) && !defined(__APPLE__)
    throw util::exception("GPU contraction requires a POSIX dynamic loader");
#endif
    if (!*path || !std::filesystem::path(path).is_absolute())
        throw util::exception("OSRM_CONTRACT_GPU_LIBRARY must be a nonempty absolute path");
    return true;
}

std::size_t outputEdgeLimit()
{
    return static_cast<std::size_t>(std::min<std::uint64_t>(
        readOption("OSRM_CONTRACT_GPU_MAX_OUTPUT_EDGES", 256 * 1024 * 1024), EDGE_LIST_LIMIT - 1));
}

std::vector<bool> contractGraph([[maybe_unused]] StagingGraph &graph,
                                [[maybe_unused]] std::vector<bool> is_core,
                                [[maybe_unused]] std::vector<bool> is_contractible,
                                [[maybe_unused]] const double core_factor)
{
#if defined(__unix__) || defined(__APPLE__)
    if (!isEnabled())
        throw util::exception("GPU contractor explicitly requested without a library");
    const auto node_count = graph.GetNumberOfNodes();
    if (node_count >= (std::uint32_t{1} << 31) || !std::isfinite(core_factor) || core_factor < 0 ||
        core_factor > 1)
        throw util::exception("GPU contractor node count or core factor is not representable");
    if (is_core.empty())
        is_core.resize(node_count, true);
    if (is_contractible.empty())
        is_contractible.resize(node_count, true);
    if (is_core.size() != node_count || is_contractible.size() != node_count)
        throw util::exception("GPU contractor node-mask size mismatch");
    std::vector<std::uint8_t> core(node_count), contractible(node_count);
    std::vector<OsrmGpuEdge> input;
    input.reserve(graph.GetNumberOfEdges());
    for (NodeID node = 0; node < node_count; ++node)
    {
        core[node] = is_core[node];
        contractible[node] = is_contractible[node];
        for (const auto edge : graph.GetAdjacentEdgeRange(node))
        {
            const auto &data = graph.GetEdgeData(edge);
            input.push_back({node,
                             graph.GetTarget(edge),
                             from_alias<std::int32_t>(data.weight),
                             from_alias<std::int32_t>(data.duration),
                             from_alias<float>(data.distance),
                             data.id,
                             data.originalEdges,
                             (data.shortcut ? OSRM_GPU_EDGE_SHORTCUT : 0u) |
                                 (data.forward ? OSRM_GPU_EDGE_FORWARD : 0u) |
                                 (data.backward ? OSRM_GPU_EDGE_BACKWARD : 0u)});
        }
    }
    const OsrmGpuOptions options{
        OSRM_GPU_CONTRACT_ABI_VERSION,
        readSmallOption("OSRM_CONTRACT_GPU_HOPS", 3),
        readSmallOption("OSRM_CONTRACT_GPU_CAPACITY", 128),
        readSmallOption("OSRM_CONTRACT_GPU_SCAN_BUDGET", 4096),
        readOption("OSRM_CONTRACT_GPU_MAX_CANDIDATES", 8 * 1024 * 1024),
        readOption("OSRM_CONTRACT_GPU_MAX_LIVE_EDGES", 128 * 1024 * 1024),
        readOption("OSRM_CONTRACT_GPU_MAX_OUTPUT_EDGES", 256 * 1024 * 1024),
        readOption("OSRM_CONTRACT_GPU_MAX_ROUNDS", 1000000)};
    GpuLibrary library(std::getenv("OSRM_CONTRACT_GPU_LIBRARY"));
    char error[4096]{};
    const auto status = library.run(
        input, node_count, core, contractible, core_factor, options, error, sizeof(error));
    error[sizeof(error) - 1] = '\0';
    if (status != 0)
        throw util::exception(std::string("GPU contraction failed without CPU fallback: ") + error);
    const auto &result = library.Result;
    if ((result.edge_count && !result.edges) ||
        (node_count && (!result.is_core || !result.ranks)) ||
        result.edge_count > options.max_output_edges || result.edge_count >= EDGE_LIST_LIMIT)
        throw util::exception("GPU contractor returned an invalid result shape");
    std::vector<ContractorEdge> output;
    output.reserve(result.edge_count);
    for (std::uint64_t i = 0; i < result.edge_count; ++i)
    {
        const auto &edge = result.edges[i];
        if (edge.source >= node_count || edge.target >= node_count || edge.weight <= 0 ||
            edge.weight >= std::numeric_limits<std::int32_t>::max() || edge.duration < 0 ||
            edge.duration >= (std::int32_t{1} << 29) || !std::isfinite(edge.distance) ||
            edge.distance < 0 ||
            edge.id >= static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()) ||
            (edge.flags & ~7u) || !(edge.flags & 6u) || edge.original_edges == 0 ||
            edge.original_edges >= (std::uint32_t{1} << 29) ||
            ((edge.flags & OSRM_GPU_EDGE_SHORTCUT) && edge.id >= node_count))
            throw util::exception("GPU contractor returned an unrepresentable native edge");
        output.emplace_back(edge.source,
                            edge.target,
                            EdgeWeight{edge.weight},
                            EdgeDuration{edge.duration},
                            EdgeDistance{edge.distance},
                            edge.original_edges,
                            edge.id,
                            (edge.flags & OSRM_GPU_EDGE_SHORTCUT) != 0,
                            (edge.flags & OSRM_GPU_EDGE_FORWARD) != 0,
                            (edge.flags & OSRM_GPU_EDGE_BACKWARD) != 0);
    }
    for (NodeID node = 0; node < node_count; ++node)
    {
        if (result.is_core[node] > 1 || (!core[node] && result.is_core[node]) ||
            (!contractible[node] && result.is_core[node] != core[node]))
            throw util::exception("GPU contractor changed an ineligible node's core state");
        is_core[node] = result.is_core[node] != 0;
    }
    tbb::parallel_sort(output);
    graph = StagingGraph{node_count, output};
    util::Log() << "GPU contractor v1: rounds=" << result.rounds
                << " candidates=" << result.candidates << " witnesses=" << result.witnesses
                << " retained=" << result.retained << " output_edges=" << result.edge_count
                << " max_live_logical_edges=" << result.max_live_edges
                << " observed_device_used_bytes=" << result.observed_device_used_bytes
                << " plugin_seconds=" << result.total_seconds << " cpu_searches=0";
    return is_core;
#else
    throw util::exception("GPU contraction requires a POSIX dynamic loader");
#endif
}
} // namespace osrm::contractor::gpu
