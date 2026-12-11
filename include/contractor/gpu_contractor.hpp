#ifndef OSRM_CONTRACTOR_GPU_CONTRACTOR_HPP
#define OSRM_CONTRACTOR_GPU_CONTRACTOR_HPP

#include "contractor/gpu_staging_graph.hpp"
#include "contractor/graph_contractor.hpp"

#include <cstddef>
#include <utility>
#include <vector>

namespace osrm::contractor::gpu
{
bool isEnabled();
std::size_t outputEdgeLimit();
GraphAndFilter contractExcludableGraph(ContractorGraph contractor_graph,
                                       const std::vector<std::vector<bool>> &filters);
std::vector<bool> contractGraph(StagingGraph &graph,
                                std::vector<bool> is_core,
                                std::vector<bool> is_contractible,
                                double core_factor = 1.0);
inline auto contractGraph(StagingGraph &graph, double core_factor = 1.0)
{ return contractGraph(graph, {}, {}, core_factor); }
inline auto
contractGraph(StagingGraph &graph, std::vector<bool> is_contractible, double core_factor = 1.0)
{ return contractGraph(graph, {}, std::move(is_contractible), core_factor); }
} // namespace osrm::contractor::gpu

#endif
