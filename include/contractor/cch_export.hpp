#ifndef OSRM_CONTRACTOR_CCH_EXPORT_HPP
#define OSRM_CONTRACTOR_CCH_EXPORT_HPP

#include "contractor/cch_graph.hpp"
#include "contractor/contracted_metric.hpp"
#include "extractor/edge_based_edge.hpp"

#include <optional>
#include <span>
#include <vector>

namespace osrm::contractor::cch
{
struct ExportResult
{
    contractor::ContractedMetric Metric;
    double CustomizeSeconds = 0;
    double WitnessSeconds = 0;
    double PackSeconds = 0;
};

std::optional<ExportResult> exportNativeCH(Topology topology,
                                           std::span<const Arc> arcs,
                                           std::span<const extractor::EdgeBasedEdge> records,
                                           std::span<const EdgeID> turn_mapping,
                                           const std::vector<std::vector<bool>> &filters);
} // namespace osrm::contractor::cch

#endif
