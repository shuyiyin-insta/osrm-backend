#ifndef OSRM_CONTRACTOR_CCH_LEAF_ORDER_HPP_
#define OSRM_CONTRACTOR_CCH_LEAF_ORDER_HPP_

#include "util/typedefs.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace osrm::contractor::cch
{
struct Arc;

// Topology-only directed-fill heuristic inside terminal leaves; halo and separators stay fixed.
// Leaves touching earlier external nodes, or exceeding the local budget, are unchanged.
void refineDirectedLeafOrder(std::vector<NodeID> &order,
                             std::span<const BisectionID> bucket,
                             std::span<const std::uint8_t> depth,
                             std::span<const Arc> arcs);

} // namespace osrm::contractor::cch

#endif
