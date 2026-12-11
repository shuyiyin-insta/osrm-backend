#ifndef OSRM_CONTRACTOR_CCH_ORDER_HPP_
#define OSRM_CONTRACTOR_CCH_ORDER_HPP_

#include "util/typedefs.hpp"

#include <filesystem>
#include <span>
#include <vector>

namespace osrm::contractor::cch
{
struct Arc;

enum class OrderStrategy
{
    Lifted,
    Cut,
    CutGrouped,
    CutGroupedDirected
};

inline constexpr auto DefaultOrderStrategy = OrderStrategy::CutGroupedDirected;
inline constexpr unsigned DefaultLeafSize = 16;

// Returns original EBG node IDs in elimination order (interiors before separators).
// base_path is the dataset prefix without the .osrm suffix.
// Cut strategies require physically joining mapped turns; invalid mappings are rejected.
// CutGrouped orders left-to-right states before right-to-left states within each separator.
std::vector<NodeID> makeOrder(const std::filesystem::path &base_path,
                              NodeID node_count,
                              std::span<const Arc> arcs,
                              OrderStrategy strategy = DefaultOrderStrategy,
                              unsigned leaf_size = DefaultLeafSize);
} // namespace osrm::contractor::cch

#endif
