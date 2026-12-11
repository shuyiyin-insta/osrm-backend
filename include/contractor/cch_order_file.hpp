#ifndef OSRM_CONTRACTOR_CCH_ORDER_FILE_HPP
#define OSRM_CONTRACTOR_CCH_ORDER_FILE_HPP

#include <cstdint>
#include <filesystem>
#include <vector>

namespace osrm::contractor::cch
{
void writeOrder(const std::filesystem::path &path,
                const std::vector<unsigned> &order,
                std::uint64_t graph_identity);

std::vector<unsigned> readOrder(const std::filesystem::path &path,
                                std::uint64_t expected_graph_identity,
                                unsigned expected_node_count);
} // namespace osrm::contractor::cch

#endif
