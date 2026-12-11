#include "contractor/cch_order_file.hpp"

#include "storage/tar.hpp"
#include "util/exception.hpp"

#include <iterator>
#include <limits>
#include <string>

namespace osrm::contractor::cch
{
namespace
{
constexpr std::uint32_t FORMAT_VERSION = 2;
constexpr auto VERSION_ENTRY = "cch/format_version";
constexpr auto IDENTITY_ENTRY = "cch/graph_identity";
constexpr auto COUNT_ENTRY = "cch/node_count";
constexpr auto ORDER_ENTRY = "cch/order";

[[noreturn]] void fail(const std::filesystem::path &path, const std::string &message)
{
    throw util::RuntimeError(
        path.string() + ": CCH order: " + message, ErrorCode::FileIOError, SOURCE_REF);
}

void validateOrder(const std::filesystem::path &path, const std::vector<unsigned> &order)
{
    if (order.size() > std::numeric_limits<unsigned>::max())
        fail(path, "node count exceeds the supported range");

    std::vector<bool> seen(order.size(), false);
    for (const auto node : order)
    {
        if (node >= order.size())
            fail(path, "node order contains an out-of-range node");
        if (seen[node])
            fail(path, "node order is not a permutation (duplicate node)");
        seen[node] = true;
    }
}
} // namespace

void writeOrder(const std::filesystem::path &path,
                const std::vector<unsigned> &order,
                std::uint64_t graph_identity)
{
    static_assert(sizeof(unsigned) == sizeof(std::uint32_t));
    validateOrder(path, order);

    storage::tar::FileWriter writer(path, storage::tar::FileWriter::GenerateFingerprint);
    writer.WriteFrom(VERSION_ENTRY, FORMAT_VERSION);
    writer.WriteFrom(IDENTITY_ENTRY, graph_identity);
    writer.WriteFrom(COUNT_ENTRY, std::uint64_t{order.size()});
    writer.WriteFrom(ORDER_ENTRY, order.data(), order.size());
    writer.Close();
}

std::vector<unsigned> readOrder(const std::filesystem::path &path,
                                std::uint64_t expected_graph_identity,
                                unsigned expected_node_count)
{
    storage::tar::FileReader reader(path, storage::tar::FileReader::VerifyFingerprint);
    std::uint32_t version;
    reader.ReadInto(VERSION_ENTRY, version);
    if (version != FORMAT_VERSION)
        fail(path, "unsupported format version " + std::to_string(version));

    std::uint64_t graph_identity;
    reader.ReadInto(IDENTITY_ENTRY, graph_identity);
    if (graph_identity != expected_graph_identity)
        fail(path, "graph identity does not match the extract");

    std::uint64_t node_count;
    reader.ReadInto(COUNT_ENTRY, node_count);
    if (node_count != expected_node_count)
        fail(path, "node count does not match the extract");

    // Check the archive entry before allocating from the stored count.
    std::vector<storage::tar::FileReader::FileEntry> entries;
    reader.List(std::back_inserter(entries));
    const auto file_size = std::filesystem::file_size(path);
    unsigned order_entries = 0;
    for (const auto &entry : entries)
    {
        if (entry.name != ORDER_ENTRY)
            continue;
        ++order_entries;
        if (entry.size != node_count * sizeof(unsigned) || entry.offset > file_size ||
            entry.size > file_size - entry.offset)
            fail(path, "invalid or truncated order payload");
    }
    if (order_entries != 1)
        fail(path, "expected exactly one order payload");

    std::vector<unsigned> order(expected_node_count);
    reader.ReadInto(ORDER_ENTRY, order.data(), order.size());
    validateOrder(path, order);
    return order;
}
} // namespace osrm::contractor::cch
