#include "contractor/contracted_edge_container.hpp"
#include "contractor/gpu_contractor.hpp"
#include "contractor/gpu_staging_graph.hpp"
#include "contractor/graph_contractor_adaptors.hpp"
#include "extractor/edge_based_edge.hpp"

#include <boost/test/unit_test.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>
#include <vector>

namespace osrm::contractor
{
namespace
{
static_assert(std::is_nothrow_default_constructible_v<gpu::StagingGraph>);
static_assert(std::is_nothrow_move_constructible_v<gpu::StagingGraph>);
static_assert(std::is_nothrow_move_assignable_v<gpu::StagingGraph>);
static_assert(std::is_same_v<gpu::StagingGraph::EdgeIterator, std::uint32_t>);
static_assert(std::is_same_v<decltype(std::declval<gpu::StagingGraph &>().GetEdgeData(0)),
                             const ContractorEdgeData &>);

std::vector<ContractorEdge> stagingRecords()
{
    return {{0, 0, ContractorEdgeData{{9}, {2}, {40.25f}, 1, 90, false, true, false}},
            {0, 2, ContractorEdgeData{{9}, {2}, {40.5f}, 1, 71, false, true, false}},
            {0, 2, ContractorEdgeData{{3}, {8}, {90.75f}, 1, 72, false, false, true}},
            {0, 2, ContractorEdgeData{{5}, {4}, {12.5f}, 2, 4, true, true, true}},
            {0, 6, ContractorEdgeData{{7}, {6}, {1.25f}, 3, 2, true, false, true}},
            {2, 0, ContractorEdgeData{{9}, {2}, {40.5f}, 1, 71, false, false, true}},
            {2, 2, ContractorEdgeData{{8}, {10}, {11.25f}, 7, 2, true, false, true}},
            {2, 4, ContractorEdgeData{{6}, {11}, {17.5f}, (1u << 29) - 1, 3, true, true, false}},
            {4, 2, ContractorEdgeData{{6}, {11}, {17.5f}, 1, 24, false, false, true}},
            {4, 6, ContractorEdgeData{{4}, {12}, {20.25f}, 1, 46, false, true, true}},
            {6, 0, ContractorEdgeData{{7}, {6}, {1.25f}, 3, 2, true, true, false}},
            {6, 6, ContractorEdgeData{{2}, {9}, {15.75f}, 1, 66, false, true, true}}};
}

void checkPayload(const ContractorEdgeData &actual, const ContractorEdgeData &expected)
{
    BOOST_CHECK(actual.weight == expected.weight);
    BOOST_CHECK(actual.duration == expected.duration);
    BOOST_CHECK(actual.distance == expected.distance);
    BOOST_CHECK_EQUAL(actual.id, expected.id);
    BOOST_CHECK(actual.originalEdges == expected.originalEdges);
    BOOST_CHECK(actual.shortcut == expected.shortcut);
    BOOST_CHECK(actual.forward == expected.forward);
    BOOST_CHECK(actual.backward == expected.backward);
}

std::vector<ContractorEdge> liveRecords(const ContractorGraph &graph)
{
    std::vector<ContractorEdge> records;
    for (NodeID node = 0; node < graph.GetNumberOfNodes(); ++node)
        for (const auto edge : graph.GetAdjacentEdgeRange(node))
            records.emplace_back(node, graph.GetTarget(edge), graph.GetEdgeData(edge));
    return records;
}

void checkStagingRows(const gpu::StagingGraph &graph,
                      NodeID node_count,
                      const std::vector<ContractorEdge> &records)
{
    BOOST_REQUIRE_EQUAL(graph.GetNumberOfNodes(), node_count);
    BOOST_REQUIRE_EQUAL(graph.GetNumberOfEdges(), records.size());
    BOOST_CHECK_EQUAL(graph.GetEdgeCapacity(), records.size());
    std::size_t index = 0;
    for (NodeID node = 0; node < node_count; ++node)
    {
        const auto row = graph.GetAdjacentEdgeRange(node);
        BOOST_CHECK_EQUAL(row.front(), index);
        for (const auto edge : row)
        {
            BOOST_REQUIRE_LT(index, records.size());
            BOOST_CHECK_EQUAL(edge, index);
            BOOST_CHECK_EQUAL(node, records[index].source);
            BOOST_CHECK_EQUAL(graph.GetTarget(edge), records[index].target);
            checkPayload(graph.GetEdgeData(edge), records[index].data);
            ++index;
        }
    }
    BOOST_CHECK_EQUAL(index, records.size());
}
} // namespace
BOOST_AUTO_TEST_SUITE(gpu_adapter)

BOOST_AUTO_TEST_CASE(coherent_input_preserves_parallel_whole_records)
{
    const std::vector<extractor::EdgeBasedEdge> input{
        {0, 1, 7, EdgeWeight{9}, EdgeDuration{2}, EdgeDistance{40}, true, false},
        {0, 1, 8, EdgeWeight{3}, EdgeDuration{8}, EdgeDistance{90}, true, false},
        {1, 0, 9, EdgeWeight{5}, EdgeDuration{4}, EdgeDistance{12}, true, false},
        {0, 0, 10, EdgeWeight{4}, EdgeDuration{3}, EdgeDistance{7}, true, false}};
    const auto graph = toCoherentContractorGraph(2, input, [](EdgeID id) { return id + 100; });
    BOOST_CHECK_EQUAL(graph.GetNumberOfEdges(), 6);
    unsigned first = 0, second = 0, loop = 0;
    for (NodeID node = 0; node < 2; ++node)
        for (const auto edge : graph.GetAdjacentEdgeRange(node))
        {
            const auto &data = graph.GetEdgeData(edge);
            if (data.id == 107)
            {
                ++first;
                BOOST_CHECK(data.weight == EdgeWeight{9});
                BOOST_CHECK(data.duration == EdgeDuration{2});
                BOOST_CHECK(data.distance == EdgeDistance{40});
            }
            if (data.id == 108)
            {
                ++second;
                BOOST_CHECK(data.weight == EdgeWeight{3});
                BOOST_CHECK(data.duration == EdgeDuration{8});
                BOOST_CHECK(data.distance == EdgeDistance{90});
            }
            if (data.id == 110)
            {
                ++loop;
                BOOST_CHECK_EQUAL(node, 0);
                BOOST_CHECK_EQUAL(graph.GetTarget(edge), 0);
            }
        }
    BOOST_CHECK_EQUAL(first, 2);
    BOOST_CHECK_EQUAL(second, 2);
    BOOST_CHECK_EQUAL(loop, 0);
}

BOOST_AUTO_TEST_CASE(gpu_filter_merge_preserves_distance_identity)
{
    const QueryEdge first{
        0, 1, {7, false, EdgeWeight{3}, EdgeDuration{4}, EdgeDistance{10}, true, false}};
    const QueryEdge second{
        0, 1, {7, false, EdgeWeight{3}, EdgeDuration{4}, EdgeDistance{20}, true, false}};
    GpuContractedEdgeContainer gpu_container;
    gpu_container.Merge({first});
    gpu_container.Merge({second});
    BOOST_REQUIRE_EQUAL(gpu_container.edges.size(), 2);
    const auto filters = gpu_container.MakeEdgeFilters();
    BOOST_REQUIRE_EQUAL(filters.size(), 2);
    BOOST_CHECK(filters[0][0]);
    BOOST_CHECK(!filters[0][1]);
    BOOST_CHECK(!filters[1][0]);
    BOOST_CHECK(filters[1][1]);

    ContractedEdgeContainer stock_container;
    stock_container.Merge({first});
    stock_container.Merge({second});
    BOOST_CHECK_EQUAL(stock_container.edges.size(), 1);
}

BOOST_AUTO_TEST_CASE(gpu_filter_merge_reuses_only_identical_payloads)
{
    GpuContractedEdgeContainer container;
    const QueryEdge edge{
        0, 1, {7, true, EdgeWeight{3}, EdgeDuration{4}, EdgeDistance{10}, true, false}};
    container.Merge({edge});
    container.Merge({edge});
    BOOST_REQUIRE_EQUAL(container.edges.size(), 1);
    const auto filters = container.MakeEdgeFilters();
    BOOST_CHECK(filters[0][0]);
    BOOST_CHECK(filters[1][0]);
}

BOOST_AUTO_TEST_CASE(gpu_union_capacity_and_filter_count_fail_before_narrowing)
{
    const QueryEdge first{
        0, 1, {7, false, EdgeWeight{3}, EdgeDuration{4}, EdgeDistance{10}, true, false}};
    const QueryEdge second{
        0, 1, {7, false, EdgeWeight{3}, EdgeDuration{4}, EdgeDistance{20}, true, false}};
    GpuContractedEdgeContainer limited{1};
    limited.Merge({first});
    BOOST_CHECK_THROW(limited.Merge({second}), util::exception);
    BOOST_CHECK_EQUAL(limited.edges.size(), 1);
    GpuContractedEdgeContainer prefix_limited{1};
    BOOST_CHECK_THROW(prefix_limited.Insert({first, second}), util::exception);
    GpuContractedEdgeContainer filters;
    for (unsigned i = 0; i < 8; ++i)
        filters.Merge({first});
    BOOST_CHECK_THROW(filters.Merge({first}), util::exception);
    BOOST_CHECK_THROW(filters.Filter({true, true}, 8), util::exception);
}

BOOST_AUTO_TEST_CASE(staging_csr_preserves_order_loops_parallel_directions_and_payloads)
{
    const auto records = stagingRecords();
    const gpu::StagingGraph graph{7, records};
    checkStagingRows(graph, 7, records);
    BOOST_CHECK_EQUAL(graph.GetAdjacentEdgeRange(0).size(), 5);
    BOOST_CHECK_EQUAL(graph.GetAdjacentEdgeRange(1).size(), 0);
    BOOST_CHECK_EQUAL(graph.GetAdjacentEdgeRange(3).size(), 0);
    BOOST_CHECK_EQUAL(graph.GetAdjacentEdgeRange(5).size(), 0);

    const ContractorGraph original{7, records};
    const gpu::StagingGraph imported{original};
    checkStagingRows(imported, 7, records);
}

BOOST_AUTO_TEST_CASE(staging_import_copies_live_incidences_in_current_row_order)
{
    ContractorGraph original{7, stagingRecords()};
    original.InsertEdge(2, 0, ContractorEdgeData{{13}, {17}, {19.5f}, 5, 1, true, true, false});
    original.DeleteEdge(0, original.GetAdjacentEdgeRange(0).front());
    const auto records = liveRecords(original);
    BOOST_REQUIRE_EQUAL(records.front().target, 6);
    BOOST_CHECK_GT(original.GetEdgeCapacity(), records.size());
    const gpu::StagingGraph imported{original};
    checkStagingRows(imported, 7, records);

    const auto filtered = original.Filter([](NodeID node) { return node != 2; });
    const gpu::StagingGraph imported_filter{filtered};
    checkStagingRows(imported_filter, 7, liveRecords(filtered));
}

BOOST_AUTO_TEST_CASE(staging_empty_copy_move_and_isolated_rows)
{
    const gpu::StagingGraph empty;
    checkStagingRows(empty, 0, {});
    checkStagingRows(gpu::StagingGraph{0, {}}, 0, {});
    const gpu::StagingGraph copy{empty};
    checkStagingRows(copy, 0, {});
    gpu::StagingGraph assigned;
    assigned = empty;
    checkStagingRows(assigned, 0, {});
    gpu::StagingGraph moved{std::move(assigned)};
    checkStagingRows(moved, 0, {});
    assigned = std::move(moved);
    checkStagingRows(assigned, 0, {});
    unsigned calls = 0;
    const auto filtered = empty.Filter(
        [&calls](NodeID)
        {
            ++calls;
            return true;
        });
    checkStagingRows(filtered, 0, {});
    BOOST_CHECK_EQUAL(calls, 0);

    const gpu::StagingGraph isolates{7, {}};
    checkStagingRows(isolates, 7, {});
    checkStagingRows(isolates.Filter([](NodeID) { return true; }), 7, {});
    checkStagingRows(isolates.Filter([](NodeID) { return false; }), 7, {});
    const ContractorGraph original{0};
    checkStagingRows(gpu::StagingGraph{original}, 0, {});
}

BOOST_AUTO_TEST_CASE(staging_copy_and_move_preserve_value_and_transfer_storage)
{
    const auto records = stagingRecords();
    const gpu::StagingGraph graph{7, records};
    gpu::StagingGraph copy{graph};
    checkStagingRows(copy, 7, records);
    BOOST_CHECK(&copy.GetEdgeData(0) != &graph.GetEdgeData(0));
    gpu::StagingGraph assigned{2, {}};
    assigned = graph;
    checkStagingRows(assigned, 7, records);
    BOOST_CHECK(&assigned.GetEdgeData(0) != &graph.GetEdgeData(0));

    const auto *storage = &copy.GetEdgeData(0);
    gpu::StagingGraph moved{std::move(copy)};
    checkStagingRows(moved, 7, records);
    BOOST_CHECK(&moved.GetEdgeData(0) == storage);
    assigned = std::move(moved);
    checkStagingRows(assigned, 7, records);
    BOOST_CHECK(&assigned.GetEdgeData(0) == storage);
    checkStagingRows(graph, 7, records);

    copy = gpu::StagingGraph{7, records};
    checkStagingRows(copy, 7, records);
    assigned = gpu::StagingGraph{};
    checkStagingRows(assigned, 0, {});
}

BOOST_AUTO_TEST_CASE(staging_filter_preserves_ids_isolates_order_and_whole_payloads)
{
    const auto records = stagingRecords();
    const gpu::StagingGraph graph{7, records};
    const auto allowed = [](NodeID node) { return node != 2 && node != 5; };
    std::vector<ContractorEdge> expected;
    for (const auto &record : records)
        if (allowed(record.source) && allowed(record.target))
            expected.push_back(record);
    std::array<unsigned, 7> visits{};
    const auto filtered = graph.Filter(
        [&](NodeID node)
        {
            ++visits[node];
            return allowed(node);
        });
    checkStagingRows(filtered, 7, expected);
    BOOST_CHECK_EQUAL(filtered.GetAdjacentEdgeRange(2).size(), 0);
    BOOST_CHECK_EQUAL(filtered.GetAdjacentEdgeRange(6).size(), 2);
    BOOST_CHECK_EQUAL(filtered.GetTarget(filtered.GetAdjacentEdgeRange(4).front()), 6);
    BOOST_CHECK_EQUAL(visits[1], 1);
    BOOST_CHECK_EQUAL(visits[3], 1);
    BOOST_CHECK_EQUAL(visits[5], 1);
    checkStagingRows(graph, 7, records);

    const ContractorGraph original{7, records};
    checkStagingRows(filtered, 7, liveRecords(original.Filter(allowed)));
    checkStagingRows(graph.Filter([](NodeID) { return true; }), 7, records);
    checkStagingRows(graph.Filter([](NodeID) { return false; }), 7, {});
    checkStagingRows(filtered.Filter([](NodeID node) { return node == 0; }), 7, {records.front()});
}

BOOST_AUTO_TEST_CASE(staging_rejects_invalid_node_counts_endpoints_and_record_order)
{
    const ContractorEdgeData data{{1}, {2}, {3.5f}, 1, 4, false, true, false};
    BOOST_CHECK_THROW((gpu::StagingGraph{NodeID{1} << 31, {}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{std::numeric_limits<NodeID>::max(), {}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{0, {{0, 0, data}}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{3, {{3, 0, data}}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{3, {{0, 3, data}}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{3, {{SPECIAL_NODEID, 0, data}}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{3, {{0, SPECIAL_NODEID, data}}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{3, {ContractorEdge{}}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{3, {{1, 0, data}, {0, 1, data}}}), util::exception);
    BOOST_CHECK_THROW((gpu::StagingGraph{3, {{0, 2, data}, {0, 1, data}}}), util::exception);

    ContractorGraph original{3, std::vector<ContractorEdge>{{0, 1, data}}};
    original.SetTarget(original.GetAdjacentEdgeRange(0).front(), 3);
    BOOST_CHECK_THROW((gpu::StagingGraph{original}), util::exception);
}

BOOST_AUTO_TEST_CASE(staging_supports_generic_query_edge_conversion_without_gpu_calls)
{
    const auto records = stagingRecords();
    const auto edges = toEdges<QueryEdge>(gpu::StagingGraph{7, records});
    BOOST_REQUIRE_EQUAL(edges.size(), records.size());
    for (const auto &record : records)
    {
        const auto &data = record.data;
        const QueryEdge expected{record.source,
                                 record.target,
                                 {data.id,
                                  data.shortcut,
                                  data.weight,
                                  data.duration,
                                  data.distance,
                                  data.forward,
                                  data.backward}};
        BOOST_CHECK(std::find(edges.begin(), edges.end(), expected) != edges.end());
    }
}

BOOST_AUTO_TEST_SUITE_END()
} // namespace osrm::contractor
