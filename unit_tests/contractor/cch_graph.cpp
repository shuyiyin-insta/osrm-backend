#include "contractor/cch_graph.hpp"

#include <boost/test/unit_test.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <span>
#include <vector>

namespace
{
namespace cch = osrm::contractor::cch;

std::vector<unsigned> upwardDistances(const cch::Topology &topology,
                                      const std::vector<unsigned> &weights,
                                      const NodeID source)
{
    std::vector<unsigned> distances(topology.numNodes(), cch::Infinity);
    distances[source] = 0;
    for (NodeID node = 0; node < topology.numNodes(); ++node)
    {
        for (auto edge = topology.UpFirstOut[node]; edge < topology.UpFirstOut[node + 1]; ++edge)
        {
            const auto head = topology.UpHead[edge];
            distances[head] =
                std::min(distances[head], std::min(cch::Infinity, distances[node] + weights[edge]));
        }
    }
    return distances;
}

unsigned queryWeight(const cch::Topology &topology,
                     const cch::Metric &metric,
                     const NodeID source,
                     const NodeID target)
{
    const auto forward = upwardDistances(topology, metric.Forward, source);
    const auto backward = upwardDistances(topology, metric.Backward, target);
    auto best = cch::Infinity;
    for (NodeID node = 0; node < topology.numNodes(); ++node)
        best = std::min(best, std::min(cch::Infinity, forward[node] + backward[node]));
    return best;
}

void checkAllPairs(const cch::Topology &topology,
                   const std::span<const cch::Arc> arcs,
                   const std::span<const unsigned> weights,
                   const cch::Metric &metric)
{
    const auto node_count = topology.numNodes();
    std::vector<NodeID> rank(node_count);
    for (NodeID node = 0; node < node_count; ++node)
        rank[topology.Order[node]] = node;

    // Independent wide-integer Floyd-Warshall oracle on the original directed input.
    constexpr std::uint64_t unreachable = std::numeric_limits<std::uint64_t>::max() / 4;
    std::vector<std::vector<std::uint64_t>> distances(
        node_count, std::vector<std::uint64_t>(node_count, unreachable));
    for (NodeID node = 0; node < node_count; ++node)
        distances[node][node] = 0;
    for (std::size_t input = 0; input < arcs.size(); ++input)
    {
        if (weights[input] == cch::Infinity)
            continue;
        auto &distance = distances[rank[arcs[input].Source]][rank[arcs[input].Target]];
        distance = std::min(distance, static_cast<std::uint64_t>(weights[input]));
    }
    for (NodeID middle = 0; middle < node_count; ++middle)
    {
        // Before admitting `middle` as a witness, the oracle contains exactly the
        // lower-rank paths represented by this row's forward and backward metrics.
        for (auto edge = topology.UpFirstOut[middle]; edge < topology.UpFirstOut[middle + 1];
             ++edge)
        {
            const auto head = topology.UpHead[edge];
            BOOST_CHECK_EQUAL(metric.Forward[edge],
                              std::min<std::uint64_t>(cch::Infinity, distances[middle][head]));
            BOOST_CHECK_EQUAL(metric.Backward[edge],
                              std::min<std::uint64_t>(cch::Infinity, distances[head][middle]));
        }
        for (NodeID source = 0; source < node_count; ++source)
            for (NodeID target = 0; target < node_count; ++target)
                distances[source][target] =
                    std::min(distances[source][target],
                             distances[source][middle] + distances[middle][target]);
    }

    for (NodeID source = 0; source < node_count; ++source)
    {
        for (NodeID target = 0; target < node_count; ++target)
        {
            BOOST_TEST_CONTEXT("source rank=" << source << ", target rank=" << target)
            {
                const auto expected =
                    std::min<std::uint64_t>(cch::Infinity, distances[source][target]);
                BOOST_CHECK_EQUAL(queryWeight(topology, metric, source, target), expected);
            }
        }
    }
}
} // namespace

BOOST_AUTO_TEST_SUITE(cch_graph)

BOOST_AUTO_TEST_CASE(reject_invalid_order_and_endpoints)
{
    BOOST_CHECK(!cch::buildTopology({0, 0}, {}));
    BOOST_CHECK(!cch::buildTopology({0, 2}, {}));
    BOOST_CHECK(!cch::buildTopology({std::numeric_limits<NodeID>::max()}, {}));
    const std::vector<cch::Arc> invalid_source{{1, 0, 0}};
    const std::vector<cch::Arc> invalid_target{{0, 1, 0}};
    BOOST_CHECK(!cch::buildTopology({0}, invalid_source));
    BOOST_CHECK(!cch::buildTopology({0}, invalid_target));
    BOOST_CHECK(!cch::buildTopology({}, invalid_source));

    const auto empty = cch::buildTopology({}, {});
    BOOST_REQUIRE(empty.has_value());
    BOOST_CHECK_EQUAL(empty->numNodes(), 0u);
    BOOST_CHECK_EQUAL(empty->numArcs(), 0u);
    cch::Metric metric;
    cch::customizeMetric(*empty, {}, metric);
    BOOST_CHECK(metric.Forward.empty());
    BOOST_CHECK(metric.Backward.empty());
}

BOOST_AUTO_TEST_CASE(parallel_arcs_close_and_reopen)
{
    const std::vector<cch::Arc> arcs{{0, 1, 42}, {0, 1, 42}, {1, 2, 7}, {1, 1, 99}};
    const auto topology = cch::buildTopology({1, 2, 0}, arcs);
    BOOST_REQUIRE(topology.has_value());
    BOOST_CHECK_EQUAL(topology->InputToUp[0], topology->InputToUp[1]);
    cch::Metric metric;
    const std::vector<unsigned> original{9, 2, 3, 0};
    cch::customizeMetric(*topology, original, metric);
    const auto original_metric = metric;
    checkAllPairs(*topology, arcs, original, metric);
    BOOST_CHECK_EQUAL(queryWeight(*topology, metric, 2, 1), 5u);
    BOOST_CHECK_EQUAL(queryWeight(*topology, metric, 1, 2), cch::Infinity);

    const std::vector<unsigned> closed{cch::Infinity, cch::Infinity, 3, 0};
    cch::customizeMetric(*topology, closed, metric);
    checkAllPairs(*topology, arcs, closed, metric);
    BOOST_CHECK_EQUAL(queryWeight(*topology, metric, 2, 1), cch::Infinity);

    cch::customizeMetric(*topology, original, metric);
    checkAllPairs(*topology, arcs, original, metric);
    BOOST_CHECK_EQUAL_COLLECTIONS(metric.Forward.begin(),
                                  metric.Forward.end(),
                                  original_metric.Forward.begin(),
                                  original_metric.Forward.end());
    BOOST_CHECK_EQUAL_COLLECTIONS(metric.Backward.begin(),
                                  metric.Backward.end(),
                                  original_metric.Backward.begin(),
                                  original_metric.Backward.end());
}

BOOST_AUTO_TEST_CASE(seeded_directed_all_pairs)
{
    std::mt19937 random(9271);
    for (unsigned graph = 0; graph < 100; ++graph)
    {
        const unsigned node_count = 1 + random() % 18;
        std::vector<NodeID> order(node_count);
        std::iota(order.begin(), order.end(), NodeID{0});
        std::shuffle(order.begin(), order.end(), random);
        std::vector<cch::Arc> arcs;
        for (unsigned input = 0; input < node_count * node_count / 2; ++input)
            arcs.push_back({static_cast<NodeID>(random() % node_count),
                            static_cast<NodeID>(random() % node_count),
                            999});
        const auto topology = cch::buildTopology(order, arcs);
        BOOST_REQUIRE(topology.has_value());
        cch::Metric metric;
        for (unsigned window = 0; window < 3; ++window)
        {
            BOOST_TEST_CONTEXT("graph=" << graph << ", window=" << window)
            {
                std::vector<unsigned> weights(arcs.size());
                for (auto &weight : weights)
                    weight = random() % 5 == 0 ? cch::Infinity : random() % 100;
                cch::customizeMetric(*topology, weights, metric);
                checkAllPairs(*topology, arcs, weights, metric);
            }
        }
    }
}

BOOST_AUTO_TEST_SUITE_END()
