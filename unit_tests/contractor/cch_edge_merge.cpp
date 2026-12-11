#include "contractor/cch_edge_merge.hpp"

#include <boost/test/unit_test.hpp>

#include <algorithm>
#include <numeric>
#include <tuple>
#include <vector>

namespace
{

using osrm::contractor::cch::EdgeAccumulator;
using osrm::contractor::cch::FilteredEdge;

void addVariant(EdgeAccumulator &accumulator,
                const std::vector<NodeID> &order,
                std::vector<FilteredEdge> edges)
{
    std::vector<NodeID> rank(order.size());
    for (std::size_t i = 0; i < order.size(); ++i)
        rank[order[i]] = static_cast<NodeID>(i);
    const auto key = [&rank](const FilteredEdge &edge)
    { return std::tuple{rank[edge.source], rank[edge.target], bool(edge.data.forward)}; };
    std::sort(edges.begin(),
              edges.end(),
              [&key](const auto &lhs, const auto &rhs) { return key(lhs) < key(rhs); });
    accumulator.beginVariant();
    for (const auto &edge : edges)
        accumulator.add(edge);
    accumulator.endVariant();
}

FilteredEdge makeEdge(NodeID source, NodeID target, unsigned mask)
{ return {source, target, {2, true, {10}, {20}, {30}, true, false}, mask}; }

} // namespace

BOOST_AUTO_TEST_SUITE(cch_edge_merge)

BOOST_AUTO_TEST_CASE(shards_follow_original_source_ranges_not_rank)
{
    std::vector<NodeID> order(513);
    std::iota(order.rbegin(), order.rend(), NodeID{0});
    EdgeAccumulator accumulator(order);
    BOOST_REQUIRE_GT(accumulator.shardCount(), 1);
    BOOST_CHECK_LE(accumulator.shardCount(), 256);
    std::vector<std::size_t> counts(accumulator.shardCount(), 0);
    std::vector<FilteredEdge> edges;
    std::size_t previous_shard = 0;
    for (NodeID source = 0; source < order.size(); ++source)
    {
        const auto shard = accumulator.shardFor(source);
        BOOST_REQUIRE_LT(shard, accumulator.shardCount());
        BOOST_CHECK_GE(shard, previous_shard);
        BOOST_CHECK_LE(shard, previous_shard + 1);
        previous_shard = shard;
        ++counts[shard];
        edges.push_back(makeEdge(source, static_cast<NodeID>((source + 1) % order.size()), 1));
    }
    BOOST_CHECK_EQUAL(previous_shard + 1, accumulator.shardCount());
    for (std::size_t i = 0; i < counts.size(); ++i)
        accumulator.reserveFirstShard(i, counts[i]);
    addVariant(accumulator, order, edges);
    BOOST_CHECK_EQUAL(accumulator.edgeCount(), order.size());

    NodeID previous_max = 0;
    std::size_t remaining = order.size();
    for (std::size_t i = 0; i < accumulator.shardCount(); ++i)
    {
        const auto shard = accumulator.takeShard(i);
        BOOST_REQUIRE_EQUAL(shard.size(), counts[i]);
        for (const auto &edge : shard)
        {
            BOOST_CHECK_EQUAL(accumulator.shardFor(edge.source), i);
            if (i != 0)
                BOOST_CHECK_GT(edge.source, previous_max);
        }
        for (std::size_t j = 1; j < shard.size(); ++j)
            BOOST_CHECK_GT(shard[j - 1].source, shard[j].source);
        previous_max =
            std::max_element(shard.begin(),
                             shard.end(),
                             [](const auto &a, const auto &b) { return a.source < b.source; })
                ->source;
        remaining -= shard.size();
        BOOST_CHECK_EQUAL(accumulator.edgeCount(), remaining);
        BOOST_CHECK(accumulator.takeShard(i).empty());
    }
}

BOOST_AUTO_TEST_CASE(full_payload_and_masks_across_three_variants)
{
    const std::vector<NodeID> order{3, 0, 5, 1, 4, 2, 6, 7, 8, 9};
    EdgeAccumulator accumulator(order);
    std::vector<FilteredEdge> first;
    for (NodeID target = 1; target <= 7; ++target)
        first.push_back(makeEdge(0, target, 1));
    auto second = first;
    for (auto &edge : second)
        edge.Mask = 2;
    second[0].data.distance = EdgeDistance{31};
    second[1].data.turn_id = 3;
    second[2].data.forward = false;
    second[2].data.backward = true;
    second[3].data.weight = EdgeWeight{11};
    second[4].data.duration = 21;
    second[5].data.shortcut = false;
    // The last payload is identical in all three variants.
    auto third = first;
    for (auto &edge : third)
        edge.Mask = 4;
    third[0] = second[0];
    third[0].Mask = 4;

    addVariant(accumulator, order, first);
    addVariant(accumulator, order, second);
    addVariant(accumulator, order, third);
    BOOST_CHECK_EQUAL(accumulator.edgeCount(), 13);

    auto expected = first;
    expected[0].Mask = 1;
    for (std::size_t i = 1; i < 6; ++i)
        expected[i].Mask = 5;
    expected[6].Mask = 7;
    for (std::size_t i = 0; i < 6; ++i)
    {
        expected.push_back(second[i]);
        expected.back().Mask = i == 0 ? 6 : 2;
    }
    std::size_t seen = 0;
    for (std::size_t i = 0; i < accumulator.shardCount(); ++i)
    {
        const auto shard = accumulator.takeShard(i);
        for (const auto &edge : shard)
        {
            const auto equal = [&edge](const FilteredEdge &candidate)
            {
                return static_cast<const osrm::contractor::QueryEdge &>(edge) ==
                       static_cast<const osrm::contractor::QueryEdge &>(candidate);
            };
            BOOST_CHECK_EQUAL(std::count_if(shard.begin(), shard.end(), equal), 1);
            const auto match = std::find_if(expected.begin(), expected.end(), equal);
            BOOST_REQUIRE(match != expected.end());
            BOOST_CHECK_EQUAL(edge.Mask, match->Mask);
            ++seen;
        }
    }
    BOOST_CHECK_EQUAL(seen, expected.size());
    BOOST_CHECK_EQUAL(accumulator.edgeCount(), 0);
}

BOOST_AUTO_TEST_CASE(empty_and_gapped_shards)
{
    const std::vector<NodeID> empty_order;
    EdgeAccumulator empty(empty_order);
    for (unsigned i = 0; i < 3; ++i)
        addVariant(empty, empty_order, {});
    BOOST_CHECK_EQUAL(empty.edgeCount(), 0);
    BOOST_CHECK_EQUAL(empty.shardCount(), 0);

    std::vector<NodeID> order(513);
    std::iota(order.begin(), order.end(), NodeID{0});
    EdgeAccumulator accumulator(order);
    addVariant(accumulator, order, {});
    addVariant(accumulator, order, {makeEdge(0, 1, 2), makeEdge(512, 511, 2)});
    addVariant(accumulator, order, {makeEdge(512, 511, 4)});
    BOOST_CHECK_EQUAL(accumulator.edgeCount(), 2);
    std::size_t empty_count = 0;
    for (std::size_t i = 0; i < accumulator.shardCount(); ++i)
    {
        const auto shard = accumulator.takeShard(i);
        if (i == accumulator.shardFor(0) || i == accumulator.shardFor(512))
        {
            BOOST_REQUIRE_EQUAL(shard.size(), 1);
            BOOST_CHECK_EQUAL(shard.front().source, i == 0 ? 0 : 512);
            BOOST_CHECK_EQUAL(shard.front().Mask, i == 0 ? 2 : 6);
        }
        else
        {
            BOOST_CHECK(shard.empty());
            ++empty_count;
        }
    }
    BOOST_CHECK_EQUAL(empty_count + 2, accumulator.shardCount());
    BOOST_CHECK_EQUAL(accumulator.edgeCount(), 0);
}

BOOST_AUTO_TEST_SUITE_END()
