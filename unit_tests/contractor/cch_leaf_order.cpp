#include "contractor/cch_leaf_order.hpp"
#include "contractor/cch_graph.hpp"

#include <boost/test/unit_test.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

namespace
{
namespace cch = osrm::contractor::cch;
constexpr auto LeafDepth = std::numeric_limits<BisectionID>::digits;

void checkOrder(const std::vector<NodeID> &actual, const std::vector<NodeID> &expected)
{
    BOOST_CHECK_EQUAL_COLLECTIONS(actual.begin(), actual.end(), expected.begin(), expected.end());
    auto sorted = actual;
    std::sort(sorted.begin(), sorted.end());
    std::vector<NodeID> permutation(actual.size());
    std::iota(permutation.begin(), permutation.end(), NodeID{0});
    BOOST_CHECK_EQUAL_COLLECTIONS(
        sorted.begin(), sorted.end(), permutation.begin(), permutation.end());
}
} // namespace

BOOST_AUTO_TEST_SUITE(cch_leaf_order)

BOOST_AUTO_TEST_CASE(directed_fill_precedes_degree_and_preserves_halo_and_separators)
{
    const std::vector<NodeID> original{6, 3, 2, 1, 0, 5, 4};
    const std::vector<BisectionID> bucket{7, 7, 7, 7, 0, 0, 0};
    const std::vector<std::uint8_t> depth{LeafDepth, LeafDepth, LeafDepth, LeafDepth, 3, 3, 0};
    std::vector<cch::Arc> arcs{{0, 1, 0}, {0, 2, 1}, {0, 3, 2}, {1, 4, 3}, {2, 4, 4}, {3, 5, 5}};
    const std::vector<NodeID> expected{6, 0, 1, 2, 3, 5, 4};
    auto order = original;
    // Node 0 has higher degree, but unlike 1/2/3 it introduces no directed fill.
    cch::refineDirectedLeafOrder(order, bucket, depth, arcs);
    checkOrder(order, expected);

    std::reverse(arcs.begin(), arcs.end());
    arcs.push_back({0, 1, 6});
    arcs.push_back({2, 2, 7});
    order = original;
    cch::refineDirectedLeafOrder(order, bucket, depth, arcs);
    checkOrder(order, expected);
}

BOOST_AUTO_TEST_CASE(directed_fill_updates_remaining_incoming_and_outgoing_neighbors)
{
    std::vector<NodeID> order{3, 2, 1, 0, 5, 4};
    const std::vector<BisectionID> bucket{7, 7, 7, 7, 0, 0};
    const std::vector<std::uint8_t> depth{LeafDepth, LeafDepth, LeafDepth, LeafDepth, 3, 3};
    const std::vector<cch::Arc> arcs{
        {4, 0, 0}, {0, 1, 1}, {0, 2, 2}, {1, 3, 3}, {2, 3, 4}, {3, 5, 5}};
    // Eliminating 1 inserts 0 -> 3, making 2's next fill count zero.
    cch::refineDirectedLeafOrder(order, bucket, depth, arcs);
    checkOrder(order, {1, 2, 0, 3, 5, 4});
}

BOOST_AUTO_TEST_CASE(equal_bucket_runs_do_not_cross_separator_positions)
{
    std::vector<NodeID> order{3, 2, 1, 0, 8, 7, 6, 5, 4};
    const std::vector<BisectionID> bucket(order.size(), 7);
    std::vector<std::uint8_t> depth(order.size(), LeafDepth);
    depth[8] = LeafDepth - 1;
    cch::refineDirectedLeafOrder(order, bucket, depth, {});
    checkOrder(order, {0, 1, 2, 3, 8, 4, 5, 6, 7});
}

BOOST_AUTO_TEST_CASE(adjacent_terminal_buckets_remain_separate)
{
    std::vector<NodeID> order{7, 6, 5, 4, 3, 2, 1, 0};
    const std::vector<BisectionID> bucket{0, 0, 0, 0, 1, 1, 1, 1};
    const std::vector<std::uint8_t> depth(order.size(), LeafDepth);
    cch::refineDirectedLeafOrder(order, bucket, depth, {});
    checkOrder(order, {4, 5, 6, 7, 0, 1, 2, 3});
}

BOOST_AUTO_TEST_CASE(prior_external_neighbors_preserve_entire_leaf)
{
    const std::vector<NodeID> original{4, 3, 2, 1, 0};
    const std::vector<BisectionID> bucket{7, 7, 7, 7, 0};
    const std::vector<std::uint8_t> depth{LeafDepth, LeafDepth, LeafDepth, LeafDepth, 0};
    for (const auto &arc : std::vector<cch::Arc>{{4, 0, 0}, {0, 4, 0}})
    {
        auto order = original;
        const std::vector<cch::Arc> arcs{arc};
        cch::refineDirectedLeafOrder(order, bucket, depth, arcs);
        checkOrder(order, original);
    }
}

BOOST_AUTO_TEST_CASE(work_entry_and_size_caps_leave_order_unchanged)
{
    // 70: scoring work; 128: adjacency entries; 257: leaf size.
    for (const unsigned count : {70U, 128U, 257U})
    {
        std::vector<NodeID> order(count);
        std::iota(order.rbegin(), order.rend(), NodeID{0});
        const auto original = order;
        const std::vector<BisectionID> bucket(count, 0);
        const std::vector<std::uint8_t> depth(count, LeafDepth);
        std::vector<cch::Arc> arcs;
        if (count <= 128)
            for (NodeID source = 0; source < count; ++source)
                for (NodeID target = 0; target < count; ++target)
                    if (source != target)
                        arcs.push_back({source, target, 0});
        cch::refineDirectedLeafOrder(order, bucket, depth, arcs);
        checkOrder(order, original);
    }
}

BOOST_AUTO_TEST_CASE(empty_and_small_leaves_are_unchanged)
{
    for (const unsigned count : {0U, 1U, 3U})
    {
        std::vector<NodeID> order(count);
        std::iota(order.rbegin(), order.rend(), NodeID{0});
        const auto original = order;
        const std::vector<BisectionID> bucket(count, 0);
        const std::vector<std::uint8_t> depth(count, LeafDepth);
        cch::refineDirectedLeafOrder(order, bucket, depth, {});
        checkOrder(order, original);
    }
}

BOOST_AUTO_TEST_SUITE_END()
