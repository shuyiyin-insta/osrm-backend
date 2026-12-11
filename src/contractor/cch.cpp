#include "contractor/cch.hpp"

#include "contractor/cch_export.hpp"
#include "contractor/cch_order.hpp"
#include "contractor/cch_order_file.hpp"
#include "contractor/files.hpp"
#include "extractor/files.hpp"
#include "storage/compact_dataset.hpp"
#include "updater/updater.hpp"
#include "util/exclude_flag.hpp"
#include "util/log.hpp"

#include <tbb/global_control.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <random>
#include <span>
#include <system_error>
#include <unordered_map>
#include <vector>

namespace osrm::contractor::cch
{
namespace
{
using Clock = std::chrono::steady_clock;
using Record = extractor::EdgeBasedEdge;

struct InputGraph
{
    NodeID NodeCount = 0;
    std::uint32_t Checksum = 0;
    std::vector<Record> Edges;
};

double elapsedSeconds(Clock::time_point start)
{ return std::chrono::duration<double>(Clock::now() - start).count(); }

std::vector<Arc> splitArcs(NodeID nodes, const std::span<const Record> records)
{
    if (nodes == 0 || nodes == SPECIAL_NODEID || records.size() >= SPECIAL_EDGEID)
        throw util::exception("Unsupported CCH edge-expanded input size");
    std::vector<Arc> arcs;
    arcs.reserve(records.size());
    for (EdgeID id = 0; id < records.size(); ++id)
    {
        const auto &edge = records[id];
        if (edge.source >= nodes || edge.target >= nodes)
            throw util::exception("Invalid edge-expanded graph endpoint");
        if (edge.source == edge.target)
            continue;
        if (edge.data.forward)
            arcs.push_back({edge.source, edge.target, id});
        if (edge.data.backward)
            arcs.push_back({edge.target, edge.source, id});
    }
    if (arcs.size() >= SPECIAL_EDGEID)
        throw util::exception("Unsupported CCH directed arc count");
    return arcs;
}

std::uint64_t graphIdentity(const InputGraph &graph)
{
    std::uint64_t state = 14695981039346656037ULL;
    const auto mix = [&](const auto value) { state = (state ^ value) * 1099511628211ULL; };
    mix(graph.NodeCount);
    mix(graph.Checksum);
    mix(graph.Edges.size());
    for (const auto &edge : graph.Edges)
    {
        mix(edge.source);
        mix(edge.target);
        mix(edge.data.turn_id);
        mix((edge.data.forward << 1U) | edge.data.backward);
    }
    return state;
}

class TemporaryOrder
{
  public:
    explicit TemporaryOrder(const std::filesystem::path &parent)
    {
        std::random_device random;
        for (unsigned attempt = 0; attempt < 32; ++attempt)
        {
            auto path = parent / ("osrm-cch-order-" + std::to_string(random()));
            if (std::filesystem::create_directory(path))
            {
                m_directory = std::move(path);
                return;
            }
        }
        throw util::exception("Could not create a temporary directory for the CCH order");
    }

    TemporaryOrder(const TemporaryOrder &) = delete;
    TemporaryOrder &operator=(const TemporaryOrder &) = delete;

    ~TemporaryOrder()
    {
        std::error_code error;
        std::filesystem::remove_all(m_directory, error);
        if (error)
            util::Log(logWARNING) << "Could not remove " << m_directory;
    }

    std::filesystem::path getPath() const { return m_directory / "order"; }

  private:
    std::filesystem::path m_directory;
};

void prepare(const ContractorConfig &config)
{
    const auto start = Clock::now();
    if (!config.updater_config.segment_speed_lookup_paths.empty() ||
        !config.updater_config.turn_penalty_lookup_paths.empty() || !config.output_path.empty())
        throw util::exception("CCH order preparation does not take traffic updates or --output");

    storage::requireMutableDataset(config.base_path);
    InputGraph graph;
    extractor::files::readEdgeBasedGraph(
        config.GetPath(".osrm.ebg"), graph.NodeCount, graph.Edges, graph.Checksum);
    const auto arcs = splitArcs(graph.NodeCount, graph.Edges);
    const auto identity = graphIdentity(graph);
    const auto order = makeOrder(config.base_path,
                                 graph.NodeCount,
                                 arcs,
                                 config.cch_order_strategy,
                                 config.cch_order_leaf_size);
    const auto output = config.cch_order_path.empty()
                            ? std::filesystem::path(config.base_path.string() + ".osrm.cch")
                            : config.cch_order_path;
    const TemporaryOrder temporary(output.parent_path());
    writeOrder(temporary.getPath(), order, identity);
    std::filesystem::rename(temporary.getPath(), output);
    util::Log() << "CCH order: " << output << " (" << std::filesystem::file_size(output)
                << " bytes)";
    util::Log() << "CCH order preparation took " << elapsedSeconds(start) << " seconds";
}

void customize(const ContractorConfig &config)
{
    const auto start = Clock::now();
    storage::requireMutableDataset(config.base_path);
    InputGraph graph;
    extractor::files::readEdgeBasedGraph(
        config.GetPath(".osrm.ebg"), graph.NodeCount, graph.Edges, graph.Checksum);
    auto arcs = splitArcs(graph.NodeCount, graph.Edges);
    const auto input_identity = graphIdentity(graph);
    util::Log() << "CCH loading topology input took " << elapsedSeconds(start) << " seconds";
    auto phase = Clock::now();
    auto order = config.cch_order_path.empty()
                     ? makeOrder(config.base_path,
                                 graph.NodeCount,
                                 arcs,
                                 config.cch_order_strategy,
                                 config.cch_order_leaf_size)
                     : readOrder(config.cch_order_path, input_identity, graph.NodeCount);
    util::Log() << (config.cch_order_path.empty() ? "CCH building order took "
                                                  : "CCH reading order took ")
                << elapsedSeconds(phase) << " seconds";
    phase = Clock::now();
    auto topology = buildTopology(std::move(order), arcs);
    if (!topology)
        throw util::exception("Could not build the CCH topology for this extract");
    util::Log() << "CCH topology took " << elapsedSeconds(phase) << " seconds ("
                << topology->numArcs() << " upward arcs)";

    phase = Clock::now();
    auto updater_config = config.updater_config;
    updater_config.output_path = config.output_path;
    {
        // The updater currently writes the same node cache entries from multiple turns.
        const tbb::global_control serial_updates(tbb::global_control::max_allowed_parallelism, 1);
        std::vector<EdgeWeight> node_weights;
        std::vector<EdgeDuration> node_durations;
        graph.NodeCount = updater::Updater(updater_config)
                              .LoadAndUpdateEdgeExpandedGraph(
                                  graph.Edges, node_weights, node_durations, graph.Checksum);
    }
    if (graphIdentity(graph) != input_identity)
        throw util::exception("The extract topology changed during CCH preprocessing");
    util::Log() << "CCH load and traffic updates took " << elapsedSeconds(phase) << " seconds";
    phase = Clock::now();
    auto turns = guidance::makeQueryTurnData(updater_config);
    extractor::ProfileProperties properties;
    extractor::files::readProfileProperties(config.GetPath(".osrm.properties"), properties);
    auto filters = [&]
    {
        extractor::EdgeBasedNodeDataContainer nodes;
        extractor::files::readNodeData(config.GetPath(".osrm.ebg_nodes"), nodes);
        return util::excludeFlagsToNodeFilter(graph.NodeCount, nodes, properties);
    }();
    util::Log() << "CCH loading query metadata took " << elapsedSeconds(phase) << " seconds";
    auto result = exportNativeCH(std::move(*topology), arcs, graph.Edges, turns.Mapping, filters);
    if (!result)
        throw util::exception("Could not materialize the CCH metric in the native CH format");
    util::Log() << "CCH customizing " << filters.size() << " metric variant(s) took "
                << result->CustomizeSeconds << " seconds";
    util::Log() << "CCH resolving CH witnesses and loops took " << result->WitnessSeconds
                << " seconds";
    util::Log() << "CCH packing native CH graph took " << result->PackSeconds << " seconds ("
                << result->Metric.graph.GetNumberOfEdges() << " edges)";
    topology.reset();
    std::vector<Arc>{}.swap(arcs);
    std::vector<Record>{}.swap(graph.Edges);
    phase = Clock::now();
    std::unordered_map<std::string, ContractedMetric> metrics;
    metrics.emplace(properties.GetWeightName(), std::move(result->Metric));
    const auto output = config.GetOutputPath(".osrm.hsgr");
    files::writeGraph(output, metrics, graph.Checksum, &turns);
    util::Log() << "CCH writing .osrm.hsgr took " << elapsedSeconds(phase) << " seconds ("
                << std::filesystem::file_size(output) << " bytes)";
    util::Log() << "Preprocessing : " << elapsedSeconds(start) << " seconds";
}
} // namespace

void run(const ContractorConfig &config)
{
    if (config.updater_config.valid_now != 0)
        throw util::exception("CCH conditional turn updates are not supported");
    const tbb::global_control threads(tbb::global_control::max_allowed_parallelism,
                                      config.requested_num_threads);
    if (config.cch_prepare_only)
        prepare(config);
    else
        customize(config);
}
} // namespace osrm::contractor::cch
