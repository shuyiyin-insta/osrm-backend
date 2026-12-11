#ifndef OSRM_GPU_RESEARCH_DENSE_TAIL_CUH
#define OSRM_GPU_RESEARCH_DENSE_TAIL_CUH

#include "contractor/gpu_contractor_abi.h"
#include <cuda_runtime.h>
#include <math.h>

// Conservative dense-tail variant, NOT byte-identical to the frozen D1 contractor.
// No host graph decisions, host search, allocation, or CPU fallback lives here.
// The cap-512 dispatch policy can select different work than cap-128 E; preserving
// this sequential algorithm does NOT claim overall E/G output equality.
//
// Caller premises / launch contract:
// * The complete residual core is listed in strictly increasing original NodeID
//   order in nodes[0..k), k <= DENSE_TAIL_CAP. Every core node is eligible,
//   factor == 1. DENSE_TAIL_MIN_NODE_DOMAIN is a separate caller policy threshold:
//   preserve frozen D1 for original node domains n <= 128, not for residual k <= 128.
// * live contains unique, normalized directed arcs (FORWARD, optionally SHORTCUT),
//   with both endpoints in nodes. No native backward/mirrored input records.
// * nodes index allocated global_core/global_ranks arrays; there is deliberately no
//   renumbering. The caller owns array extents, stream ordering, and ABI publication.
// * Allocate matrix/valid/tail_archive for exactly k*k entries (no byte padding is
//   needed); initialize valid, stats, and error to zero. All buffers are disjoint.
// * Launch fillDenseTail<<<1,256>>>(...), wait and check error on the host, then
//   contractDenseTail<<<1,256>>>(...). Check both CUDA status and error before
//   publishing ANY results. Never run another writer against these buffers/error.
// * max_candidates bounds each sequential center's incoming*outgoing product,
//   matching the ordinary per-epoch allocation cap. Cumulative statistics are
//   checked separately for uint64 overflow. Other global offsets are explicit:
//   existing_archive_edges, rank_base, round_base. initial_live_edges is the exact
//   number of arcs supplied to fill, not the earlier pipeline's high-water mark.
// * Stats are tail-local. Merge rounds/candidates/witnesses/retained and the live
//   high-water mark into the caller's totals; append archived tail records separately.
//
// Failure is terminal and block-uniform. Previous centers may already have committed
// to temporary core/ranks; a failing center never does. Matrix/archive/stats may be
// partially modified on failure: the caller must discard the entire temporary result.
// Archive append order is intentionally unspecified; it is not native row order.

namespace osrm_gpu_research
{
using Edge = OsrmGpuEdge;
constexpr uint32_t DENSE_TAIL_CAP = 512;
constexpr uint32_t DENSE_TAIL_MIN_NODE_DOMAIN = 128;

struct DenseTailStats
{
    unsigned long long rounds;
    unsigned long long candidates;
    unsigned long long witnesses;
    unsigned long long retained;
    unsigned long long archived;
    unsigned long long max_live_edges;
};

struct DenseTailLimits
{
    uint64_t max_candidates;
    uint64_t max_live_edges;
    uint64_t max_output_edges;
    uint64_t max_rounds;
    uint64_t existing_archive_edges;
    uint64_t rank_base;
    uint64_t round_base;
    uint64_t initial_live_edges;
};

enum DenseTailError : uint32_t
{
    DENSE_TAIL_ENDPOINT = 2,
    DENSE_TAIL_PAYLOAD = 8,
    DENSE_TAIL_SUM = 32,
    DENSE_TAIL_INDEPENDENCE = 128,
    DENSE_TAIL_RESOURCE = 256
};

namespace dense_tail_detail
{
constexpr uint32_t ORIGINAL_MAX = (1u << 29) - 1;
constexpr uint32_t NATIVE_NODE_LIMIT = 0x7fffffffu;
constexpr uint64_t NATIVE_EDGE_LIMIT = uint64_t(0xffffffffu) - 1;
constexpr uint32_t F = OSRM_GPU_EDGE_FORWARD;
constexpr uint32_t B = OSRM_GPU_EDGE_BACKWARD;
constexpr uint32_t S = OSRM_GPU_EDGE_SHORTCUT;
static_assert(sizeof(Edge) == 32, "dense-tail center snapshots require 32-byte ABI edges");

__device__ __forceinline__ void fail(uint32_t *error, uint32_t bit) { atomicOr(error, bit); }

// Every thread must call this at the same phase boundary. The shared error latch
// makes all early exits uniform, including errors raised by another lane.
__device__ __forceinline__ bool syncFailed(uint32_t *error, uint32_t &block_error)
{
    __syncthreads();
    if (threadIdx.x == 0)
        block_error = *error;
    __syncthreads();
    return block_error != 0;
}

__device__ __forceinline__ bool sumFits(uint64_t a, uint64_t b, uint64_t limit)
{ return a <= limit && b <= limit - a; }

__device__ __forceinline__ uint32_t findNode(const uint32_t *nodes, uint32_t k, uint32_t node)
{
    uint32_t lo = 0, hi = k;
    while (lo < hi)
    {
        const uint32_t mid = lo + (hi - lo) / 2;
        if (nodes[mid] < node)
            lo = mid + 1;
        else
            hi = mid;
    }
    return lo < k && nodes[lo] == node ? lo : k;
}

__device__ __forceinline__ bool isPayloadValid(const Edge &e)
{
    return e.weight > 0 && e.weight < INT32_MAX && e.duration >= 0 &&
           uint32_t(e.duration) < (1u << 29) && isfinite(e.distance) && e.distance >= 0.0f &&
           e.original_edges > 0 && e.original_edges <= ORIGINAL_MAX && e.id < NATIVE_NODE_LIMIT &&
           (e.flags == F || e.flags == (F | S)) &&
           (!(e.flags & S) || (e.id != e.source && e.id != e.target));
}

// Validate ALL coherent sums before consulting a direct witness. In particular, a
// cheap direct edge does not excuse an overflowing through-center duration/distance.
__device__ __forceinline__ bool
makeCandidate(const Edge &in, const Edge &out, uint32_t original_center, Edge &q)
{
    const int64_t weight = int64_t(in.weight) + int64_t(out.weight);
    const int64_t duration = int64_t(in.duration) + int64_t(out.duration);
    const float distance = in.distance + out.distance;
    const uint64_t originals = uint64_t(in.original_edges) + uint64_t(out.original_edges);
    if (weight <= 0 || weight >= INT32_MAX || duration < 0 || duration >= (int64_t(1) << 29) ||
        !isfinite(distance) || distance < 0.0f)
        return false;
    q = {in.source,
         out.target,
         int32_t(weight),
         int32_t(duration),
         distance,
         original_center,
         uint32_t(originals < ORIGINAL_MAX ? originals : ORIGINAL_MAX),
         F | S};
    return true;
}

// The exact per-center append count and both output caps were checked by the whole
// block before this call. The extra bound guard also prevents an out-of-range store
// if an internal invariant ever breaks; an error never silently truncates output.
__device__ __forceinline__ void
archive(Edge e, Edge *tail_archive, DenseTailStats *stats, uint32_t slots, uint32_t *error)
{
    const unsigned long long at = atomicAdd(&stats->archived, 1ULL);
    if (at >= slots)
        fail(error, DENSE_TAIL_RESOURCE);
    else
        tail_archive[at] = e;
}
} // namespace dense_tail_detail

// Single-block, grid-stride over at most 262144 live arcs. A separate 32KiB
// shared bitmap (8192 uint32_t words) claims pairs atomically, so valid can remain
// an exact-sized uint8_t array. This storage never overlaps the contract kernel.
// Only block (0,0,0) participates if the caller supplies a larger grid. Thread
// blocks must be one-dimensional; <<<1,256>>> is the recommended fill launch.
static __global__ void fillDenseTail(const Edge *live,
                                     uint64_t m,
                                     const uint32_t *nodes,
                                     uint32_t k,
                                     Edge *matrix,
                                     uint8_t *valid,
                                     uint32_t *error)
{
    if (blockIdx.x != 0 || blockIdx.y != 0 || blockIdx.z != 0)
        return;
    if (blockDim.y != 1 || blockDim.z != 1)
    {
        if (threadIdx.x == 0 && threadIdx.y == 0 && threadIdx.z == 0)
            dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
        return;
    }

    __shared__ uint32_t claims[DENSE_TAIL_CAP * DENSE_TAIL_CAP / 32];
    __shared__ uint32_t block_error;
    if (threadIdx.x == 0)
    {
        if (k > DENSE_TAIL_CAP || m > uint64_t(k) * k || (k && (!nodes || !matrix || !valid)) ||
            (m && !live))
            dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
        if (k == 0 && m != 0)
            dense_tail_detail::fail(error, DENSE_TAIL_ENDPOINT);
    }
    if (dense_tail_detail::syncFailed(error, block_error))
        return;

    const uint32_t slots = k * k;
    for (uint32_t i = threadIdx.x; i < (slots + 31) / 32; i += blockDim.x)
        claims[i] = 0;
    for (uint32_t i = threadIdx.x; i < k; i += blockDim.x)
        if (nodes[i] >= dense_tail_detail::NATIVE_NODE_LIMIT || (i && nodes[i - 1] >= nodes[i]))
            dense_tail_detail::fail(error, DENSE_TAIL_ENDPOINT);
    for (uint32_t i = threadIdx.x; i < slots; i += blockDim.x)
        if (valid[i] != 0)
            dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
    if (dense_tail_detail::syncFailed(error, block_error))
        return;

    for (uint64_t i = threadIdx.x; i < m; i += blockDim.x)
    {
        const Edge e = live[i];
        const uint32_t source = dense_tail_detail::findNode(nodes, k, e.source);
        const uint32_t target = dense_tail_detail::findNode(nodes, k, e.target);
        if (source == k || target == k)
        {
            dense_tail_detail::fail(error, DENSE_TAIL_ENDPOINT);
            continue;
        }
        if (!dense_tail_detail::isPayloadValid(e))
        {
            dense_tail_detail::fail(error, DENSE_TAIL_PAYLOAD);
            continue;
        }
        const uint32_t at = source * k + target;
        const uint32_t bit = 1u << (at & 31);
        if (atomicOr(&claims[at >> 5], bit) & bit)
        {
            dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
            continue;
        }
        matrix[at] = e; // Publish one coherent record, never metric-wise minima.
        valid[at] = 1;
    }
    // No conditional returns in the per-edge loop; every lane joins on failure.
    if (dense_tail_detail::syncFailed(error, block_error))
        return;
}

// Exactly <<<1,256>>>. Declared shared state is 43568 bytes at cap 512, below
// 48KiB: 32768 snapshots + 4096 keys + 512 active + 2048 degrees + 4096 compact
// neighbor indices + 48 scalar bytes. matrix AND valid remain global. Each ordered
// pair has one writer per phase; barriers separate validation, snapshots, through
// updates and deletion. Only initialization scans k*k; per-center selection and
// snapshots/deletion scan O(k), and through work visits only in_degree*out_degree.
static __global__ void contractDenseTail(uint32_t k,
                                         const uint32_t *nodes,
                                         Edge *matrix,
                                         uint8_t *valid,
                                         Edge *tail_archive,
                                         DenseTailStats *stats,
                                         uint32_t *error,
                                         uint8_t *global_core,
                                         uint32_t *global_ranks,
                                         DenseTailLimits limits)
{
    if (blockIdx.x != 0 || blockIdx.y != 0 || blockIdx.z != 0)
        return;
    if (gridDim.x != 1 || gridDim.y != 1 || gridDim.z != 1 || blockDim.x != 256 ||
        blockDim.y != 1 || blockDim.z != 1)
    {
        if (threadIdx.x == 0 && threadIdx.y == 0 && threadIdx.z == 0)
            dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
        return;
    }

    __shared__ uint8_t active[DENSE_TAIL_CAP];
    __shared__ uint32_t degree[DENSE_TAIL_CAP];
    __shared__ uint32_t incoming_nodes[DENSE_TAIL_CAP];
    __shared__ uint32_t outgoing_nodes[DENSE_TAIL_CAP];
    __shared__ Edge incoming[DENSE_TAIL_CAP];
    __shared__ Edge outgoing[DENSE_TAIL_CAP];
    __shared__ unsigned long long keys[DENSE_TAIL_CAP];
    __shared__ uint32_t block_error;
    __shared__ uint32_t live_count, center, in_degree, out_degree, incident;
    __shared__ uint32_t round_witnesses, round_retained, inserted, next_live;
    __shared__ unsigned long long archive_end;

    if (threadIdx.x == 0)
    {
        live_count = 0;
        if (k > DENSE_TAIL_CAP || !stats ||
            (k && (!nodes || !matrix || !valid || !tail_archive || !global_core || !global_ranks)))
            dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
    }
    if (dense_tail_detail::syncFailed(error, block_error))
        return;

    const uint32_t slots = k * k;
    for (uint32_t v = threadIdx.x; v < DENSE_TAIL_CAP; v += blockDim.x)
    {
        active[v] = v < k;
        degree[v] = 0;
        if (v < k)
        {
            if (nodes[v] >= dense_tail_detail::NATIVE_NODE_LIMIT || (v && nodes[v - 1] >= nodes[v]))
                dense_tail_detail::fail(error, DENSE_TAIL_ENDPOINT);
            else if (global_core[nodes[v]] != 1)
                dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
        }
    }
    // Initialize nonself incidence degrees once, in the validated matrix scan.
    // No degree is consumed unless the entire scan passes its uniform error gate.
    __syncthreads(); // All zeroed degrees precede the shared atomic increments.
    uint32_t local_live = 0;
    for (uint32_t at = threadIdx.x; at < slots; at += blockDim.x)
    {
        const uint8_t present = valid[at];
        if (present > 1)
            dense_tail_detail::fail(error, DENSE_TAIL_PAYLOAD);
        if (present)
        {
            ++local_live;
            const Edge e = matrix[at];
            if (e.source != nodes[at / k] || e.target != nodes[at % k])
                dense_tail_detail::fail(error, DENSE_TAIL_ENDPOINT);
            if (!dense_tail_detail::isPayloadValid(e))
                dense_tail_detail::fail(error, DENSE_TAIL_PAYLOAD);
            const uint32_t u = at / k, v = at % k;
            if (u != v)
            {
                atomicAdd(&degree[u], 1u);
                atomicAdd(&degree[v], 1u);
            }
        }
    }
    if (local_live)
        atomicAdd(&live_count, local_live);
    if (dense_tail_detail::syncFailed(error, block_error))
        return;

    if (threadIdx.x == 0)
    {
        if (stats->rounds || stats->candidates || stats->witnesses || stats->retained ||
            stats->archived || stats->max_live_edges)
            dense_tail_detail::fail(error,
                                    DENSE_TAIL_INDEPENDENCE); // Stats must be fresh, not totals.
        if (limits.initial_live_edges != live_count)
            dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
        if (limits.initial_live_edges > slots || live_count > limits.max_live_edges ||
            live_count > dense_tail_detail::NATIVE_EDGE_LIMIT ||
            limits.existing_archive_edges > limits.max_output_edges ||
            limits.existing_archive_edges > dense_tail_detail::NATIVE_EDGE_LIMIT ||
            limits.round_base > limits.max_rounds)
            dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
    }
    if (dense_tail_detail::syncFailed(error, block_error))
        return;
    if (threadIdx.x == 0)
        stats->max_live_edges = live_count;

    for (uint32_t completed = 0; completed < k; ++completed)
    {
        // Exact min(nonself directed degree, original ID), in O(k) work. Each
        // surviving directed nonself arc contributes one to each endpoint; loops
        // never affect priority. Inactive slots retain the all-ones sentinel.
        for (uint32_t v = threadIdx.x; v < DENSE_TAIL_CAP; v += blockDim.x)
        {
            unsigned long long key = ~0ULL;
            if (v < k && active[v])
                key = (static_cast<unsigned long long>(degree[v]) << 32) | nodes[v];
            keys[v] = key;
        }
        if (threadIdx.x == 0)
        {
            center = DENSE_TAIL_CAP;
            in_degree = out_degree = incident = 0;
            round_witnesses = round_retained = inserted = 0;
        }
        __syncthreads(); // All 512 keys are initialized before the reduction.
        for (uint32_t stride = DENSE_TAIL_CAP / 2; stride; stride >>= 1)
        {
            if (threadIdx.x < stride && keys[threadIdx.x + stride] < keys[threadIdx.x])
                keys[threadIdx.x] = keys[threadIdx.x + stride];
            __syncthreads();
        }
        // k can exceed blockDim.x: include dense indices 256..511 as well.
        for (uint32_t v = threadIdx.x; v < k; v += blockDim.x)
            if (active[v] && nodes[v] == uint32_t(keys[0]))
                center = v; // Unique original IDs make this a single writer.
        __syncthreads();
        if (threadIdx.x == 0 && center == DENSE_TAIL_CAP)
            dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
        if (dense_tail_detail::syncFailed(error, block_error))
            return;

        const uint32_t c = center;
        // The center's global valid row/column and these Edge snapshots stay
        // immutable until all through-pairs AND archive writes have completed.
        // Each vertex is gathered once; atomic reservations may permute compact
        // lists but cannot duplicate a (u,v) pair or change any arc decision.
        for (uint32_t v = threadIdx.x; v < k; v += blockDim.x)
        {
            const bool has_out = valid[c * k + v] != 0;
            const bool has_in = valid[v * k + c] != 0;
            if ((has_in || has_out) && !active[v])
                dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
            if (has_out)
                outgoing[v] = matrix[c * k + v];
            if (has_in)
                incoming[v] = matrix[v * k + c];
            if (v != c)
            {
                if (has_in)
                    incoming_nodes[atomicAdd(&in_degree, 1u)] = v;
                if (has_out)
                    outgoing_nodes[atomicAdd(&out_degree, 1u)] = v;
            }
            const uint32_t count = uint32_t(has_out) + uint32_t(has_in && v != c);
            if (count)
                atomicAdd(&incident, count); // Includes a self-loop only once.
        }
        __syncthreads();
        const uint64_t product = uint64_t(in_degree) * uint64_t(out_degree);
        if (threadIdx.x == 0)
        {
            // All additions are checked in wide arithmetic BEFORE mutation/writes.
            if (product > limits.max_candidates ||
                !dense_tail_detail::sumFits(stats->candidates, product, UINT64_MAX) ||
                !dense_tail_detail::sumFits(
                    limits.round_base, uint64_t(completed) + 1, limits.max_rounds) ||
                !dense_tail_detail::sumFits(
                    limits.rank_base, completed, dense_tail_detail::NATIVE_EDGE_LIMIT))
                dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
            if (degree[c] != in_degree + out_degree || incident > live_count)
                dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
            if (!dense_tail_detail::sumFits(stats->archived, incident, slots))
                dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
            else
            {
                archive_end = stats->archived + incident;
                if (!dense_tail_detail::sumFits(
                        limits.existing_archive_edges, archive_end, limits.max_output_edges) ||
                    !dense_tail_detail::sumFits(limits.existing_archive_edges,
                                                archive_end,
                                                dense_tail_detail::NATIVE_EDGE_LIMIT))
                    dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
            }
        }
        if (dense_tail_detail::syncFailed(error, block_error))
            return;

        uint32_t local_witnesses = 0, local_retained = 0, local_inserted = 0;
        // A zero product enters no iteration, so division by out_degree is safe.
        // Excluding c from both lists removes self-loop factors, NOT u == v cycles.
        for (uint32_t pair = threadIdx.x; pair < product; pair += blockDim.x)
        {
            const uint32_t u = incoming_nodes[pair / out_degree];
            const uint32_t v = outgoing_nodes[pair % out_degree];
            const uint32_t at = u * k + v;
            Edge q;
            if (!dense_tail_detail::makeCandidate(incoming[u], outgoing[v], nodes[c], q))
            {
                dense_tail_detail::fail(error, DENSE_TAIL_SUM);
                continue;
            }
            // Only this lane owns (u,v). Its direct record was present BEFORE this
            // center's through-product: no other pair can write it. A valid loop is
            // nonempty; there is deliberately no implicit zero-distance witness.
            // Read only our owned validity byte, never another pair's mutable
            // byte (in particular no center-row/column tests in this phase).
            const bool had_direct = valid[at] != 0;
            if (had_direct && matrix[at].weight <= q.weight)
            {
                ++local_witnesses;
                continue;
            }
            ++local_retained;
            local_inserted += !had_direct;
            matrix[at] = q; // Replace the entire coherent payload, not just weight.
            valid[at] = 1;
            if (!had_direct && u != v)
            {
                // Distinct through-pairs can share endpoints. Only new nonself
                // arcs change degree; payload replacement and cycles do not.
                atomicAdd(&degree[u], 1u);
                atomicAdd(&degree[v], 1u);
            }
        }
        if (local_witnesses)
            atomicAdd(&round_witnesses, local_witnesses);
        if (local_retained)
            atomicAdd(&round_retained, local_retained);
        if (local_inserted)
            atomicAdd(&inserted, local_inserted);
        if (dense_tail_detail::syncFailed(error, block_error))
            return;

        if (threadIdx.x == 0)
        {
            const uint64_t surviving = uint64_t(live_count - incident) + inserted;
            if (uint64_t(round_witnesses) + round_retained != product ||
                inserted > round_retained || (completed + 1 == k && surviving != 0))
                dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
            if (surviving > slots || surviving > limits.max_live_edges ||
                surviving > dense_tail_detail::NATIVE_EDGE_LIMIT)
                dense_tail_detail::fail(error, DENSE_TAIL_RESOURCE);
            else
                next_live = uint32_t(surviving);
        }
        if (dense_tail_detail::syncFailed(error, block_error))
            return;

        // Archive old incident directed arcs only, never the newly-created pairs.
        // At the first eliminated endpoint each directed pair is archived once.
        // Output orientation puts BOTH directions in the center's native row.
        // Through insertions have finished. Validate every survivor's pending
        // degree decrement BEFORE deletion and any rank/core commit. No degree
        // changes between this check and deletion; underflow cannot be hidden.
        for (uint32_t v = threadIdx.x; v < k; v += blockDim.x)
        {
            const bool has_out = valid[c * k + v] != 0;
            const bool has_in = valid[v * k + c] != 0;
            // A bidirected neighbor loses two incidences, not one.
            const uint32_t removed = uint32_t(has_out) + uint32_t(has_in);
            if (v != c && active[v] && degree[v] < removed)
                dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
            if (has_out)
            {
                Edge e = outgoing[v];
                e.flags = (e.flags & dense_tail_detail::S) | dense_tail_detail::F;
                dense_tail_detail::archive(e, tail_archive, stats, slots, error);
            }
            if (v != c && has_in)
            {
                Edge e = incoming[v];
                const uint32_t source = e.source;
                e.source = e.target;
                e.target = source;
                e.flags = (e.flags & dense_tail_detail::S) | dense_tail_detail::B;
                dense_tail_detail::archive(e, tail_archive, stats, slots, error);
            }
        }
        __syncthreads();
        if (threadIdx.x == 0 && stats->archived != archive_end)
            dense_tail_detail::fail(error, DENSE_TAIL_INDEPENDENCE);
        if (dense_tail_detail::syncFailed(error, block_error))
            return;

        // No further operation can fail this center. Clear incident validity before
        // publishing core/rank, and synchronize before selecting the next center.
        for (uint32_t v = threadIdx.x; v < k; v += blockDim.x)
        {
            // Unique vertex writer; insertion atomics cannot overlap this phase.
            // These two incident bytes also belong only to this vertex writer.
            if (v != c)
            {
                const uint32_t removed =
                    uint32_t(valid[c * k + v] != 0) + uint32_t(valid[v * k + c] != 0);
                if (active[v])
                    degree[v] -= removed; // Validated before the uniform gate.
                valid[v * k + c] = 0;
            }
            valid[c * k + v] = 0;
        }
        __syncthreads();
        if (threadIdx.x == 0)
        {
            // All insertion atomics and survivor decrements are complete; only
            // now discard the center's degree and publish its rank/core removal.
            degree[c] = 0;
            active[c] = 0;
            global_ranks[nodes[c]] = uint32_t(limits.rank_base + completed);
            global_core[nodes[c]] = 0;
            stats->rounds += 1;
            stats->candidates += product;
            stats->witnesses += round_witnesses;
            stats->retained += round_retained;
            live_count = next_live;
            if (stats->max_live_edges < next_live)
                stats->max_live_edges = next_live;
        }
        __syncthreads();
    }
    // All k original nodes have native ranks; active/degree/valid and live_count
    // are zero. The caller still checks CUDA status AND error before publication.
    // There is no residual core export in this factor==1 variant.
}
} // namespace osrm_gpu_research

#endif // OSRM_GPU_RESEARCH_DENSE_TAIL_CUH
