// Tiled GPU contraction using bounded witness searches on an immutable epoch graph.
#include "contractor/gpu_contractor_abi.h"
#include "gpu_candidate_range.hpp"
#include "gpu_dense_tail.cuh"
#include "gpu_memory_budget.hpp"
#include "gpu_scratch_pool.hpp"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cuda_runtime.h>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thrust/copy.h>
#include <thrust/count.h>
#include <thrust/device_malloc_allocator.h>
#include <thrust/device_ptr.h>
#include <thrust/device_vector.h>
#include <thrust/execution_policy.h>
#include <thrust/fill.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/merge.h>
#include <thrust/scan.h>
#include <thrust/sequence.h>
#include <thrust/sort.h>
#include <thrust/system/cuda/execution_policy.h>
#include <thrust/transform.h>
#include <thrust/unique.h>
#include <type_traits>

namespace
{
using U = uint32_t;
using D = uint64_t;
using B = uint8_t;
using Edge = OsrmGpuEdge;
constexpr U EMPTY = 0xffffffffu, ORIG_MAX = (1u << 29) - 1;
constexpr U F = OSRM_GPU_EDGE_FORWARD, R = OSRM_GPU_EDGE_BACKWARD;
constexpr U S = OSRM_GPU_EDGE_SHORTCUT;
constexpr U FULL = 0xffffffffu, WARP = 32, WARPS = 4, CAP = 256;
constexpr D NATIVE_LIMIT = D(EMPTY) - 1; // leave the native invalid edge index unused
using Clock = std::chrono::steady_clock;
constexpr U WITNESS_ARCS = 3;

void need(bool ok, const char *why)
{
    if (!ok)
        throw std::runtime_error(why);
}
void check(cudaError_t value, const char *where)
{
    if (value != cudaSuccess)
        throw std::runtime_error(std::string(where) + ": " + cudaGetErrorString(value));
}
#define CUDA(x) check((x), #x)
void launched() { CUDA(cudaGetLastError()); }
struct CudaScratchBackend
{
    char *allocate(size_t bytes)
    {
        void *memory = nullptr;
        size_t free = 0, total = 0;
        CUDA(cudaMemGetInfo(&free, &total));
        constexpr size_t DRIVER_HEADROOM = size_t(256) * 1024 * 1024;
        need(bytes <= free && free - bytes >= DRIVER_HEADROOM,
             "tiled-memory driver/external-use headroom exhausted before allocation");
        CUDA(cudaMalloc(&memory, bytes));
        return static_cast<char *>(memory);
    }
    void release(char *memory) noexcept
    {
        if (memory)
            cudaFree(memory);
    }
};

using DeviceBudget = osrm_gpu_research::GpuMemoryBudget<CudaScratchBackend>;
thread_local DeviceBudget *active_device_budget = nullptr;

// All vector capacities and active/cached Thrust scratch use this one owner.
template <class T> struct BudgetAllocator : thrust::device_malloc_allocator<T>
{
    using Base = thrust::device_malloc_allocator<T>;
    using pointer = typename Base::pointer;
    using const_pointer = typename Base::const_pointer;
    using size_type = typename Base::size_type;
    using propagate_on_container_swap = std::true_type;
    using propagate_on_container_move_assignment = std::true_type;
    using is_always_equal = std::false_type;
    template <class V> struct rebind
    {
        using other = BudgetAllocator<V>;
    };
    DeviceBudget *budget;
    BudgetAllocator() noexcept : budget(active_device_budget) {}
    template <class V>
    BudgetAllocator(const BudgetAllocator<V> &other) noexcept : budget(other.budget)
    {
    }
    pointer allocate(size_type count, const_pointer = const_pointer{})
    {
        need(budget, "no invocation-local GPU allocation budget");
        need(count <= size_t(std::numeric_limits<ptrdiff_t>::max()) / sizeof(T),
             "budgeted vector allocation overflow");
        return pointer(reinterpret_cast<T *>(budget->allocate(count * sizeof(T))));
    }
    void deallocate(pointer pointer_value, size_type) noexcept
    {
        if (budget)
            budget->release(reinterpret_cast<char *>(thrust::raw_pointer_cast(pointer_value)));
    }
    template <class V> bool operator==(const BudgetAllocator<V> &other) const noexcept
    { return budget == other.budget; }
    template <class V> bool operator!=(const BudgetAllocator<V> &other) const noexcept
    { return !(*this == other); }
};
template <class T> using Vec = thrust::device_vector<T, BudgetAllocator<T>>;
struct DeviceBudgetScope
{
    DeviceBudget &budget;
    DeviceBudget *previous;
    D tile_capacity;
    DeviceBudgetScope(DeviceBudget &owner, D tile) noexcept
        : budget(owner), previous(active_device_budget), tile_capacity(tile)
    { active_device_budget = &budget; }
    ~DeviceBudgetScope() noexcept
    {
        active_device_budget = previous;
        std::fprintf(stderr,
                     "GPU tiled-memory-v1: tile_capacity=%llu device_budget_bytes=%llu "
                     "peak_owned_capacity_bytes=%llu final_owned_capacity_bytes=%llu "
                     "accounting_errors=%llu cpu_searches=0\n",
                     static_cast<unsigned long long>(tile_capacity),
                     static_cast<unsigned long long>(budget.limit_bytes()),
                     static_cast<unsigned long long>(budget.peak_allocated_bytes()),
                     static_cast<unsigned long long>(budget.allocated_bytes()),
                     static_cast<unsigned long long>(budget.accounting_errors()));
        std::fflush(stderr);
    }
};
D tiledOption(const char *name, D fallback)
{
    const char *text = std::getenv(name);
    if (!text)
        return fallback;
    D value = 0;
    const char *end = text + std::strlen(text);
    const auto parsed = std::from_chars(text, end, value);
    need(parsed.ec == std::errc{} && parsed.ptr == end && text != end && value > 0,
         "tiled-memory options must be positive uint64 decimal integers");
    return value;
}

template <class T> T *ptr(Vec<T> &v) { return thrust::raw_pointer_cast(v.data()); }
template <class T> const T *ptr(const Vec<T> &v) { return thrust::raw_pointer_cast(v.data()); }
template <class T> size_t checkedSize(D count)
{
    need(count <= D(std::numeric_limits<ptrdiff_t>::max()) / sizeof(T),
         "allocation/index byte count overflow");
    return size_t(count);
}
template <class T> void resize(Vec<T> &v, D count) { v.resize(checkedSize<T>(count)); }
// Empty-vector swap releases capacity; clear()/resize(0) deliberately do not.
template <class T> void discard(Vec<T> &v) { Vec<T>().swap(v); }
D add(D a, D b)
{
    need(b <= std::numeric_limits<D>::max() - a, "count overflow");
    return a + b;
}
U blocks(D count, U threads = 256)
{ return U(std::min<D>(65535, (count + threads - 1) / threads)); }
D scalar(const Vec<D> &v, D index)
{
    D value = 0;
    CUDA(cudaMemcpy(&value, ptr(v) + index, sizeof(value), cudaMemcpyDeviceToHost));
    return value;
}
template <class Execution> void prefix(Vec<D> &v, Execution &execution)
{ thrust::exclusive_scan(execution, v.begin(), v.end(), v.begin(), D(0)); }
struct ObservedMemory
{
    D maximum = 0;
    void sample()
    {
        CUDA(cudaDeviceSynchronize());
        size_t free = 0, total = 0;
        CUDA(cudaMemGetInfo(&free, &total));
        maximum = std::max(maximum, D(total - free));
    }
};
// GPU failure bits are checked before any epoch publication or ABI publication.
enum Error : U
{
    MASK = 1,
    ENDPOINT = 2,
    NONCORE_EDGE = 4,
    PAYLOAD = 8,
    FLAGS = 16,
    SUM = 32,
    CERTIFICATE = 64,
    INDEPENDENCE = 128,
    RESOURCE = 256
};
__device__ void fail(U *error, U bit) { atomicOr(error, bit); }
void errors(const Vec<U> &error)
{
    U value = 0;
    CUDA(cudaMemcpy(&value, ptr(error), sizeof(value), cudaMemcpyDeviceToHost));
    if (value)
    {
        char message[240];
        std::snprintf(message,
                      sizeof(message),
                      "GPU validation failure bits=0x%x (mask=1 endpoint=2 noncore=4 "
                      "payload=8 flags=16 sum=32 certificate=64 independence=128 resource=256)",
                      value);
        throw std::runtime_error(message);
    }
}
__host__ __device__ U floatBits(float f)
{
    union
    {
        float f;
        U u;
    } bits;
    bits.f = f;
    return bits.u;
}
// A single total order for whole records; no componentwise metric minima.
struct EdgeLess
{
    __host__ __device__ bool operator()(const Edge &a, const Edge &b) const
    {
        if (a.source != b.source)
            return a.source < b.source;
        if (a.target != b.target)
            return a.target < b.target;
        if (a.weight != b.weight)
            return a.weight < b.weight;
        if ((a.flags & S) != (b.flags & S))
            return (a.flags & S) < (b.flags & S);
        if (a.id != b.id)
            return a.id < b.id;
        if (a.duration != b.duration)
            return a.duration < b.duration;
        if (a.distance != b.distance)
            return a.distance < b.distance;
        if (floatBits(a.distance) != floatBits(b.distance))
            return floatBits(a.distance) < floatBits(b.distance);
        if (a.original_edges != b.original_edges)
            return a.original_edges < b.original_edges;
        return a.flags < b.flags;
    }
};
struct SamePair
{
    __host__ __device__ bool operator()(const Edge &a, const Edge &b) const
    { return a.source == b.source && a.target == b.target; }
};
template <class Execution> void canonicalize(Vec<Edge> &edges, Execution &execution)
{
    thrust::sort(execution, edges.begin(), edges.end(), EdgeLess{});
    edges.erase(thrust::unique(execution, edges.begin(), edges.end(), SamePair{}), edges.end());
}
__global__ void initialize(U n, const B *core, const B *eligible, U *ranks, D *counts, U *error)
{
    for (D i = D(blockIdx.x) * blockDim.x + threadIdx.x; i <= D(n); i += D(gridDim.x) * blockDim.x)
    {
        counts[i] = 0;
        if (i < n)
        {
            if (core[i] > 1 || eligible[i] > 1)
                fail(error, MASK);
            ranks[i] = EMPTY;
            counts[i] = core[i] && eligible[i];
        }
    }
}
__device__ bool validPayload(const Edge &e, U n)
{
    return e.weight > 0 && e.weight < INT32_MAX && e.duration >= 0 && U(e.duration) < (1u << 29) &&
           isfinite(e.distance) && e.distance >= 0 && e.original_edges > 0 && e.id < U(INT32_MAX) &&
           (!(e.flags & S) || (e.id < n && e.id != e.source && e.id != e.target));
}
__global__ void normalizeCounts(const Edge *input, D count, U n, const B *core, D *counts, U *error)
{
    for (D i = D(blockIdx.x) * blockDim.x + threadIdx.x; i <= count; i += D(gridDim.x) * blockDim.x)
    {
        counts[i] = 0;
        if (i == count)
            continue;
        const Edge e = input[i];
        if (e.source >= n || e.target >= n)
        {
            fail(error, ENDPOINT);
            continue;
        }
        if (!core[e.source] || !core[e.target])
            fail(error, NONCORE_EDGE);
        if (!validPayload(e, n))
            fail(error, PAYLOAD);
        if ((e.flags & ~(S | F | R)) || !(e.flags & (F | R)))
            fail(error, FLAGS);
        counts[i] = (e.source == e.target) ? D(bool(e.flags & (F | R)))
                                           : D(bool(e.flags & F)) + D(bool(e.flags & R));
    }
}
__global__ void normalize(const Edge *input, D count, const D *offsets, Edge *output)
{
    for (D i = D(blockIdx.x) * blockDim.x + threadIdx.x; i < count; i += D(gridDim.x) * blockDim.x)
    {
        Edge e = input[i];
        e.original_edges = min(e.original_edges, ORIG_MAX);
        D at = offsets[i];
        if ((e.flags & F) || e.source == e.target)
        {
            Edge out = e;
            out.flags = (e.flags & S) | F;
            output[at++] = out;
        }
        if ((e.flags & R) && e.source != e.target)
        {
            const U old = e.source;
            e.source = e.target;
            e.target = old;
            e.flags = (e.flags & S) | F;
            output[at] = e;
        }
    }
}
struct IncomingTarget
{
    __host__ __device__ U operator()(const Edge &edge) const { return edge.target; }
};
struct Graph
{
    const Edge *edges;
    const D *out, *in;
    const U *incoming;
    D m;
};
__global__ void csrOffsets(Graph g, U n, D *out, D *in)
{
    for (D node = D(blockIdx.x) * blockDim.x + threadIdx.x; node <= D(n);
         node += D(gridDim.x) * blockDim.x)
    {
        D a = 0, b = g.m;
        while (a < b)
        {
            const D mid = a + (b - a) / 2;
            if (g.edges[mid].source < node)
                a = mid + 1;
            else
                b = mid;
        }
        out[node] = a;
        a = 0;
        b = g.m;
        while (a < b)
        {
            const D mid = a + (b - a) / 2;
            if (g.edges[g.incoming[mid]].target < node)
                a = mid + 1;
            else
                b = mid;
        }
        in[node] = a;
    }
}
struct CSR
{
    Vec<D> out, in;
    Vec<U> incoming, targets;
    template <class Execution> void build(const Vec<Edge> &edges, U n, Execution &execution)
    {
        need(edges.size() <= NATIVE_LIMIT, "native live arc index capacity exceeded");
        resize(out, D(n) + 1);
        resize(in, D(n) + 1);
        resize(incoming, edges.size());
        thrust::sequence(execution, incoming.begin(), incoming.end(), U(0));
        // Live arcs are canonical (source,target) sorted. Stable target sorting
        // preserves source order within each incoming row without pointer comparisons.
        resize(targets, edges.size());
        thrust::transform(execution, edges.begin(), edges.end(), targets.begin(), IncomingTarget{});
        thrust::stable_sort_by_key(execution, targets.begin(), targets.end(), incoming.begin());
        const Graph g{ptr(edges), ptr(out), ptr(in), ptr(incoming), edges.size()};
        csrOffsets<<<blocks(D(n) + 1), 256>>>(g, n, ptr(out), ptr(in));
        launched();
    }
    Graph graph(const Vec<Edge> &edges) const
    { return {ptr(edges), ptr(out), ptr(in), ptr(incoming), edges.size()}; }
};
// Loops are kept in the graph/archive but excluded from conflicts and through-pairs.
__global__ void priorities(
    Graph g, U n, const B *core, const B *eligible, D *key, D *in_loop, D *out_loop, D *out_degree)
{
    for (D v = D(blockIdx.x) * blockDim.x + threadIdx.x; v < n; v += D(gridDim.x) * blockDim.x)
    {
        D il = ~D(0), ol = ~D(0);
        for (D i = g.out[v]; i < g.out[v + 1]; ++i)
            if (g.edges[i].target == v)
                ol = i;
        for (D i = g.in[v]; i < g.in[v + 1]; ++i)
            if (g.edges[g.incoming[i]].source == v)
                il = i;
        const D od = g.out[v + 1] - g.out[v] - D(ol != ~D(0));
        const D id = g.in[v + 1] - g.in[v] - D(il != ~D(0));
        // Unique directed pairs, n <= 2^31 => id+od <= 2^32-2.
        key[v] = core[v] && eligible[v] ? (((id + od) << 32) | v) : ~D(0);
        in_loop[v] = il;
        out_loop[v] = ol;
        out_degree[v] = od;
    }
}
__device__ D neighborhoodMin(Graph g, U v, const D *values)
{
    D best = values[v];
    for (D i = g.out[v]; i < g.out[D(v) + 1]; ++i)
        best = min(best, values[g.edges[i].target]);
    for (D i = g.in[v]; i < g.in[D(v) + 1]; ++i)
        best = min(best, values[g.edges[g.incoming[i]].source]);
    return best;
}
__global__ void firstMin(Graph g, U n, const D *key, D *neighbor)
{
    for (D v = D(blockIdx.x) * blockDim.x + threadIdx.x; v < n; v += D(gridDim.x) * blockDim.x)
        neighbor[v] = neighborhoodMin(g, U(v), key);
}
__global__ void select(U n, const D *key, const D *neighbor, B *selected, D *counts)
{
    for (D v = D(blockIdx.x) * blockDim.x + threadIdx.x; v <= D(n); v += D(gridDim.x) * blockDim.x)
    {
        counts[v] = 0;
        if (v < n)
        {
            // Distance-one independence: shared unselected neighbors are legal.
            // Witnesses still exclude every selected center in the frozen epoch.
            selected[v] = key[v] != ~D(0) && key[v] == neighbor[v];
            counts[v] = selected[v];
        }
    }
}
__global__ void pairCounts(
    Graph g, U n, const B *selected, const D *in_loop, const D *out_degree, D *counts, U *error)
{
    for (D v = D(blockIdx.x) * blockDim.x + threadIdx.x; v <= D(n); v += D(gridDim.x) * blockDim.x)
    {
        counts[v] = 0;
        if (v < n && selected[v])
        {
            // Validate all selected-selected arcs, even in zero-through-pair epochs.
            for (D i = g.out[v]; i < g.out[v + 1]; ++i)
                if (g.edges[i].target != v && selected[g.edges[i].target])
                    fail(error, INDEPENDENCE);
            const D id = g.in[v + 1] - g.in[v] - D(in_loop[v] != ~D(0));
            counts[v] = id * out_degree[v];
        }
    }
    // sum(id*od) <= m*m < 2^64 because native live m < 2^32.
}
__global__ void makePairsRange(Graph g,
                               U n,
                               D base,
                               D count,
                               const D *offsets,
                               const D *in_loop,
                               const D *out_loop,
                               const D *out_degree,
                               const B *selected,
                               Edge *pairs,
                               U *error)
{
    for (D i = D(blockIdx.x) * blockDim.x + threadIdx.x; i < count; i += D(gridDim.x) * blockDim.x)
    {
        const D global = base + i; // host checked: count <= candidates - base
        const U center = osrm_gpu_research::candidateCenter(offsets, n, global);
        const D local = global - offsets[center], od = out_degree[center];
        D ip = g.in[center] + local / od, op = g.out[center] + local % od;
        if (ip >= in_loop[center])
            ++ip;
        if (op >= out_loop[center])
            ++op;
        const Edge a = g.edges[g.incoming[ip]], b = g.edges[op];
        const int64_t weight = int64_t(a.weight) + b.weight;
        const int64_t duration = int64_t(a.duration) + b.duration;
        const float distance = a.distance + b.distance;
        if (weight <= 0 || weight >= INT32_MAX || duration < 0 || duration >= (int64_t(1) << 29) ||
            !isfinite(distance))
            fail(error, SUM);
        if (!selected[center] || selected[a.source] || selected[b.target])
            fail(error, INDEPENDENCE);
        pairs[i] = {a.source,
                    b.target,
                    (weight > 0 && weight < INT32_MAX) ? int32_t(weight) : 1,
                    (duration >= 0 && duration < (int64_t(1) << 29)) ? int32_t(duration) : 0,
                    distance,
                    center,
                    U(min(D(ORIG_MAX), D(a.original_edges) + b.original_edges)),
                    S | F};
    }
}

// Immutable canonical CSR has exactly one whole winning record per (source,target).
__device__ D findCanonicalArc(Graph g, U source, U target)
{
    D lo = g.out[source], hi = g.out[D(source) + 1];
    const D end = hi;
    while (lo < hi)
    {
        const D mid = lo + (hi - lo) / 2;
        if (g.edges[mid].target < target)
            lo = mid + 1;
        else
            hi = mid;
    }
    return lo < end && g.edges[lo].target == target ? lo : ~D(0);
}

// Estimate fill, not just the raw Cartesian product. Sixteen stratified pairs
// per vertex; direct and bounded two-arc OLD-graph witnesses exclude the center.
// This affects ordering only. Suppression still requires normal checked
// certificates excluding the entire selected batch. No CPU search is used.
__global__ void retainedPriorities(Graph g,
                                   U n,
                                   const B *eligible,
                                   D *key,
                                   const D *in_loop,
                                   const D *out_loop,
                                   const D *out_degree)
{
    const U lane = threadIdx.x % WARP, warp = threadIdx.x / WARP;
    for (D v = D(blockIdx.x) * WARPS + warp; v < n; v += D(gridDim.x) * WARPS)
    {
        if (key[v] == ~D(0))
            continue; // Warp-uniform: not a live eligible center.
        const D id = g.in[v + 1] - g.in[v] - D(in_loop[v] != ~D(0));
        const D od = out_degree[v], total = id * od;
        const U samples = U(min(total, D(16)));
        bool witnessed = false;
        if (lane < samples)
        {
            // Midpoint strata without total*(2*lane+1) overflow.
            const D local = (total / samples) * lane + ((total % samples) * lane) / samples +
                            total / samples / 2;
            D ip = g.in[v] + local / od, op = g.out[v] + local % od;
            if (ip >= in_loop[v])
                ++ip;
            if (op >= out_loop[v])
                ++op;
            const Edge a = g.edges[g.incoming[ip]], b = g.edges[op];
            const D bound = D(U(a.weight)) + U(b.weight);
            const D direct = findCanonicalArc(g, a.source, b.target);
            witnessed = direct != ~D(0) && D(U(g.edges[direct].weight)) <= bound;
            const D begin = g.out[a.source], degree = g.out[D(a.source) + 1] - begin;
            const U probes = U(min(degree, D(8)));
            for (U k = 0; k < probes && !witnessed; ++k)
            {
                // Stratified outgoing probes avoid favoring low original IDs.
                const D eid = begin + (degree / probes) * k + ((degree % probes) * k) / probes;
                const Edge first = g.edges[eid];
                if (first.target == v || !eligible[first.target] || D(U(first.weight)) >= bound)
                    continue;
                const D last = findCanonicalArc(g, first.target, b.target);
                if (last != ~D(0) && D(U(first.weight)) + U(g.edges[last].weight) <= bound)
                    witnessed = true;
            }
        }
        const U missing = __popc(__ballot_sync(FULL, lane < samples && !witnessed));
        if (lane == 0)
        {
            const D estimate = samples ? (total / samples) * missing +
                                             ((total % samples) * missing + samples - 1) / samples
                                       : 0;
            const int64_t raw = int64_t(estimate) - int64_t(id + od);
            const int64_t low = -2147483648LL, high = 2147483647LL;
            const int64_t clipped = raw < low ? low : (raw > high ? high : raw);
            key[v] = (D(clipped - low) << 32) | U(v);
        }
    }
}

struct Certificate
{
    U cost, length, arc[WITNESS_ARCS];
};
__device__ U hashNode(U node)
{
    node ^= node >> 16;
    node = (node * U(0x45d9f3b)) & U(0x7fffffff);
    node ^= node >> 15;
    node = (node * U(0x45d9f3b)) & U(0x7fffffff);
    return node ^ (node >> 16);
}

// One warp per candidate checks for a canonical closing arc. The first-hop frontier
// keeps one cheapest (cost, arc) per bucket. A full bucket or exhausted scan budget
// may lose witnesses, but cannot suppress a shortcut without a valid certificate.
__global__ void selectiveShallow(Graph g,
                                 const Edge *pairs,
                                 D count,
                                 const B *eligible,
                                 const B *selected,
                                 U hops,
                                 U capacity,
                                 U scan_budget,
                                 Certificate *certificates)
{
    __shared__ unsigned long long frontier[WARPS][CAP];
    const U lane = threadIdx.x % WARP, warp = threadIdx.x / WARP;
    for (D qi = D(blockIdx.x) * WARPS + warp; qi < count; qi += D(gridDim.x) * WARPS)
    {
        const Edge q = pairs[qi];
        U hit = 0;
        if (lane == 0)
        {
            certificates[qi] = {0, 0, {}};
            if (hops && capacity && scan_budget && !selected[q.source] && !selected[q.target])
            {
                const D arc = findCanonicalArc(g, q.source, q.target);
                if (arc != ~D(0) && g.edges[arc].weight <= q.weight)
                {
                    Certificate c{};
                    c.cost = U(g.edges[arc].weight);
                    c.length = 1;
                    c.arc[0] = U(arc);
                    certificates[qi] = c;
                    hit = 1;
                }
            }
        }
        hit = __shfl_sync(FULL, hit, 0);
        if (hit || hops < 2 || !capacity || !scan_budget)
            continue;
        for (U i = lane; i < capacity; i += WARP)
            frontier[warp][i] = ~0ULL;
        __syncwarp();
        U scans = 0;
        bool found = false;
        // stage one scans source -> first intermediate, stage two scans a
        // bounded distinct first intermediate -> second intermediate.
        for (U stage = 1; stage < hops && stage <= 2 && !found; ++stage)
        {
            const U parents = stage == 1 ? 1 : capacity;
            for (U p = 0; p < parents && scans < scan_budget && !found; ++p)
            {
                U parent = q.source, parent_cost = 0, first_arc = EMPTY;
                if (stage == 2)
                {
                    const D entry = D(frontier[warp][p]);
                    if (entry == ~D(0))
                        continue;
                    first_arc = U(entry);
                    parent_cost = U(entry >> 32);
                    parent = g.edges[first_arc].target;
                }
                if (selected[parent] || (stage > 1 && !eligible[parent]))
                    continue;
                const D begin = g.out[parent], end = g.out[D(parent) + 1];
                for (D base = begin; base < end && scans < scan_budget; base += WARP)
                {
                    const U taken = U(min(D(WARP), min(end - base, D(scan_budget - scans))));
                    const D eid = base + lane;
                    bool valid = lane < taken;
                    U node = EMPTY, cost = 0, length = 0;
                    D closing = ~D(0);
                    if (valid)
                    {
                        const Edge e = g.edges[eid];
                        node = e.target;
                        const D sum = D(parent_cost) + U(e.weight);
                        valid = !selected[node] && sum <= U(q.weight) &&
                                (eligible[node] || node == q.target);
                        cost = valid ? U(sum) : 0;
                        if (valid && node == q.target)
                            length = stage;
                        else if (valid && eligible[node] && cost < U(q.weight))
                        {
                            closing = findCanonicalArc(g, node, q.target);
                            if (closing != ~D(0) && !selected[q.target] &&
                                D(cost) + U(g.edges[closing].weight) <= U(q.weight))
                            {
                                cost += U(g.edges[closing].weight);
                                length = stage + 1;
                            }
                        }
                    }
                    const U winners = __ballot_sync(FULL, length != 0);
                    if (winners)
                    {
                        const U winner = U(__ffs(winners) - 1);
                        if (lane == winner)
                        {
                            Certificate c{};
                            c.cost = cost;
                            c.length = length;
                            if (stage == 2)
                                c.arc[0] = first_arc;
                            c.arc[stage - 1] = U(eid);
                            if (length > stage)
                                c.arc[stage] = U(closing);
                            certificates[qi] = c;
                        }
                        found = true;
                    }
                    if (!found && stage == 1 && hops >= 3 && valid && eligible[node])
                    {
                        const U bucket = hashNode(node) % capacity;
                        const unsigned long long entry =
                            (static_cast<unsigned long long>(cost) << 32) | U(eid);
                        atomicMin(&frontier[warp][bucket], entry);
                    }
                    scans += taken;
                    __syncwarp();
                    if (found)
                        break;
                }
            }
            __syncwarp(); // Freeze all first-hop buckets before reading them.
        }
        __syncwarp();
    }
}

__global__ void validateCertificates(Graph g,
                                     const Edge *pairs,
                                     D count,
                                     const B *eligible,
                                     const B *selected,
                                     U hops,
                                     const Certificate *certs,
                                     U *error)
{
    for (D i = D(blockIdx.x) * blockDim.x + threadIdx.x; i < count; i += D(gridDim.x) * blockDim.x)
    {
        const Certificate c = certs[i];
        if (!c.length)
            continue;
        const Edge q = pairs[i];
        bool ok = c.length <= hops && c.length <= WITNESS_ARCS && !selected[q.source] &&
                  !selected[q.target];
        U node = q.source;
        D cost = 0;
        for (U p = 0; p < min(c.length, WITNESS_ARCS); ++p)
        {
            if (c.arc[p] >= g.m)
            {
                ok = false;
                break;
            }
            const Edge e = g.edges[c.arc[p]];
            if (e.source != node || selected[node] || selected[e.target] || (p && !eligible[node]))
                ok = false;
            cost += U(e.weight);
            node = e.target;
        }
        if (!ok || node != q.target || !cost || cost > U(q.weight) || cost != c.cost)
            fail(error, CERTIFICATE);
    }
}
struct HasWitness
{
    __host__ __device__ bool operator()(const Certificate &c) const { return c.length != 0; }
};
struct Unwitnessed
{
    __host__ __device__ bool operator()(const Certificate &c) const { return c.length == 0; }
};
struct Incident
{
    const B *selected;
    __host__ __device__ bool operator()(const Edge &e) const
    { return selected[e.source] || selected[e.target]; }
};
struct NotIncident
{
    const B *selected;
    __host__ __device__ bool operator()(const Edge &e) const
    { return !selected[e.source] && !selected[e.target]; }
};
struct ArchiveOrientation
{
    const B *selected;
    __host__ __device__ Edge operator()(Edge e) const
    {
        if (selected[e.source])
            e.flags = (e.flags & S) | F;
        else
        {
            const U old = e.source;
            e.source = e.target;
            e.target = old;
            e.flags = (e.flags & S) | R;
        }
        return e;
    }
};
__global__ void
commit(U n, B *core, U *ranks, const B *selected, const D *selected_offsets, D rank_base)
{
    for (D v = D(blockIdx.x) * blockDim.x + threadIdx.x; v < n; v += D(gridDim.x) * blockDim.x)
    {
        if (selected[v])
        {
            core[v] = 0;
            ranks[v] = U(rank_base + selected_offsets[v]);
        }
    }
}
__global__ void residualCounts(const Edge *edges, D count, D *counts)
{
    for (D i = D(blockIdx.x) * blockDim.x + threadIdx.x; i <= count; i += D(gridDim.x) * blockDim.x)
        counts[i] = i == count ? 0 : (edges[i].source == edges[i].target ? 1 : 2);
}
__global__ void exportResidual(const Edge *edges, D count, const D *offsets, Edge *output)
{
    for (D i = D(blockIdx.x) * blockDim.x + threadIdx.x; i < count; i += D(gridDim.x) * blockDim.x)
    {
        Edge e = edges[i];
        e.flags = (e.flags & S) | F;
        output[offsets[i]] = e;
        if (e.source != e.target)
        {
            const U old = e.source;
            e.source = e.target;
            e.target = old;
            e.flags = (e.flags & S) | R;
            output[offsets[i] + 1] = e;
        }
    }
}

OsrmGpuOptions defaults()
{
    return {
        OSRM_GPU_CONTRACT_ABI_VERSION, 3, 128, 4096, 8'000'000, 16'000'000, 32'000'000, 1'000'000};
}
struct FreeHost
{
    void operator()(void *p) const { std::free(p); }
};
template <class T> std::unique_ptr<T, FreeHost> hostAllocation(D count)
{
    checkedSize<T>(count);
    T *p = count ? static_cast<T *>(std::malloc(size_t(count) * sizeof(T))) : nullptr;
    need(!count || p, "host result allocation failed");
    return std::unique_ptr<T, FreeHost>(p);
}

struct CoreNode
{
    __host__ __device__ bool operator()(B value) const { return value != 0; }
};
template <class Execution>
void denseTail(U n,
               Vec<Edge> &live,
               Vec<Edge> &archive,
               Vec<B> &core,
               Vec<U> &ranks,
               Vec<U> &error,
               const OsrmGpuOptions &options,
               OsrmGpuResult &result,
               D &remaining,
               D &contracted,
               Execution &execution,
               ObservedMemory &memory)
{
    const U count = U(remaining);
    need(count && count <= osrm_gpu_research::DENSE_TAIL_CAP, "invalid dense tail node count");
    need(D(n) <= D(std::numeric_limits<int>::max()), "dense tail compaction exceeds INT_MAX");
    Vec<U> nodes;
    resize(nodes, count);
    const auto end = thrust::copy_if(execution,
                                     thrust::make_counting_iterator(U(0)),
                                     thrust::make_counting_iterator(n),
                                     core.begin(),
                                     nodes.begin(),
                                     CoreNode{});
    need(D(end - nodes.begin()) == remaining, "dense tail core count mismatch");
    const D slots = D(count) * count;
    need(live.size() <= slots, "dense tail input exceeds canonical dense capacity");
    Vec<Edge> matrix, tail_archive;
    Vec<B> valid;
    Vec<osrm_gpu_research::DenseTailStats> stats;
    resize(matrix, slots);
    resize(tail_archive, slots);
    resize(valid, slots);
    resize(stats, 1);
    CUDA(cudaMemset(ptr(valid), 0, size_t(slots)));
    CUDA(cudaMemset(ptr(stats), 0, sizeof(osrm_gpu_research::DenseTailStats)));
    if (!live.empty())
    {
        osrm_gpu_research::fillDenseTail<<<1, 256>>>(
            ptr(live), live.size(), ptr(nodes), count, ptr(matrix), ptr(valid), ptr(error));
        launched();
    }
    errors(error);
    osrm_gpu_research::DenseTailLimits limits{};
    limits.max_candidates = options.max_candidates;
    limits.max_live_edges = options.max_live_edges;
    limits.max_output_edges = std::min<D>(options.max_output_edges, NATIVE_LIMIT);
    limits.max_rounds = options.max_rounds;
    limits.existing_archive_edges = archive.size();
    limits.rank_base = contracted;
    limits.round_base = result.rounds;
    limits.initial_live_edges = live.size();
    osrm_gpu_research::contractDenseTail<<<1, 256>>>(count,
                                                     ptr(nodes),
                                                     ptr(matrix),
                                                     ptr(valid),
                                                     ptr(tail_archive),
                                                     ptr(stats),
                                                     ptr(error),
                                                     ptr(core),
                                                     ptr(ranks),
                                                     limits);
    launched();
    memory.sample();
    errors(error);
    osrm_gpu_research::DenseTailStats completed{};
    CUDA(cudaMemcpy(&completed, ptr(stats), sizeof(completed), cudaMemcpyDeviceToHost));
    need(completed.rounds == count && completed.archived <= slots,
         "dense tail incomplete contraction/archive overflow");
    need(completed.witnesses <= completed.candidates &&
             completed.retained == completed.candidates - completed.witnesses,
         "dense tail inconsistent candidate ledger");

    const D old_archive_size = archive.size();
    const D output_size = add(old_archive_size, completed.archived);
    need(output_size <= options.max_output_edges && output_size <= NATIVE_LIMIT,
         "dense tail max_output_edges/native capacity exceeded");
    resize(archive, output_size);
    thrust::copy_n(
        execution, tail_archive.begin(), completed.archived, archive.begin() + old_archive_size);
    memory.sample();
    errors(error);
    live.resize(0);
    contracted = add(contracted, remaining);
    remaining = 0;
    result.rounds = add(result.rounds, completed.rounds);
    result.candidates = add(result.candidates, completed.candidates);
    result.witnesses = add(result.witnesses, completed.witnesses);
    result.retained = add(result.retained, completed.retained);
    result.max_live_edges = std::max<D>(result.max_live_edges, completed.max_live_edges);
    std::fprintf(stderr,
                 "GPU dense-tail: nodes=%u rounds=%llu archived=%llu candidates=%llu "
                 "persistent_kernel_launches=1 cpu_searches=0\n",
                 count,
                 completed.rounds,
                 completed.archived,
                 completed.candidates);
}
OsrmGpuResult run(const Edge *input,
                  D edge_count,
                  U n,
                  const B *input_core,
                  const B *input_eligible,
                  double factor,
                  const OsrmGpuOptions &options)
{
    need(options.abi_version == OSRM_GPU_CONTRACT_ABI_VERSION, "unsupported GPU ABI version");
    need(options.hops <= 3, "hops must be in [0,3]");
    need(options.frontier_capacity <= CAP, "frontier_capacity must be in [0,256]");
    need(std::isfinite(factor) && factor >= 0 && factor <= 1,
         "core_factor must be finite in [0,1]");
    need(n <= (U(1) << 31), "node IDs must fit native 31-bit shortcut IDs");
    need(!edge_count || input, "null input edge array");
    need(!n || (input_core && input_eligible), "null node mask");
    need(edge_count <= NATIVE_LIMIT, "native input edge index capacity exceeded");
    checkedSize<Edge>(edge_count);
    int device_count = 0;
    CUDA(cudaGetDeviceCount(&device_count));
    need(device_count > 0, "CUDA device required; CPU fallback is forbidden");
    CUDA(cudaFree(nullptr));
    const D tile_capacity = tiledOption("OSRM_GPU_TILED_TILE_CAPACITY", D(1) << 20);
    const D budget_bytes = tiledOption("OSRM_GPU_TILED_DEVICE_BUDGET_BYTES", D(18) << 30);
    checkedSize<Edge>(tile_capacity);
    checkedSize<Certificate>(tile_capacity);
    need(budget_bytes <= D(std::numeric_limits<size_t>::max()),
         "device byte budget is not representable");
    CudaScratchBackend scratch_backend;
    DeviceBudget device_budget(scratch_backend, size_t(budget_bytes));
    DeviceBudgetScope budget_scope(device_budget, tile_capacity);
    osrm_gpu_research::GpuScratchPool<DeviceBudget> scratch(device_budget);
    // Optional Thrust waits are unnecessary on this one explicitly ordered stream.
    // Scalar/error reads, epoch publication and final checked waits are retained.
    auto execution = thrust::cuda::par_nosync(scratch).on(cudaStream_t(0));

    ObservedMemory memory;
    memory.sample();
    Vec<U> error(1, 0), ranks;
    Vec<B> core, eligible, selected;
    Vec<D> selected_offsets;
    resize(core, n);
    resize(eligible, n);
    resize(selected, n);
    resize(ranks, n);
    resize(selected_offsets, D(n) + 1);
    if (n)
    {
        CUDA(cudaMemcpy(ptr(core), input_core, n * sizeof(B), cudaMemcpyHostToDevice));
        CUDA(cudaMemcpy(ptr(eligible), input_eligible, n * sizeof(B), cudaMemcpyHostToDevice));
    }
    initialize<<<blocks(D(n) + 1), 256>>>(
        n, ptr(core), ptr(eligible), ptr(ranks), ptr(selected_offsets), ptr(error));
    launched();
    errors(error);
    prefix(selected_offsets, execution);
    D remaining = scalar(selected_offsets, n), contracted = 0;
    // The persistent tail is legal only when every remaining core node is eligible.
    const bool use_dense_tail =
        n > osrm_gpu_research::DENSE_TAIL_MIN_NODE_DOMAIN && factor == 1.0 &&
        D(thrust::count(execution, core.begin(), core.end(), B(1))) == remaining;

    // Deliberately use the ABI double expression, including its floor semantics.
    const D stop = D(std::floor((1.0 - factor) * double(n)));
    Vec<Edge> live, archive;
    {
        Vec<Edge> physical;
        resize(physical, edge_count);
        if (edge_count)
            CUDA(cudaMemcpy(
                ptr(physical), input, size_t(edge_count) * sizeof(Edge), cudaMemcpyHostToDevice));
        Vec<D> offsets;
        resize(offsets, edge_count + 1);
        normalizeCounts<<<blocks(edge_count + 1), 256>>>(
            ptr(physical), edge_count, n, ptr(core), ptr(offsets), ptr(error));
        launched();
        errors(error);
        prefix(offsets, execution);
        const D expanded = scalar(offsets, edge_count);
        resize(live, expanded);
        memory.sample();
        if (edge_count)
        {
            normalize<<<blocks(edge_count), 256>>>(
                ptr(physical), edge_count, ptr(offsets), ptr(live));
            launched();
        }
        // No later operation reads physical or offsets. Release their owning
        // vectors before canonical sorting requests its large temporary buffer.
        // CudaScratchBackend::release uses cudaFree: pending normalize work is
        // completed before its inputs are released, even with par_nosync.
    }
    canonicalize(live, execution);
    need(live.size() <= options.max_live_edges,
         "max_live_edges exceeded during input normalization");
    need(live.size() <= NATIVE_LIMIT, "native logical live arc capacity exceeded");
    memory.sample();
    OsrmGpuResult result{};
    result.max_live_edges = live.size();
    CSR csr, next_csr;
    csr.build(live, n, execution);
    Vec<D> key, neighbor, in_loop, out_loop, out_degree, pair_offsets;
    resize(key, n);
    resize(neighbor, n);
    resize(in_loop, n);
    resize(out_loop, n);
    resize(out_degree, n);
    resize(pair_offsets, D(n) + 1);
    // Reuse epoch buffers; every logical element is overwritten before reading.
    Vec<Edge> pairs, next, retained_tile, merged;
    Vec<Certificate> certificates;
    memory.sample();
    while (remaining > stop)
    {
        need(result.rounds < options.max_rounds, "max_rounds exceeded before contraction cutoff");
        if (use_dense_tail && remaining <= osrm_gpu_research::DENSE_TAIL_CAP)
        {
            denseTail(n,
                      live,
                      archive,
                      core,
                      ranks,
                      error,
                      options,
                      result,
                      remaining,
                      contracted,
                      execution,
                      memory);
            break;
        }
        const Graph graph = csr.graph(live);
        priorities<<<blocks(n), 256>>>(graph,
                                       n,
                                       ptr(core),
                                       ptr(eligible),
                                       ptr(key),
                                       ptr(in_loop),
                                       ptr(out_loop),
                                       ptr(out_degree));
        launched();
        retainedPriorities<<<blocks(n, WARPS), WARPS * WARP>>>(
            graph, n, ptr(eligible), ptr(key), ptr(in_loop), ptr(out_loop), ptr(out_degree));
        launched();
        firstMin<<<blocks(n), 256>>>(graph, n, ptr(key), ptr(neighbor));
        launched();
        select<<<blocks(D(n) + 1), 256>>>(
            n, ptr(key), ptr(neighbor), ptr(selected), ptr(selected_offsets));
        launched();
        prefix(selected_offsets, execution);
        const D selected_count = scalar(selected_offsets, n);
        need(selected_count && selected_count <= remaining,
             "GPU batch selection made no valid progress");
        pairCounts<<<blocks(D(n) + 1), 256>>>(
            graph, n, ptr(selected), ptr(in_loop), ptr(out_degree), ptr(pair_offsets), ptr(error));
        launched();
        prefix(pair_offsets, execution);
        const D candidates = scalar(pair_offsets, n);
        // Publish even an over-limit epoch before validation/resource guards throw.
        errors(error); // Guard independence before archive/core publication, even if zero pairs.
        // max_candidates bounds one immutable epoch, not the lifetime statistic.
        need(candidates <= options.max_candidates, "max_candidates exceeded for contraction epoch");
        // Prepare immutable-epoch survivors and pending archive exactly once.
        // No core/rank mutation or accumulator adjacency is visible to witnesses.
        const D archived =
            D(thrust::count_if(execution, live.begin(), live.end(), Incident{ptr(selected)}));
        const D new_archive_size = add(archive.size(), archived);
        need(new_archive_size <= options.max_output_edges && new_archive_size <= NATIVE_LIMIT,
             "max_output_edges/native capacity exceeded by pending archive");
        const D keep = live.size() - archived;
        resize(next, keep);
        const auto kept_end = thrust::copy_if(
            execution, live.begin(), live.end(), next.begin(), NotIncident{ptr(selected)});
        need(D(kept_end - next.begin()) == keep, "live survivor count mismatch");
        const D archive_base = archive.size();
        resize(archive, new_archive_size);
        memory.sample();
        const auto archived_end = thrust::copy_if(execution,
                                                  live.begin(),
                                                  live.end(),
                                                  archive.begin() + archive_base,
                                                  Incident{ptr(selected)});
        need(D(archived_end - archive.begin()) == new_archive_size, "archive count mismatch");
        thrust::transform(execution,
                          archive.begin() + archive_base,
                          archive.end(),
                          archive.begin() + archive_base,
                          ArchiveOrientation{ptr(selected)});
        D witnesses = 0, retained = 0;
        for (D base = 0; base < candidates;)
        {
            const D count = osrm_gpu_research::candidateTileSize(candidates, base, tile_capacity);
            resize(pairs, count);
            resize(certificates, count);
            memory.sample();
            makePairsRange<<<blocks(count), 256>>>(graph,
                                                   n,
                                                   base,
                                                   count,
                                                   ptr(pair_offsets),
                                                   ptr(in_loop),
                                                   ptr(out_loop),
                                                   ptr(out_degree),
                                                   ptr(selected),
                                                   ptr(pairs),
                                                   ptr(error));
            launched();
            errors(error); // All physical sums are checked before witness suppression.
            const U witness_hops = options.hops;
            selectiveShallow<<<blocks(count, WARPS), WARPS * WARP>>>(graph,
                                                                     ptr(pairs),
                                                                     count,
                                                                     ptr(eligible),
                                                                     ptr(selected),
                                                                     witness_hops,
                                                                     options.frontier_capacity,
                                                                     options.scan_budget,
                                                                     ptr(certificates));
            launched();
            validateCertificates<<<blocks(count), 256>>>(graph,
                                                         ptr(pairs),
                                                         count,
                                                         ptr(eligible),
                                                         ptr(selected),
                                                         witness_hops,
                                                         ptr(certificates),
                                                         ptr(error));
            launched();
            errors(error);
            const D tile_witnesses = D(thrust::count_if(
                execution, certificates.begin(), certificates.end(), HasWitness{}));
            need(tile_witnesses <= count, "tile witness count mismatch");
            const D tile_retained = count - tile_witnesses;
            witnesses = add(witnesses, tile_witnesses);
            retained = add(retained, tile_retained);
            resize(retained_tile, tile_retained);
            const auto retained_end = thrust::copy_if(execution,
                                                      pairs.begin(),
                                                      pairs.end(),
                                                      certificates.begin(),
                                                      retained_tile.begin(),
                                                      Unwitnessed{});
            need(D(retained_end - retained_tile.begin()) == tile_retained,
                 "tile shortcut count mismatch");
            canonicalize(retained_tile, execution);
            const D merge_size = add(next.size(), retained_tile.size());
            // This temporary can exceed native edge count before endpoint reduction;
            // it remains fully byte-budgeted. Only canonical unique arcs need fit.
            resize(merged, merge_size);
            thrust::merge(execution,
                          next.begin(),
                          next.end(),
                          retained_tile.begin(),
                          retained_tile.end(),
                          merged.begin(),
                          EdgeLess{});
            merged.erase(thrust::unique(execution, merged.begin(), merged.end(), SamePair{}),
                         merged.end());
            need(merged.size() <= options.max_live_edges && merged.size() <= NATIVE_LIMIT,
                 "max_live_edges/native capacity exceeded after tiled canonical merge");
            next.swap(merged);
            base += count; // count <= candidates-base, so this cannot overflow.
        }
        need(add(witnesses, retained) == candidates, "tiled physical candidate ledger mismatch");
        // All pending graph/certificate work is checked before any epoch commit.
        need(next.size() <= options.max_live_edges && next.size() <= NATIVE_LIMIT,
             "max_live_edges/native capacity exceeded by survivors");
        // Build the complete next epoch before publishing core/rank changes.
        next_csr.build(next, n, execution);
        memory.sample();
        const D next_candidates = add(result.candidates, candidates);
        const D next_witnesses = add(result.witnesses, witnesses);
        const D next_retained = add(result.retained, retained);
        const D next_contracted = add(contracted, selected_count);
        const D next_rounds = add(result.rounds, 1);
        need(selected_count <= remaining, "tiled remaining count underflow");
        commit<<<blocks(n), 256>>>(
            n, ptr(core), ptr(ranks), ptr(selected), ptr(selected_offsets), contracted);
        launched();
        CUDA(cudaDeviceSynchronize());
        live.swap(next);
        csr.out.swap(next_csr.out);
        csr.in.swap(next_csr.in);
        csr.incoming.swap(next_csr.incoming);
        // next now owns the old live graph; merged is a dead merge temporary.
        // Neither payload survives this commit. Do not retain their capacities
        // across the following epoch's potentially large archive reallocation.
        discard(next);
        discard(merged);
        contracted = next_contracted;
        remaining -= selected_count;
        result.rounds = next_rounds;
        result.candidates = next_candidates;
        result.witnesses = next_witnesses;
        result.retained = next_retained;
        result.max_live_edges = std::max(result.max_live_edges, D(live.size()));
    }

    // Export reads only live, archive, ranks and core. Drop all epoch-only
    // storage before allocating the complete output, without host graph work.
    discard(eligible);
    discard(selected);
    discard(selected_offsets);
    discard(key);
    discard(neighbor);
    discard(in_loop);
    discard(out_loop);
    discard(out_degree);
    discard(pair_offsets);
    discard(pairs);
    discard(next);
    discard(retained_tile);
    discard(merged);
    discard(certificates);
    discard(csr.out);
    discard(csr.in);
    discard(csr.incoming);
    discard(csr.targets);
    discard(next_csr.out);
    discard(next_csr.in);
    discard(next_csr.incoming);
    discard(next_csr.targets);
    Vec<D> residual_offsets;
    resize(residual_offsets, live.size() + 1);
    residualCounts<<<blocks(live.size() + 1), 256>>>(ptr(live), live.size(), ptr(residual_offsets));
    launched();
    prefix(residual_offsets, execution);
    const D residual_size = scalar(residual_offsets, live.size());
    const D archive_size = archive.size();
    const D output_size = add(archive_size, residual_size);
    need(output_size <= options.max_output_edges && output_size <= NATIVE_LIMIT,
         "max_output_edges/native capacity exceeded by residual core export");
    Vec<Edge> output;
    resize(output, output_size);
    memory.sample();
    thrust::copy(execution, archive.begin(), archive.end(), output.begin());
    // cudaFree in discard waits for the pending copy/kernel before releasing
    // their sources; avoid retaining a second complete graph during sort.
    discard(archive);
    if (!live.empty())
    {
        exportResidual<<<blocks(live.size()), 256>>>(
            ptr(live), live.size(), ptr(residual_offsets), ptr(output) + archive_size);
        launched();
    }
    discard(live);
    discard(residual_offsets);
    // Numeric sorting builds native rows, never hierarchy orientation.
    thrust::sort(execution, output.begin(), output.end(), EdgeLess{});
    memory.sample();
    errors(error);
    auto host_edges = hostAllocation<Edge>(output_size);
    auto host_core = hostAllocation<B>(n);
    auto host_ranks = hostAllocation<U>(n);
    if (output_size)
        CUDA(cudaMemcpy(host_edges.get(),
                        ptr(output),
                        size_t(output_size) * sizeof(Edge),
                        cudaMemcpyDeviceToHost));
    if (n)
    {
        CUDA(cudaMemcpy(host_core.get(), ptr(core), size_t(n) * sizeof(B), cudaMemcpyDeviceToHost));
        CUDA(cudaMemcpy(
            host_ranks.get(), ptr(ranks), size_t(n) * sizeof(U), cudaMemcpyDeviceToHost));
    }
    memory.sample();
    result.edges = host_edges.release();
    result.is_core = host_core.release();
    result.ranks = host_ranks.release();
    result.edge_count = output_size;
    result.observed_device_used_bytes = memory.maximum;
    return result;
}
void errorMessage(char *error, size_t capacity, const char *message) noexcept
{
    if (error && capacity)
        std::snprintf(error, capacity, "%s", message);
}
} // namespace

extern "C" int osrm_gpu_contract_v1(const OsrmGpuEdge *edges,
                                    uint64_t edge_count,
                                    uint32_t node_count,
                                    const uint8_t *is_core,
                                    const uint8_t *is_contractible,
                                    double core_factor,
                                    const OsrmGpuOptions *options,
                                    OsrmGpuResult *result,
                                    char *error,
                                    size_t error_capacity)
{
    const auto start = Clock::now();
    if (result)
        *result = {};
    errorMessage(error, error_capacity, "");
    try
    {
        need(result, "null GPU result pointer");
        const OsrmGpuOptions config = options ? *options : defaults();
        *result = run(edges, edge_count, node_count, is_core, is_contractible, core_factor, config);
        // Include cleanup of local device buffers and scratch space.
        // Native staging, result release, file writing and process exit remain
        // outside this diagnostic; complete-command GNU wall remains primary.
        result->total_seconds = std::chrono::duration<double>(Clock::now() - start).count();
        return 0;
    }
    catch (const std::exception &e)
    {
        errorMessage(error, error_capacity, e.what());
    }
    catch (...)
    {
        errorMessage(error, error_capacity, "unknown exception in GPU contractor");
    }
    return 1;
}
extern "C" void osrm_gpu_release_v1(OsrmGpuResult *result)
{
    if (!result)
        return;
    std::free(result->edges);
    std::free(result->is_core);
    std::free(result->ranks);
    *result = {};
}
