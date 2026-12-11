#ifndef OSRM_GPU_RESEARCH_GPU_SCRATCH_POOL_HPP
#define OSRM_GPU_RESEARCH_GPU_SCRATCH_POOL_HPP

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <new>
#include <stdexcept>
#include <utility>

namespace osrm_gpu_research
{

// Host-only metadata for a single invocation's temporary device storage.
// Backend must return distinct, non-null live pointers from allocate(size_t)
// (or throw), and provide void release(char*) noexcept. Backend outlives pool.
// No synchronization is performed here: all device users must finish before
// storage is released/reused. In particular, retain the caller's stream/error
// synchronization. Pool must outlive thrust::cuda::par(pool) and its algorithms.
// Not thread-safe, copyable, or movable; no CUDA dependency or global state.
template <class Backend> class GpuScratchPool
{
  public:
    using value_type = char;

    struct Stats
    {
        // Calls, including invalid/zero requests and failed backend calls.
        std::size_t allocation_requests = 0;
        std::size_t backend_allocations = 0;
        std::size_t cache_hits = 0;
        // Capacities, not the sizes supplied to deallocate().
        std::size_t cached_bytes = 0;
        std::size_t active_bytes = 0;
        std::size_t cached_blocks = 0;
        std::size_t active_allocations = 0;
    };

    explicit GpuScratchPool(Backend &backend, std::size_t cache_budget_bytes = 64u * 1024u * 1024u)
        : backend_(backend), cache_budget_bytes_(cache_budget_bytes)
    {
        static_assert(noexcept(std::declval<Backend &>().release(std::declval<char *>())),
                      "Backend::release(char*) must be noexcept");
    }

    GpuScratchPool(const GpuScratchPool &) = delete;
    GpuScratchPool &operator=(const GpuScratchPool &) = delete;
    GpuScratchPool(GpuScratchPool &&) = delete;
    GpuScratchPool &operator=(GpuScratchPool &&) = delete;

    ~GpuScratchPool() noexcept
    {
        // Ownership includes active blocks, including those left by exceptions.
        for (const auto &entry : owned_)
            backend_.release(entry.first);
    }

    static std::size_t max_size() noexcept
    {
        const auto signed_max =
            static_cast<std::uintmax_t>((std::numeric_limits<std::ptrdiff_t>::max)());
        const auto size_max =
            static_cast<std::uintmax_t>((std::numeric_limits<std::size_t>::max)());
        return static_cast<std::size_t>(signed_max < size_max ? signed_max : size_max);
    }

    char *allocate(std::ptrdiff_t bytes)
    {
        ++stats_.allocation_requests;
        if (bytes < 0)
            throw std::invalid_argument("GpuScratchPool: negative allocation size");
        if (bytes == 0)
            return nullptr;
        if (static_cast<std::uintmax_t>(bytes) > max_size())
            throw std::bad_array_new_length();
        const auto requested = static_cast<std::size_t>(bytes);
        const auto cached = cached_.lower_bound(requested);
        const auto capacity = cached == cached_.end() ? requested : cached->first;
        if (capacity > (std::numeric_limits<std::size_t>::max)() - stats_.active_bytes)
            throw std::bad_array_new_length();

        if (cached != cached_.end())
        {
            char *const pointer = cached->second;
            const auto owned = owned_.find(pointer);
            owned->second.active = true;
            cached_.erase(cached);
            stats_.cached_bytes -= capacity;
            --stats_.cached_blocks;
            stats_.active_bytes += capacity;
            ++stats_.active_allocations;
            ++stats_.cache_hits;
            return pointer;
        }

        ++stats_.backend_allocations;
        char *const pointer = backend_.allocate(requested); // Never retry exceptions.
        if (!pointer)
            throw std::bad_alloc();
        // A backend alias violates its contract. Do not release an existing
        // allocation that the pool still owns when reporting this error.
        if (owned_.find(pointer) != owned_.end())
            throw std::logic_error("GpuScratchPool: backend returned a live pointer");
        try
        {
            owned_.emplace(pointer, Block{requested, true});
        }
        catch (...)
        {
            backend_.release(pointer);
            throw;
        }
        stats_.active_bytes += requested;
        ++stats_.active_allocations;
        return pointer;
    }

    // bytes is intentionally ignored: a larger cached block may have serviced
    // a smaller request. nullptr is the no-op companion of allocate(0).
    // Unknown and already-cached pointers throw invalid_argument. As with any
    // pointer-only allocator, stale pointers cannot be distinguished after reuse.
    void deallocate(char *pointer, std::size_t /* bytes */)
    {
        if (!pointer)
            return;
        const auto owned = owned_.find(pointer);
        if (owned == owned_.end() || !owned->second.active)
            throw std::invalid_argument("GpuScratchPool: unknown or double-freed pointer");
        const auto capacity = owned->second.capacity;
        if (capacity > cache_budget_bytes_)
        {
            backend_.release(pointer);
            owned_.erase(owned);
            stats_.active_bytes -= capacity;
            --stats_.active_allocations;
            return;
        }

        // Cache insertion is optional: valid deallocation must not propagate
        // host bookkeeping failures through a temporary's noexcept destructor.
        // Keep programmer-contract errors above outside this recovery path.
        auto inserted = cached_.end();
        try
        {
            inserted = cached_.emplace(capacity, pointer);
        }
        catch (...)
        {
            backend_.release(pointer);
            owned_.erase(owned);
            stats_.active_bytes -= capacity;
            --stats_.active_allocations;
            return;
        }
        // Evict smallest existing blocks first. Skip the just-inserted entry;
        // subtraction avoids overflow even for a SIZE_MAX cache budget.
        while (stats_.cached_bytes > cache_budget_bytes_ - capacity)
        {
            auto victim = cached_.begin();
            if (victim == inserted)
                ++victim;
            const auto victim_capacity = victim->first;
            char *const victim_pointer = victim->second;
            backend_.release(victim_pointer);
            owned_.erase(victim_pointer);
            cached_.erase(victim);
            stats_.cached_bytes -= victim_capacity;
            --stats_.cached_blocks;
        }
        owned->second.active = false;
        stats_.active_bytes -= capacity;
        --stats_.active_allocations;
        stats_.cached_bytes += capacity;
        ++stats_.cached_blocks;
    }

    Stats stats() const noexcept { return stats_; }
    std::size_t cache_budget_bytes() const noexcept { return cache_budget_bytes_; }

  private:
    struct Block
    {
        std::size_t capacity;
        bool active;
    };

    Backend &backend_;
    const std::size_t cache_budget_bytes_;
    std::map<char *, Block, std::less<char *>> owned_;
    std::multimap<std::size_t, char *> cached_;
    Stats stats_;
};

} // namespace osrm_gpu_research

#endif // OSRM_GPU_RESEARCH_GPU_SCRATCH_POOL_HPP
