#ifndef OSRM_GPU_RESEARCH_GPU_MEMORY_BUDGET_HPP
#define OSRM_GPU_RESEARCH_GPU_MEMORY_BUDGET_HPP

#include <cstddef>
#include <functional>
#include <limits>
#include <map>
#include <new>
#include <stdexcept>
#include <utility>

namespace osrm_gpu_research
{

// Allocation-wide ownership/accounting for one isolated invocation. Backend
// outlives this object and provides char *allocate(size_t) (or throws) and
// void release(char *) noexcept. Live backend pointers must be distinct.
// All vector capacities and scratch blocks must use the SAME budget; cached
// scratch stays charged until its backend release, not its logical deallocation.
// The limit covers requested backend bytes, not host metadata, backend rounding,
// runtime/implicit allocations, or a device-wide VRAM quota. Callers must check
// element-count multiplication before passing bytes. No CUDA dependency, global
// state, synchronization, eviction, retry, or fallback. Not thread-safe/reentrant;
// copy and move are forbidden. Device users must finish before storage release.
template <class Backend> class GpuMemoryBudget
{
  public:
    class BudgetExceeded : public std::bad_alloc
    {
      public:
        const char *what() const noexcept override
        { return "GpuMemoryBudget: application-owned device allocation budget exceeded"; }
    };

    explicit GpuMemoryBudget(Backend &backend, std::size_t byte_limit)
        : backend_(backend), limit_(byte_limit)
    {
        static_assert(noexcept(std::declval<Backend &>().release(std::declval<char *>())),
                      "Backend::release(char*) must be noexcept");
    }

    GpuMemoryBudget(const GpuMemoryBudget &) = delete;
    GpuMemoryBudget &operator=(const GpuMemoryBudget &) = delete;
    GpuMemoryBudget(GpuMemoryBudget &&) = delete;
    GpuMemoryBudget &operator=(GpuMemoryBudget &&) = delete;

    ~GpuMemoryBudget() noexcept
    {
        // Normally vectors/scratch have already released everything. Also own
        // outstanding blocks during exception unwinding or early caller exit.
        for (const auto &entry : owned_)
            backend_.release(entry.first);
    }

    // Zero is a no-op, including at a zero/full limit. Positive requests either
    // return a distinct non-null owned pointer or throw. Backend exceptions are
    // propagated unchanged; a positive-size null return becomes bad_alloc.
    // BudgetExceeded specifically denotes the configured owned-capacity limit,
    // not backend OOM or a claim that the graph cannot fit by another strategy.
    char *allocate(std::size_t bytes)
    {
        if (!bytes)
            return nullptr;
        // Subtraction checks both the limit and addition overflow BEFORE any
        // backend allocation, including overlapping old/new vector capacities.
        if (bytes > limit_ - allocated_)
            throw BudgetExceeded();
        char *const pointer = backend_.allocate(bytes);
        if (!pointer)
            throw std::bad_alloc();
        if (owned_.find(pointer) != owned_.end())
        {
            // A backend contract error must never free an existing owned block.
            accountingError();
            throw std::logic_error("GpuMemoryBudget: backend returned a live pointer");
        }
        const std::size_t total = allocated_ + bytes; // prechecked above
        // Include transient storage even if host bookkeeping must roll it back.
        if (total > peak_)
            peak_ = total;
        try
        {
            owned_.emplace(pointer, bytes);
        }
        catch (...)
        {
            backend_.release(pointer);
            throw;
        }
        allocated_ = total;
        return pointer;
    }

    // nullptr is a no-op. Unknown/double release is recorded, never thrown or
    // forwarded to Backend. Pointer-only ownership cannot distinguish a stale
    // pointer after its address has been released and legitimately reused.
    void release(char *pointer) noexcept
    {
        if (!pointer)
            return;
        const auto owned = owned_.find(pointer);
        if (owned == owned_.end())
        {
            accountingError();
            return;
        }
        backend_.release(pointer);
        allocated_ -= owned->second;
        owned_.erase(owned);
    }

    std::size_t allocated_bytes() const noexcept { return allocated_; }
    std::size_t peak_allocated_bytes() const noexcept { return peak_; }
    std::size_t limit_bytes() const noexcept { return limit_; }
    std::size_t live_allocations() const noexcept { return owned_.size(); }
    // Saturating misuse count: unknown/double releases and duplicate backend
    // aliases. Ordinary budget/backend/metadata allocation failures are not
    // accounting misuse. A success path can reject a nonzero count.
    std::size_t accounting_errors() const noexcept { return accounting_errors_; }

  private:
    void accountingError() noexcept
    {
        if (accounting_errors_ != (std::numeric_limits<std::size_t>::max)())
            ++accounting_errors_;
    }

    Backend &backend_;
    const std::size_t limit_;
    std::map<char *, std::size_t, std::less<char *>> owned_;
    std::size_t allocated_ = 0, peak_ = 0, accounting_errors_ = 0;
};

} // namespace osrm_gpu_research

#endif // OSRM_GPU_RESEARCH_GPU_MEMORY_BUDGET_HPP
