#pragma once

#include <atomic>
#include <cstdint>

namespace bfvr
{
// Opt-in shadow epoch fence only. Pair Begin/End with the actual matching
// Windows device Reset; foreign callers may use only these atomic operations.
// Object lifetime must outlast every Reset caller and every owner operation.
class D3D8MountedShadowEpoch final
{
public:
    [[nodiscard]] std::uint64_t OpenEpoch() const noexcept
    {
        const std::uint64_t state = state_.load(std::memory_order_acquire);
        return IsTerminal(state) || Count(state) != 0 ? 0 : Epoch(state);
    }

    [[nodiscard]] bool IsOpen(std::uint64_t epoch) const noexcept
    {
        if (epoch == 0 || epoch > kMaxEpoch)
            return false;
        const std::uint64_t state = state_.load(std::memory_order_acquire);
        return !IsTerminal(state) && Count(state) == 0 && Epoch(state) == epoch;
    }

    // CAS is the invalidation linearization point, before native Reset.
    void BeginReset() noexcept
    {
        std::uint64_t old = state_.load(std::memory_order_relaxed);
        for (;;)
        {
            if (IsTerminal(old))
                return;
            const std::uint64_t epoch = Epoch(old);
            const std::uint64_t count = Count(old);
            if (epoch == kMaxEpoch || count == kMaxCount)
            {
                if (state_.compare_exchange_weak(old, kTerminal,
                        std::memory_order_acq_rel, std::memory_order_relaxed))
                    return;
                continue;
            }
            const std::uint64_t next = ((epoch + 1) << kCountBits) | (count + 1);
            if (state_.compare_exchange_weak(old, next,
                    std::memory_order_acq_rel, std::memory_order_relaxed))
                return;
        }
    }

    void EndReset() noexcept
    {
        std::uint64_t old = state_.load(std::memory_order_relaxed);
        for (;;)
        {
            if (IsTerminal(old) || Count(old) == 0)
            {
                state_.store(kTerminal, std::memory_order_release);
                return;
            }
            const std::uint64_t next = old - 1;
            if (state_.compare_exchange_weak(old, next,
                    std::memory_order_acq_rel, std::memory_order_relaxed))
                return;
        }
    }

    // Permanently closes the fence; later balanced EndReset calls are harmless.
    void Retire() noexcept { state_.store(kTerminal, std::memory_order_release); }

private:
    static constexpr unsigned kCountBits = 32;
    static constexpr std::uint64_t kMaxCount = 0xFFFFFFFFULL;
    static constexpr std::uint64_t kMaxEpoch = 0x7FFFFFFFULL;
    static constexpr std::uint64_t kTerminal = 0;
    static constexpr bool IsTerminal(std::uint64_t s) noexcept { return s == kTerminal; }
    static constexpr std::uint64_t Epoch(std::uint64_t s) noexcept { return s >> kCountBits; }
    static constexpr std::uint64_t Count(std::uint64_t s) noexcept { return s & kMaxCount; }

    // Epoch 1, zero outstanding resets; zero is terminal, high bit stays unused.
    std::atomic<std::uint64_t> state_{1ULL << kCountBits};
};
} // namespace bfvr
