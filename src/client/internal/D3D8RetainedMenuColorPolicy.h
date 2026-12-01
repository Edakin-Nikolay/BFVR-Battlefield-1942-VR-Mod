#pragma once

namespace bfvr
{
[[nodiscard]] constexpr bool ShouldClearRetainedMenuColor(
    bool initialized,
    bool retainNativeMenuColor,
    bool clearPending) noexcept
{
    return !initialized || clearPending || !retainNativeMenuColor;
}
} // namespace bfvr
