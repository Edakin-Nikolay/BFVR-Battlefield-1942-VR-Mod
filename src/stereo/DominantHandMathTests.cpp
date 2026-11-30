#include "stereo/DominantHandMath.h"

#include <cstdio>
#include <initializer_list>

namespace
{

using bfvr::stereo::DominantHandIndex;
using bfvr::stereo::SupportHandIndex;

bool Expect(
    const bool condition,
    const char* message) noexcept
{
    if (!condition)
    {
        std::fprintf(stderr, "FAIL: %s\n", message);
    }
    return condition;
}

bool DominantHandIndexMapsHandedness() noexcept
{
    if (!Expect(
            DominantHandIndex(false) == 1U,
            "right-dominant weapon hand must be controller index 1") ||
        !Expect(
            DominantHandIndex(true) == 0U,
            "left-dominant weapon hand must be controller index 0"))
    {
        return false;
    }
    return true;
}

bool SupportHandIndexMapsHandedness() noexcept
{
    if (!Expect(
            SupportHandIndex(false) == 0U,
            "right-dominant support hand must be controller index 0") ||
        !Expect(
            SupportHandIndex(true) == 1U,
            "left-dominant support hand must be controller index 1"))
    {
        return false;
    }
    return true;
}

bool IndicesStayComplementary() noexcept
{
    for (const bool left : {false, true})
    {
        if (!Expect(
                DominantHandIndex(left) != SupportHandIndex(left),
                "dominant and support hand indices must differ"))
        {
            return false;
        }
    }
    return true;
}

} // namespace

int main()
{
    const bool passed =
        DominantHandIndexMapsHandedness() &&
        SupportHandIndexMapsHandedness() &&
        IndicesStayComplementary() &&
        Expect(bfvr::stereo::DominantHandMask(false) == 2U,
            "right-dominant haptics must target physical right") &&
        Expect(bfvr::stereo::DominantHandMask(true) == 1U,
            "left-dominant haptics must target physical left");
    if (passed)
    {
        std::puts("Dominant hand math tests passed.");
        return 0;
    }
    return 1;
}
