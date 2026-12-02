#pragma once

#include <cstdio>

namespace bfvr::recovery
{
// Opt-in, standalone GPU ownership/recovery probe. It uses a real D3D9Ex
// legacy shared-resource producer and the production SharedTextureConsumer on
// a real hardware D3D11 device. It does not start OpenXR, open a game channel,
// or touch user settings.
int RunSharedTextureRecoveryProbe(std::FILE* output);
} // namespace bfvr::recovery
