#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0600
#endif

#include "presenter/SharedTextureRecoveryProbe.h"
#include "presenter/SharedTextureConsumer.h"

#include <windows.h>

#include <d3d9.h>
#include <d3d11.h>
#include <dxgi.h>
#include <wrl/client.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cwchar>

namespace
{
using Microsoft::WRL::ComPtr;

FILE* g_output = stdout;
constexpr UINT kSize = 64;
constexpr DWORD kProducerTimeoutMs = 5000;
constexpr int kLocalTolerance = 4;
constexpr int kSharedTolerance = 3;

struct Triplet
{
    D3DCOLOR left = 0;
    D3DCOLOR right = 0;
    D3DCOLOR ui = 0;
};

struct LogSink
{
    bool sawLegacySlot = false;
    bool sawDeferredRejection = false;
};

void Log(const wchar_t* format, ...)
{
    va_list arguments;
    va_start(arguments, format);
    vfwprintf(g_output, format, arguments);
    va_end(arguments);
    fflush(g_output);
}

void ConsumerLog(void* context, const wchar_t* message)
{
    LogSink* const sink = static_cast<LogSink*>(context);
    if (sink != nullptr)
    {
        sink->sawLegacySlot = sink->sawLegacySlot ||
            std::wcsstr(message, L"opened legacy D3D9 slot") != nullptr;
        sink->sawDeferredRejection = sink->sawDeferredRejection ||
            std::wcsstr(message, L"prior deferred legacy read was still pending") != nullptr;
    }
    Log(L"[CONSUMER] %s\n", message);
}

float HalfToFloat(std::uint16_t value)
{
    const float sign = (value & 0x8000U) != 0 ? -1.0F : 1.0F;
    const unsigned exponent = (value >> 10U) & 0x1FU;
    const unsigned mantissa = value & 0x03FFU;
    if (exponent == 0)
        return sign * std::ldexp(static_cast<float>(mantissa), -24);
    if (exponent == 31)
        return sign;
    return sign * std::ldexp(static_cast<float>(1024U + mantissa),
        static_cast<int>(exponent) - 25);
}

unsigned Expand10(unsigned value)
{
    return (value * 255U + 511U) / 1023U;
}

unsigned ExpandHalf(std::uint16_t value)
{
    return static_cast<unsigned>(std::lround(HalfToFloat(value) * 255.0F));
}

// Local BGRA8 DWORD and D3DCOLOR share AARRGGBB byte order, so fixtures compare
// directly without a general pixel-conversion layer.
DWORD DecodeR10(DWORD packed)
{
    const unsigned alpha = ((packed >> 30) & 0x3U) * 255U / 3U;
    return (alpha << 24) | (Expand10(packed & 0x3FFU) << 16) |
        (Expand10((packed >> 10) & 0x3FFU) << 8) |
        Expand10((packed >> 20) & 0x3FFU);
}

DWORD DecodeFp16(const std::uint16_t* half)
{
    return (ExpandHalf(half[3]) << 24) | (ExpandHalf(half[0]) << 16) |
        (ExpandHalf(half[1]) << 8) | ExpandHalf(half[2]);
}

unsigned ByteDistance(DWORD first, DWORD second)
{
    unsigned distance = 0;
    for (unsigned shift = 0; shift < 32; shift += 8)
    {
        const int difference =
            static_cast<int>((first >> shift) & 0xFFU) -
            static_cast<int>((second >> shift) & 0xFFU);
        distance = (std::max)(
            distance,
            static_cast<unsigned>(difference < 0 ? -difference : difference));
    }
    return distance;
}

struct Slot
{
    ComPtr<IDirect3DTexture9> texture9;
    ComPtr<IDirect3DSurface9> surface9;
    HANDLE handle = nullptr;
    ComPtr<ID3D11Texture2D> texture11;
    D3D11_TEXTURE2D_DESC description = {};
    DXGI_FORMAT format = DXGI_FORMAT_UNKNOWN;
    bool fp16 = false;
    const wchar_t* label = L"";
};

struct SlotDefinition
{
    const wchar_t* label;
    D3DFORMAT format9;
    DXGI_FORMAT format11;
    bool fp16;
};

constexpr std::array<SlotDefinition, 3> kSlotDefinitions = {{
    {L"eye-left", D3DFMT_A2B10G10R10, DXGI_FORMAT_R10G10B10A2_UNORM, false},
    {L"eye-right", D3DFMT_A2B10G10R10, DXGI_FORMAT_R10G10B10A2_UNORM, false},
    {L"ui-fp16", D3DFMT_A16B16G16R16F, DXGI_FORMAT_R16G16B16A16_FLOAT, true},
}};

struct Probe
{
    ComPtr<ID3D11Device> device11;
    ComPtr<ID3D11DeviceContext> context11;
    ComPtr<IDirect3D9Ex> d3d9;
    ComPtr<IDirect3DDevice9Ex> device9;
    ComPtr<IDirect3DQuery9> query;
    std::array<Slot, 3> slots = {};
    UINT adapterIndex = 0;
    D3D_FEATURE_LEVEL featureLevel = D3D_FEATURE_LEVEL_9_1;
    LUID adapterLuid = {};
};

bool CreateDevices(Probe& probe)
{
    constexpr D3D_FEATURE_LEVEL levels[] = {
        D3D_FEATURE_LEVEL_12_1, D3D_FEATURE_LEVEL_12_0,
        D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0};
    HRESULT result = D3D11CreateDevice(
        nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr,
        D3D11_CREATE_DEVICE_BGRA_SUPPORT, levels, static_cast<UINT>(std::size(levels)),
        D3D11_SDK_VERSION, probe.device11.GetAddressOf(), &probe.featureLevel,
        probe.context11.GetAddressOf());
    if (FAILED(result))
    {
        Log(L"[UNSUPPORTED] D3D11CreateDevice failed (HRESULT=0x%08lX).\n",
            static_cast<unsigned long>(result));
        return false;
    }

    ComPtr<IDXGIDevice> dxgiDevice;
    ComPtr<IDXGIAdapter> adapter;
    DXGI_ADAPTER_DESC adapterDescription = {};
    result = probe.device11.As(&dxgiDevice);
    if (SUCCEEDED(result))
        result = dxgiDevice->GetAdapter(adapter.GetAddressOf());
    if (SUCCEEDED(result))
        result = adapter->GetDesc(&adapterDescription);
    if (FAILED(result))
    {
        Log(L"[FAIL] D3D11 adapter description failed (HRESULT=0x%08lX).\n",
            static_cast<unsigned long>(result));
        return false;
    }
    probe.adapterLuid = adapterDescription.AdapterLuid;

    result = Direct3DCreate9Ex(D3D_SDK_VERSION, probe.d3d9.GetAddressOf());
    if (FAILED(result))
    {
        Log(L"[UNSUPPORTED] Direct3DCreate9Ex failed (HRESULT=0x%08lX); true legacy handles are required.\n",
            static_cast<unsigned long>(result));
        return false;
    }
    bool foundAdapter = false;
    for (UINT index = 0; index < probe.d3d9->GetAdapterCount(); ++index)
    {
        LUID candidate = {};
        if (SUCCEEDED(probe.d3d9->GetAdapterLUID(index, &candidate)) &&
            candidate.HighPart == probe.adapterLuid.HighPart &&
            candidate.LowPart == probe.adapterLuid.LowPart)
        {
            probe.adapterIndex = index;
            foundAdapter = true;
            break;
        }
    }
    if (!foundAdapter)
    {
        Log(L"[UNSUPPORTED] No D3D9Ex adapter matches D3D11 LUID %08lX:%08lX.\n",
            static_cast<unsigned long>(probe.adapterLuid.HighPart),
            static_cast<unsigned long>(probe.adapterLuid.LowPart));
        return false;
    }

    D3DPRESENT_PARAMETERS presentation = {};
    presentation.BackBufferWidth = presentation.BackBufferHeight = kSize;
    presentation.BackBufferFormat = D3DFMT_UNKNOWN;
    presentation.BackBufferCount = 1;
    presentation.SwapEffect = D3DSWAPEFFECT_DISCARD;
    presentation.hDeviceWindow = GetDesktopWindow();
    presentation.Windowed = TRUE;
    presentation.PresentationInterval = D3DPRESENT_INTERVAL_IMMEDIATE;
    result = probe.d3d9->CreateDeviceEx(
        probe.adapterIndex, D3DDEVTYPE_HAL, presentation.hDeviceWindow,
        D3DCREATE_SOFTWARE_VERTEXPROCESSING | D3DCREATE_FPU_PRESERVE,
        &presentation, nullptr, probe.device9.GetAddressOf());
    if (FAILED(result))
    {
        Log(L"[UNSUPPORTED] IDirect3D9Ex::CreateDeviceEx failed (HRESULT=0x%08lX).\n",
            static_cast<unsigned long>(result));
        return false;
    }
    result = probe.device9->CreateQuery(D3DQUERYTYPE_EVENT, probe.query.GetAddressOf());
    if (FAILED(result))
    {
        Log(L"[FAIL] D3D9Ex EVENT query creation failed (HRESULT=0x%08lX).\n",
            static_cast<unsigned long>(result));
        return false;
    }
    Log(L"[INFO] Adapter '%s' LUID=%08lX:%08lX vendor=0x%04X device=0x%04X featureLevel=0x%04X D3D9ExIndex=%u.\n",
        adapterDescription.Description,
        static_cast<unsigned long>(probe.adapterLuid.HighPart),
        static_cast<unsigned long>(probe.adapterLuid.LowPart),
        adapterDescription.VendorId, adapterDescription.DeviceId,
        static_cast<unsigned int>(probe.featureLevel), probe.adapterIndex);
    return true;
}

bool CreateSlots(Probe& probe)
{
    for (std::size_t index = 0; index < probe.slots.size(); ++index)
    {
        const SlotDefinition& definition = kSlotDefinitions[index];
        Slot& slot = probe.slots[index];
        slot.label = definition.label;
        slot.format = definition.format11;
        slot.fp16 = definition.fp16;
        HRESULT result = probe.d3d9->CheckDeviceFormat(
            probe.adapterIndex, D3DDEVTYPE_HAL, D3DFMT_X8R8G8B8,
            D3DUSAGE_RENDERTARGET, D3DRTYPE_TEXTURE, definition.format9);
        if (FAILED(result))
        {
            Log(L"[UNSUPPORTED] Adapter rejects D3D9 format %u for '%s' (HRESULT=0x%08lX).\n",
                static_cast<unsigned int>(definition.format9), definition.label,
                static_cast<unsigned long>(result));
            return false;
        }
        result = probe.device9->CreateTexture(
            kSize, kSize, 1, D3DUSAGE_RENDERTARGET, definition.format9,
            D3DPOOL_DEFAULT, slot.texture9.GetAddressOf(), &slot.handle);
        if (FAILED(result) || slot.handle == nullptr)
        {
            Log(L"[UNSUPPORTED] D3D9Ex shared texture '%s' failed (HRESULT=0x%08lX handle=%p).\n",
                definition.label, static_cast<unsigned long>(result), slot.handle);
            return false;
        }
        result = slot.texture9->GetSurfaceLevel(0, slot.surface9.GetAddressOf());
        if (SUCCEEDED(result))
            result = probe.device11->OpenSharedResource(
                slot.handle, __uuidof(ID3D11Texture2D),
                reinterpret_cast<void**>(slot.texture11.GetAddressOf()));
        if (FAILED(result))
        {
            Log(L"[FAIL] Opening shared slot '%s' on D3D11 failed (HRESULT=0x%08lX handle=%p).\n",
                definition.label, static_cast<unsigned long>(result), slot.handle);
            return false;
        }
        slot.texture11->GetDesc(&slot.description);
        if (slot.description.Width != kSize || slot.description.Height != kSize ||
            slot.description.Format != definition.format11 ||
            slot.description.SampleDesc.Count != 1)
        {
            Log(L"[FAIL] Shared slot '%s' opened as %ux%u format=%u samples=%u; expected %ux%u format=%u.\n",
                definition.label, slot.description.Width, slot.description.Height,
                static_cast<unsigned int>(slot.description.Format),
                slot.description.SampleDesc.Count, kSize, kSize,
                static_cast<unsigned int>(definition.format11));
            return false;
        }
        Log(L"[INFO] Slot '%s': D3D9Format=%u D3D11Format=%u %ux%u texture9=%p surface9=%p handle=%p bindFlags=0x%X.\n",
            definition.label, static_cast<unsigned int>(definition.format9),
            static_cast<unsigned int>(definition.format11), kSize, kSize,
            slot.texture9.Get(), slot.surface9.Get(), slot.handle,
            slot.description.BindFlags);
    }
    return true;
}

bool ClearSlot(Probe& probe, std::size_t index, D3DCOLOR color)
{
    D3DVIEWPORT9 viewport = {};
    viewport.Width = viewport.Height = kSize;
    viewport.MaxZ = 1.0F;
    HRESULT result = probe.device9->SetRenderTarget(0, probe.slots[index].surface9.Get());
    if (SUCCEEDED(result))
        result = probe.device9->SetViewport(&viewport);
    if (SUCCEEDED(result))
        result = probe.device9->Clear(0, nullptr, D3DCLEAR_TARGET, color, 1.0F, 0);
    if (FAILED(result))
    {
        Log(L"[FAIL] D3D9Ex clear of '%s' failed (HRESULT=0x%08lX).\n",
            probe.slots[index].label, static_cast<unsigned long>(result));
        return false;
    }
    return true;
}

bool WriteTriplet(Probe& probe, const Triplet& triplet)
{
    return ClearSlot(probe, 0, triplet.left) &&
        ClearSlot(probe, 1, triplet.right) && ClearSlot(probe, 2, triplet.ui);
}

bool WaitForProducerGpu(Probe& probe)
{
    HRESULT result = probe.query->Issue(D3DISSUE_END);
    if (FAILED(result))
    {
        Log(L"[FAIL] D3D9Ex EVENT Issue failed (HRESULT=0x%08lX).\n",
            static_cast<unsigned long>(result));
        return false;
    }
    const DWORD started = GetTickCount();
    while (GetTickCount() - started < kProducerTimeoutMs)
    {
        result = probe.query->GetData(nullptr, 0, D3DGETDATA_FLUSH);
        if (result == S_OK)
        {
            Log(L"[INFO] Producer GPU completion observed after %lu ms.\n",
                static_cast<unsigned long>(GetTickCount() - started));
            return true;
        }
        if (FAILED(result))
        {
            Log(L"[FAIL] D3D9Ex EVENT GetData failed (HRESULT=0x%08lX).\n",
                static_cast<unsigned long>(result));
            return false;
        }
        Sleep(1);
    }
    Log(L"[FAIL] Producer GPU completion timed out after %lu ms.\n",
        static_cast<unsigned long>(kProducerTimeoutMs));
    return false;
}

bool ReadSharedCenter(Probe& probe, Slot& slot, DWORD& bgra)
{
    D3D11_TEXTURE2D_DESC staging = slot.description;
    staging.Width = staging.Height = 1;
    staging.MipLevels = staging.ArraySize = 1;
    staging.Usage = D3D11_USAGE_STAGING;
    staging.BindFlags = 0;
    staging.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    staging.MiscFlags = 0;
    ComPtr<ID3D11Texture2D> texture;
    HRESULT result = probe.device11->CreateTexture2D(
        &staging, nullptr, texture.GetAddressOf());
    const UINT x = slot.description.Width / 2;
    const UINT y = slot.description.Height / 2;
    const D3D11_BOX box = {x, y, 0, x + 1, y + 1, 1};
    if (SUCCEEDED(result))
    {
        probe.context11->CopySubresourceRegion(
            texture.Get(), 0, 0, 0, 0, slot.texture11.Get(), 0, &box);
        probe.context11->Flush();
    }
    D3D11_MAPPED_SUBRESOURCE mapped = {};
    if (SUCCEEDED(result))
        result = probe.context11->Map(texture.Get(), 0, D3D11_MAP_READ, 0, &mapped);
    if (FAILED(result) || mapped.pData == nullptr)
    {
        Log(L"[FAIL] Shared GPU readback of '%s' failed (HRESULT=0x%08lX).\n",
            slot.label, static_cast<unsigned long>(result));
        return false;
    }
    bgra = slot.fp16
        ? DecodeFp16(static_cast<const std::uint16_t*>(mapped.pData))
        : DecodeR10(*static_cast<const DWORD*>(mapped.pData));
    probe.context11->Unmap(texture.Get(), 0);
    return true;
}

bool VerifySharedTriplet(Probe& probe, const Triplet& expected, const wchar_t* stage)
{
    const std::array<D3DCOLOR, 3> colors = {
        expected.left, expected.right, expected.ui};
    bool matches = true;
    for (std::size_t index = 0; index < probe.slots.size(); ++index)
    {
        DWORD observed = 0;
        if (!ReadSharedCenter(probe, probe.slots[index], observed))
            return false;
        Log(L"[SHARED] %s %s=%08lX expected=%08lX.\n", stage,
            probe.slots[index].label, static_cast<unsigned long>(observed),
            static_cast<unsigned long>(colors[index]));
        if (ByteDistance(observed, colors[index]) > kSharedTolerance)
        {
            Log(L"[FAIL] Shared GPU %s mismatch at '%s'.\n",
                probe.slots[index].label, stage);
            matches = false;
        }
    }
    return matches;
}

bool VerifyLocalTriplet(
    bfvr::shared::SharedTextureConsumer& consumer,
    const Triplet& expected,
    const wchar_t* stage)
{
    std::array<DWORD, 3> pixels = {};
    if (!consumer.ReadCenterPixels(pixels.data(), pixels.size()))
    {
        Log(L"[FAIL] Consumer local readback failed at '%s'.\n", stage);
        return false;
    }
    const std::array<D3DCOLOR, 3> colors = {
        expected.left, expected.right, expected.ui};
    const std::array<const wchar_t*, 3> labels = {L"L", L"R", L"UI"};
    for (std::size_t index = 0; index < pixels.size(); ++index)
    {
        Log(L"[PIXEL] %s %s=%08lX expected=%08lX.\n", stage, labels[index],
            static_cast<unsigned long>(pixels[index]),
            static_cast<unsigned long>(colors[index]));
        if (ByteDistance(pixels[index], colors[index]) > kLocalTolerance)
        {
            Log(L"[FAIL] Local %s mismatch at '%s'.\n", labels[index], stage);
            return false;
        }
    }
    return true;
}

bool CreateConsumer(Probe& probe, LogSink& sink,
    bfvr::shared::SharedTextureConsumer& consumer)
{
    std::array<bfvr::shared::SharedTextureDescription, 3> descriptions = {};
    bfvr::shared::PresentationRequirements requirements = {};
    for (std::size_t index = 0; index < descriptions.size(); ++index)
    {
        descriptions[index].width = kSize;
        descriptions[index].height = kSize;
        descriptions[index].format = static_cast<DWORD>(probe.slots[index].format);
        descriptions[index].transport = static_cast<DWORD>(
            bfvr::shared::SharedTextureTransport::D3D9LegacyHandle);
        bfvr::shared::StoreLegacySharedHandle(
            descriptions[index], probe.slots[index].handle);
    }
    requirements.leftWorldWidth = requirements.rightWorldWidth =
        requirements.uiWidth = kSize;
    requirements.leftWorldHeight = requirements.rightWorldHeight =
        requirements.uiHeight = kSize;
    requirements.format = DXGI_FORMAT_B8G8R8A8_UNORM_SRGB;
    requirements.adapterLuidHigh = probe.adapterLuid.HighPart;
    requirements.adapterLuidLow = probe.adapterLuid.LowPart;
    requirements.minimumFeatureLevel = D3D_FEATURE_LEVEL_11_0;
    requirements.deviceFeatureLevel = static_cast<DWORD>(probe.featureLevel);
    if (!consumer.Initialize(
            probe.device11.Get(), probe.context11.Get(), descriptions.data(),
            descriptions.size(), nullptr, 0, bfvr::shared::DepthEncoding::None,
            0, requirements, ConsumerLog, &sink))
    {
        Log(L"[FAIL] SharedTextureConsumer::Initialize rejected the legacy slots.\n");
        return false;
    }
    if (!sink.sawLegacySlot)
    {
        Log(L"[FAIL] Consumer did not open a legacy D3D9 slot; deferred completion was not exercised.\n");
        return false;
    }
    return true;
}
} // namespace

namespace bfvr::recovery
{
int RunSharedTextureRecoveryProbe(std::FILE* output)
{
    g_output = output != nullptr ? output : stdout;
    Log(L"[INFO] Offline recovery probe: D3D9Ex legacy handles -> production SharedTextureConsumer on D3D11; no OpenXR, game/IPC, swapchain, or settings writes.\n");

    const Triplet tripletA = {
        D3DCOLOR_ARGB(0xFF, 0x33, 0x66, 0xA0),
        D3DCOLOR_ARGB(0xFF, 0xA0, 0x33, 0x66),
        D3DCOLOR_ARGB(0xFF, 0x66, 0xA0, 0x33)};
    const Triplet tripletB = {
        D3DCOLOR_ARGB(0xFF, 0xCC, 0x44, 0x88),
        D3DCOLOR_ARGB(0xFF, 0x44, 0xCC, 0x88),
        D3DCOLOR_ARGB(0xFF, 0x88, 0x44, 0xCC)};
    const Triplet tripletC = {
        D3DCOLOR_ARGB(0xFF, 0x55, 0xDD, 0x22),
        D3DCOLOR_ARGB(0xFF, 0x22, 0x55, 0xDD),
        D3DCOLOR_ARGB(0xFF, 0xDD, 0x22, 0x55)};

    Probe probe;
    if (!CreateDevices(probe))
        return 10;
    if (!CreateSlots(probe))
        return 11;

    LogSink sink;
    bfvr::shared::SharedTextureConsumer consumer;
    if (!CreateConsumer(probe, sink, consumer))
        return 12;

    Log(L"[STEP] Write A and accept it with deferLegacyCompletion=1.\n");
    if (!WriteTriplet(probe, tripletA) || !WaitForProducerGpu(probe))
        return 13;
    if (!consumer.ConsumeFrame(0, false, nullptr, false, true))
    {
        Log(L"[FAIL] Consumer rejected the first deferred legacy frame.\n");
        return 14;
    }
    if (consumer.ConsumeFrame(0, false, nullptr, false, true))
    {
        Log(L"[FAIL] Consumer accepted a second frame while the prior deferred read was pending.\n");
        return 14;
    }
    if (!sink.sawDeferredRejection)
    {
        Log(L"[FAIL] Deferred-pending rejection was not observed; deferred mode was not entered.\n");
        return 14;
    }
    if (!consumer.CompleteFrameConsumption())
    {
        Log(L"[FAIL] CompleteFrameConsumption did not observe GPU completion.\n");
        return 15;
    }
    if (!VerifyLocalTriplet(consumer, tripletA, L"A-after-completion"))
        return 16;

    Log(L"[STEP] One producer B overwrite; do not consume B; retain two local reads.\n");
    if (!WriteTriplet(probe, tripletB) || !WaitForProducerGpu(probe))
        return 17;
    if (!VerifySharedTriplet(probe, tripletB, L"physical-B"))
        return 18;
    if (!VerifyLocalTriplet(consumer, tripletA, L"B-retained-read-1"))
        return 19;
    if (!VerifyLocalTriplet(consumer, tripletA, L"B-retained-read-2"))
        return 19;

    Log(L"[STEP] Write C and accept it normally.\n");
    if (!WriteTriplet(probe, tripletC) || !WaitForProducerGpu(probe))
        return 20;
    if (!VerifySharedTriplet(probe, tripletC, L"physical-C"))
        return 21;
    if (!consumer.ConsumeFrame(0, false, nullptr, false, true))
    {
        Log(L"[FAIL] Consumer rejected the recovered C frame.\n");
        return 22;
    }
    if (!consumer.CompleteFrameConsumption())
    {
        Log(L"[FAIL] CompleteFrameConsumption failed for C.\n");
        return 22;
    }
    if (!VerifyLocalTriplet(consumer, tripletC, L"C-after-recovery"))
        return 23;

    consumer.Shutdown();
    Log(L"[PASS] Recovery probe: A/A/A/C three-slot GPU readbacks verified with real D3D9Ex legacy handles and production deferred completion.\n");
    Log(L"[NOTE] GPU transport/ownership only: acceptance is simulated by direct ConsumeFrame calls, B reuse is one producer overwrite with two retained local reads, and no OpenXR, swapchain, xrEndFrame, or headset behavior is claimed.\n");
    return 0;
}
} // namespace bfvr::recovery
