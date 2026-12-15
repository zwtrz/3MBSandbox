#include "renderer.hpp"
#include <chrono>
#include "render_geometry.hpp"
#include "irradiance.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d11.h>
#include <dxgi1_6.h>
#include <DirectXMath.h>
#include <wrl/client.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <stdexcept>

#include "sceneVS.inc"
#include "shadowVS.inc"
#include "scenePS.inc"
#include "fullVS.inc"
#include "skyPS.inc"
#include "hudPS.inc"
#include "overlayVS.inc"
#include "overlayPS.inc"

namespace cg {
namespace {
using namespace DirectX;
using namespace render;
using Microsoft::WRL::ComPtr;

constexpr unsigned shadowSize = 1536;
constexpr float shadowExtent = 43.f;
constexpr float farPlane = 170.f;

void check(HRESULT hr, const char* operation) {
    if (SUCCEEDED(hr)) return;
    char code[16]{};
    std::snprintf(code, sizeof(code), "0x%08lX", static_cast<unsigned long>(hr));
    throw std::runtime_error(std::string(operation) + " failed (" + code + ")");
}

XMVECTOR vector(Vec3 p) { return XMVectorSet(p.x,p.y,p.z,0); }
XMFLOAT4 padded(Vec3 p, float w = 0) { return {p.x,p.y,p.z,w}; }
struct Frame {
    XMFLOAT4X4 viewProjection, lightProjection;
    XMFLOAT4 eye, forwardTan, rightTan, cameraUp, screen, sunDirection;
    XMFLOAT4 probeOrigin, inverseProbeSpacing, probeDimensions;
    std::array<Color,materialCount> colors;
};
static_assert(sizeof(Frame) == 464);

struct GpuMesh {
    ComPtr<ID3D11Buffer> vertices, indices;
    UINT count{};
};
struct Object {
    Instance data;
    float radius{};
};
struct ResidentChunk {
    GpuMesh ground, pavement, gravel, sidewalk;
    Bounds groundBounds, pavementBounds, gravelBounds, sidewalkBounds, bounds;
    std::array<std::vector<Object>,shapeCount> objects;
};
struct InstanceBatch {
    std::vector<Instance> all;
    std::array<std::vector<Instance>,shapeCount> objects;
    std::array<UINT,shapeCount> offsets{};
    std::vector<const GpuMesh*> grounds,pavements,gravels,sidewalks;
    UINT pavementInstance{}, gravelInstance{}, sidewalkInstance{};
    void clear() {
        all.clear();
        grounds.clear();
        pavements.clear();
        gravels.clear();
        sidewalks.clear();
        for (auto& group : objects) group.clear();
    }
    void pack(const Instance& identity) {
        all.push_back(identity);
        if(!pavements.empty()){
            pavementInstance=static_cast<UINT>(all.size());
            auto asphalt=identity;
            asphalt.material=static_cast<float>(Material::Asphalt);
            asphalt.tint={1.08f,1.10f,1.10f};
            all.push_back(asphalt);
        }
        if(!gravels.empty()){
            gravelInstance=static_cast<UINT>(all.size());
            auto earth=identity;
            earth.material=static_cast<float>(Material::Earth);
            earth.tint={.95f,.91f,.84f};
            all.push_back(earth);
        }
        if(!sidewalks.empty()){
            sidewalkInstance=static_cast<UINT>(all.size());
            auto stone=identity;
            stone.material=static_cast<float>(Material::Stone);
            stone.tint={.88f,.90f,.89f};
            all.push_back(stone);
        }
        for (unsigned i = 0; i < shapeCount; ++i) {
            offsets[i] = static_cast<UINT>(all.size());
            all.insert(all.end(), objects[i].begin(), objects[i].end());
        }
    }
};
struct ViewVolume {
    Vec3 eye, forward, right, up;
    float horizontalTan, verticalTan, horizontalPad, verticalPad;
    bool contains(Vec3 center, float radius) const {
        const Vec3 delta = center - eye;
        const float z = dot(delta,forward);
        return z >= -radius && z <= farPlane + radius
            && std::abs(dot(delta,right)) <= z*horizontalTan + radius*horizontalPad
            && std::abs(dot(delta,up)) <= z*verticalTan + radius*verticalPad;
    }
    bool contains(const Bounds& b) const { return !b.empty() && contains(b.center(),length(b.half())); }
};
struct LightVolume {
    Vec3 center, right, up;
    bool contains(Vec3 point, float radius) const {
        const Vec3 delta = point - center;
        return std::abs(dot(delta,right)) <= shadowExtent + radius
            && std::abs(dot(delta,up)) <= shadowExtent + radius
            && std::abs(dot(delta,sun)) <= 78.f + radius;
    }
    bool contains(const Bounds& b) const { return !b.empty() && contains(b.center(),length(b.half())); }
};

ComPtr<ID3D11Buffer> makeBuffer(ID3D11Device* device, UINT bytes, UINT bind, D3D11_USAGE usage, const void* data = nullptr) {
    D3D11_BUFFER_DESC desc{};
    desc.ByteWidth = bytes;
    desc.BindFlags = bind;
    desc.Usage = usage;
    desc.CPUAccessFlags = usage == D3D11_USAGE_DYNAMIC ? D3D11_CPU_ACCESS_WRITE : 0;
    D3D11_SUBRESOURCE_DATA initial{};
    initial.pSysMem = data;
    ComPtr<ID3D11Buffer> result;
    check(device->CreateBuffer(&desc, data ? &initial : nullptr, &result), "CreateBuffer");
    return result;
}
GpuMesh makeMesh(ID3D11Device* device, const Geometry& geometry) {
    if (geometry.indices.empty()) return {};
    GpuMesh mesh;
    mesh.vertices = makeBuffer(device, static_cast<UINT>(geometry.vertices.size()*sizeof(Vertex)),
                               D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_IMMUTABLE, geometry.vertices.data());
    mesh.indices = makeBuffer(device, static_cast<UINT>(geometry.indices.size()*sizeof(std::uint32_t)),
                              D3D11_BIND_INDEX_BUFFER, D3D11_USAGE_IMMUTABLE, geometry.indices.data());
    mesh.count = static_cast<UINT>(geometry.indices.size());
    return mesh;
}
template<typename Part>
Pose viewModelPartPose(const Part& part) {
    if constexpr (requires { part.rotation; }) {
        return {part.offset, part.rotation};
    } else {
        return {part.offset, {0, 0, 0, 1}};
    }
}
struct OverlayVertex { XMFLOAT2 position, uv; XMFLOAT4 color; };
constexpr DXGI_FORMAT colorFormat = DXGI_FORMAT_R8G8B8A8_UNORM;

} // namespace

struct Renderer::Impl {
    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> context;
    ComPtr<IDXGISwapChain1> swap;
    ComPtr<ID3D11Texture2D> backBuffer, color, depth, shadow, readback;
    ComPtr<ID3D11RenderTargetView> colorTarget;
    ComPtr<ID3D11DepthStencilView> depthTarget, shadowTarget;
    ComPtr<ID3D11ShaderResourceView> shadowResource;
    ComPtr<ID3D11VertexShader> sceneVS, shadowVS, fullVS, overlayVS;
    ComPtr<ID3D11PixelShader> scenePS, skyPS, hudPS, overlayPS;
    ComPtr<ID3D11InputLayout> layout, overlayLayout;
    ComPtr<ID3D11Buffer> overlayBuffer;
    ComPtr<ID3D11ShaderResourceView> overlayAtlas;
    ComPtr<ID3D11SamplerState> overlaySampler;
    ComPtr<ID3D11BlendState> overlayBlend;
    UINT overlayCapacity{};
    std::vector<OverlayVertex> overlayVertices;
    ComPtr<ID3D11Buffer> constants, instanceBuffer;
    ComPtr<ID3D11RasterizerState> raster, shadowRaster, fullRaster;
    ComPtr<ID3D11DepthStencilState> depthWrite, skyDepth, noDepth;
    ComPtr<ID3D11SamplerState> shadowSampler;
    std::array<GpuMesh,shapeCount> shapes;
    std::map<ChunkKey,ResidentChunk> chunks;
    InstanceBatch visible, casters;
    std::vector<Instance> firstPerson;
    RenderStats counters{};
    Irradiance cache;
    std::array<ComPtr<ID3D11Texture3D>,4> probeTextures;
    std::array<ComPtr<ID3D11ShaderResourceView>,4> probeViews;
    ComPtr<ID3D11SamplerState> probeFilter;
    void updateLight(const Physics&,Vec3 eye);
    UINT width{}, height{}, swapFlags{}, capacity{};
    bool drewFrame{};
    struct Timers { ComPtr<ID3D11Query> frequency,begin,shadowEnd,sceneEnd,end; bool pending{}; };
    std::array<Timers,16> timers;
    unsigned nextTimer{};
    std::vector<double> gpuTimes;
    std::vector<GpuPhases> phaseTimes;
    DXGI_ADAPTER_DESC adapterDetails{};
    ComPtr<IDXGIAdapter3> videoMemoryAdapter;
    double presentMs{};
    bool measuring{};
    void measureGpu();

    explicit Impl(HWND window);
    void makePipeline();
    void resize(unsigned w, unsigned h);
    void upload(const Chunk& c);
    void render(const Camera& camera, std::span<const Entity> entities, bool targeted, bool vsync, const Overlay& overlay,
                std::span<const ViewModelPart> viewmodel);
    void drawOverlay(const Overlay& overlay);
    UINT batchDraw(const InstanceBatch& batch, UINT firstInstance);
    void capture(const std::filesystem::path& filename);
};

Renderer::Impl::Impl(HWND window) {
    ComPtr<IDXGIFactory1> factory;
    check(CreateDXGIFactory1(IID_PPV_ARGS(&factory)), "CreateDXGIFactory1");
    ComPtr<IDXGIFactory6> preference;
    ComPtr<IDXGIAdapter1> hardware;
    if (SUCCEEDED(factory.As(&preference))) {
        preference->EnumAdapterByGpuPreference(0, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, IID_PPV_ARGS(&hardware));
        if (hardware) {
            DXGI_ADAPTER_DESC1 details{};
            hardware->GetDesc1(&details);
            if (details.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) hardware.Reset();
        }
    }
    auto createDevice = [&](IDXGIAdapter* adapter, D3D_DRIVER_TYPE driver) {
        constexpr D3D_FEATURE_LEVEL feature = D3D_FEATURE_LEVEL_11_0;
        return D3D11CreateDevice(adapter, driver, nullptr, D3D11_CREATE_DEVICE_BGRA_SUPPORT, &feature, 1,
                                 D3D11_SDK_VERSION, device.ReleaseAndGetAddressOf(), nullptr,
                                 context.ReleaseAndGetAddressOf());
    };
    HRESULT result = E_FAIL;
    if (hardware) result = createDevice(hardware.Get(), D3D_DRIVER_TYPE_UNKNOWN);
    if (FAILED(result)) result = createDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE);
    if (FAILED(result)) result = createDevice(nullptr, D3D_DRIVER_TYPE_WARP);
    check(result, "D3D11CreateDevice");

    ComPtr<IDXGIDevice> dxgi;
    ComPtr<IDXGIAdapter> adapter;
    ComPtr<IDXGIFactory2> swapFactory;
    check(device.As(&dxgi), "Query DXGI device");
    check(dxgi->GetAdapter(&adapter), "Get graphics adapter");
    adapter.As(&videoMemoryAdapter);
    check(adapter->GetDesc(&adapterDetails), "Get graphics adapter description");
    check(adapter->GetParent(IID_PPV_ARGS(&swapFactory)), "Get swap chain factory");
    ComPtr<IDXGIFactory5> tearingFactory;
    BOOL canTear = FALSE;
    if (SUCCEEDED(swapFactory.As(&tearingFactory))) {
        tearingFactory->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING, &canTear, sizeof(canTear));
    }
    if (canTear) swapFlags = DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING;

    DXGI_SWAP_CHAIN_DESC1 desc{};
    desc.Format = colorFormat;
    desc.SampleDesc.Count = 1;
    desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    desc.BufferCount = 2;
    desc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    desc.Flags = swapFlags;
    check(swapFactory->CreateSwapChainForHwnd(device.Get(), window, &desc, nullptr, nullptr, &swap),
          "CreateSwapChainForHwnd");
    check(swapFactory->MakeWindowAssociation(window, DXGI_MWA_NO_ALT_ENTER), "MakeWindowAssociation");
    makePipeline();
    RECT client{};
    GetClientRect(window, &client);
    resize(static_cast<unsigned>(std::max(1L,client.right)), static_cast<unsigned>(std::max(1L,client.bottom)));
}

void Renderer::Impl::makePipeline() {
    check(device->CreateVertexShader(cg_sceneVS,sizeof(cg_sceneVS),nullptr,&sceneVS), "Create scene vertex shader");
    check(device->CreateVertexShader(cg_shadowVS,sizeof(cg_shadowVS),nullptr,&shadowVS), "Create shadow vertex shader");
    check(device->CreateVertexShader(cg_fullVS,sizeof(cg_fullVS),nullptr,&fullVS), "Create screen vertex shader");
    check(device->CreatePixelShader(cg_scenePS,sizeof(cg_scenePS),nullptr,&scenePS), "Create scene pixel shader");
    check(device->CreatePixelShader(cg_skyPS,sizeof(cg_skyPS),nullptr,&skyPS), "Create sky pixel shader");
    check(device->CreatePixelShader(cg_hudPS,sizeof(cg_hudPS),nullptr,&hudPS), "Create HUD pixel shader");
    check(device->CreateVertexShader(cg_overlayVS,sizeof(cg_overlayVS),nullptr,&overlayVS), "Create overlay vertex shader");
    check(device->CreatePixelShader(cg_overlayPS,sizeof(cg_overlayPS),nullptr,&overlayPS), "Create overlay pixel shader");
    constexpr D3D11_INPUT_ELEMENT_DESC overlayInputs[]{
        {"POSITION",0,DXGI_FORMAT_R32G32_FLOAT,0,offsetof(OverlayVertex,position),D3D11_INPUT_PER_VERTEX_DATA,0},
        {"TEXCOORD",0,DXGI_FORMAT_R32G32_FLOAT,0,offsetof(OverlayVertex,uv),D3D11_INPUT_PER_VERTEX_DATA,0},
        {"COLOR",0,DXGI_FORMAT_R32G32B32A32_FLOAT,0,offsetof(OverlayVertex,color),D3D11_INPUT_PER_VERTEX_DATA,0},
    };
    check(device->CreateInputLayout(overlayInputs,3,cg_overlayVS,sizeof(cg_overlayVS),&overlayLayout), "Create overlay input layout");
    D3D11_BLEND_DESC blend{};
    auto& target = blend.RenderTarget[0];
    target.BlendEnable=TRUE; target.SrcBlend=D3D11_BLEND_SRC_ALPHA; target.DestBlend=D3D11_BLEND_INV_SRC_ALPHA;
    target.BlendOp=D3D11_BLEND_OP_ADD; target.SrcBlendAlpha=D3D11_BLEND_ONE;
    target.DestBlendAlpha=D3D11_BLEND_INV_SRC_ALPHA; target.BlendOpAlpha=D3D11_BLEND_OP_ADD;
    target.RenderTargetWriteMask=D3D11_COLOR_WRITE_ENABLE_ALL;
    check(device->CreateBlendState(&blend,&overlayBlend), "Create overlay blend state");
    D3D11_SAMPLER_DESC atlasFilter{};
    atlasFilter.Filter=D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    atlasFilter.AddressU=atlasFilter.AddressV=atlasFilter.AddressW=D3D11_TEXTURE_ADDRESS_CLAMP;
    atlasFilter.MaxLOD=D3D11_FLOAT32_MAX;
    check(device->CreateSamplerState(&atlasFilter,&overlaySampler), "Create overlay sampler");

    // Printable ASCII in a memory-only atlas, rasterized with a Windows system font.
    constexpr int atlasWidth=256, atlasHeight=168;
    BITMAPINFO bitmap{};
    bitmap.bmiHeader.biSize=sizeof(BITMAPINFOHEADER); bitmap.bmiHeader.biWidth=atlasWidth;
    bitmap.bmiHeader.biHeight=-atlasHeight; bitmap.bmiHeader.biPlanes=1;
    bitmap.bmiHeader.biBitCount=32; bitmap.bmiHeader.biCompression=BI_RGB;
    void* pixels=nullptr;
    HDC dc=CreateCompatibleDC(nullptr);
    HBITMAP image=dc ? CreateDIBSection(dc,&bitmap,DIB_RGB_COLORS,&pixels,nullptr,0) : nullptr;
    HFONT font=CreateFontW(-21,0,0,0,FW_NORMAL,FALSE,FALSE,FALSE,ANSI_CHARSET,OUT_DEFAULT_PRECIS,
                           CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,FIXED_PITCH | FF_MODERN,L"Consolas");
    if (!dc || !image || !font) {
        if (font) DeleteObject(font);
        if (image) DeleteObject(image);
        if (dc) DeleteDC(dc);
        throw std::runtime_error("Could not create overlay font atlas");
    }
    auto oldImage=SelectObject(dc,image); auto oldFont=SelectObject(dc,font);
    std::memset(pixels,0,atlasWidth*atlasHeight*4);
    SetBkMode(dc,TRANSPARENT); SetTextColor(dc,RGB(255,255,255));
    for (int c=32;c<127;++c) { char ch=static_cast<char>(c); TextOutA(dc,(c%16)*16,(c/16-2)*24,&ch,1); }
    GdiFlush();
    static_cast<unsigned*>(pixels)[(atlasHeight-1)*atlasWidth+atlasWidth-1]=0xffffffffu;
    D3D11_TEXTURE2D_DESC atlasDesc{};
    atlasDesc.Width=atlasWidth; atlasDesc.Height=atlasHeight; atlasDesc.MipLevels=atlasDesc.ArraySize=1;
    atlasDesc.Format=DXGI_FORMAT_B8G8R8A8_UNORM; atlasDesc.SampleDesc.Count=1;
    atlasDesc.Usage=D3D11_USAGE_IMMUTABLE; atlasDesc.BindFlags=D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA atlasData{}; atlasData.pSysMem=pixels; atlasData.SysMemPitch=atlasWidth*4;
    ComPtr<ID3D11Texture2D> atlas;
    HRESULT atlasResult=device->CreateTexture2D(&atlasDesc,&atlasData,&atlas);
    SelectObject(dc,oldFont); SelectObject(dc,oldImage); DeleteObject(font); DeleteObject(image); DeleteDC(dc);
    check(atlasResult,"Create overlay font texture");
    check(device->CreateShaderResourceView(atlas.Get(),nullptr,&overlayAtlas),"Create overlay font view");

    constexpr D3D11_INPUT_CLASSIFICATION vertex = D3D11_INPUT_PER_VERTEX_DATA;
    constexpr D3D11_INPUT_CLASSIFICATION instance = D3D11_INPUT_PER_INSTANCE_DATA;
    constexpr DXGI_FORMAT f3 = DXGI_FORMAT_R32G32B32_FLOAT, f4 = DXGI_FORMAT_R32G32B32A32_FLOAT;
    constexpr D3D11_INPUT_ELEMENT_DESC inputs[]{
        {"POSITION",0,f3,0,offsetof(Vertex,position),vertex,0},
        {"NORMAL",0,f3,0,offsetof(Vertex,normal),vertex,0},
        {"AXIS",0,f3,1,offsetof(Instance,x),instance,1},
        {"AXIS",1,f3,1,offsetof(Instance,y),instance,1},
        {"AXIS",2,f3,1,offsetof(Instance,z),instance,1},
        {"TRANSLATION",0,f4,1,offsetof(Instance,position),instance,1},
        {"COLOR",0,f4,1,offsetof(Instance,tint),instance,1},
        {"HALFSIZE",0,f3,1,offsetof(Instance,half),instance,1},
    };
    check(device->CreateInputLayout(inputs, static_cast<UINT>(std::size(inputs)),
                                   cg_sceneVS,sizeof(cg_sceneVS),&layout), "Create scene input layout");
    constants = makeBuffer(device.Get(), sizeof(Frame), D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT);
    shapes = {makeMesh(device.Get(),boxGeometry()), makeMesh(device.Get(),sphereGeometry()),
              makeMesh(device.Get(),roundGeometry(false)), makeMesh(device.Get(),roundGeometry(true)), makeMesh(device.Get(),vesselGeometry())};

    D3D11_RASTERIZER_DESC scan{};
    scan.FillMode = D3D11_FILL_SOLID;
    scan.CullMode = D3D11_CULL_BACK;
    scan.DepthClipEnable = TRUE;
    check(device->CreateRasterizerState(&scan,&raster), "Create scene rasterizer state");
    scan.CullMode = D3D11_CULL_NONE;
    check(device->CreateRasterizerState(&scan,&fullRaster), "Create screen rasterizer state");
    scan.DepthBias = 24;
    scan.SlopeScaledDepthBias = 1.25f;
    check(device->CreateRasterizerState(&scan,&shadowRaster), "Create shadow rasterizer state");

    D3D11_DEPTH_STENCIL_DESC z{};
    z.DepthEnable = TRUE;
    z.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    z.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    check(device->CreateDepthStencilState(&z,&depthWrite), "Create depth state");
    z.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    check(device->CreateDepthStencilState(&z,&skyDepth), "Create sky depth state");
    z.DepthEnable = FALSE;
    check(device->CreateDepthStencilState(&z,&noDepth), "Create overlay depth state");

    D3D11_TEXTURE2D_DESC map{};
    map.Width = map.Height = shadowSize;
    map.ArraySize = map.MipLevels = map.SampleDesc.Count = 1;
    map.Format = DXGI_FORMAT_R24G8_TYPELESS;
    map.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
    check(device->CreateTexture2D(&map,nullptr,&shadow), "Create sun shadow texture");
    D3D11_DEPTH_STENCIL_VIEW_DESC dsv{};
    dsv.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    dsv.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
    check(device->CreateDepthStencilView(shadow.Get(),&dsv,&shadowTarget), "Create sun shadow depth view");
    D3D11_SHADER_RESOURCE_VIEW_DESC srv{};
    srv.Format = DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
    srv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srv.Texture2D.MipLevels = 1;
    check(device->CreateShaderResourceView(shadow.Get(),&srv,&shadowResource), "Create sun shadow read view");
    D3D11_SAMPLER_DESC filter{};
    filter.Filter = D3D11_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT;
    filter.AddressU = filter.AddressV = filter.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    filter.ComparisonFunc = D3D11_COMPARISON_LESS_EQUAL;
    check(device->CreateSamplerState(&filter,&shadowSampler), "Create shadow filter");
}

void Renderer::Impl::resize(unsigned w, unsigned h) {
    if (!w || !h || (width == w && height == h)) return;
    context->OMSetRenderTargets(0,nullptr,nullptr);
    backBuffer.Reset();
    colorTarget.Reset();
    depthTarget.Reset();
    color.Reset();
    depth.Reset();
    readback.Reset();
    drewFrame = false;
    check(swap->ResizeBuffers(0,w,h,DXGI_FORMAT_UNKNOWN,swapFlags), "ResizeBuffers");
    check(swap->GetBuffer(0,IID_PPV_ARGS(&backBuffer)), "Get back buffer");

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = w;
    desc.Height = h;
    desc.MipLevels = desc.ArraySize = desc.SampleDesc.Count = 1;
    desc.Format = colorFormat;
    desc.BindFlags = D3D11_BIND_RENDER_TARGET;
    check(device->CreateTexture2D(&desc,nullptr,&color), "Create presented color texture");
    check(device->CreateRenderTargetView(color.Get(),nullptr,&colorTarget), "Create color target");
    desc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    desc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    check(device->CreateTexture2D(&desc,nullptr,&depth), "Create camera depth texture");
    check(device->CreateDepthStencilView(depth.Get(),nullptr,&depthTarget), "Create camera depth target");
    width = w;
    height = h;
}

void Renderer::Impl::upload(const Chunk& c) {
    ResidentChunk resident;
    const Geometry terrain = terrainGeometry(c.ground);
    resident.ground = makeMesh(device.Get(),terrain);
    resident.groundBounds = terrain.bounds;
    resident.bounds = terrain.bounds;
    if(!c.pavement.indices.empty()){
        const auto pavement=terrainGeometry(c.pavement);
        resident.pavement=makeMesh(device.Get(),pavement);
        resident.pavementBounds=pavement.bounds;
        resident.bounds.add(pavement.bounds);
    }
    if(!c.gravel.indices.empty()){
        const auto gravel=terrainGeometry(c.gravel);
        resident.gravel=makeMesh(device.Get(),gravel);
        resident.gravelBounds=gravel.bounds;
        resident.bounds.add(gravel.bounds);
    }
    if(!c.sidewalk.indices.empty()){
        const auto sidewalk=terrainGeometry(c.sidewalk);
        resident.sidewalk=makeMesh(device.Get(),sidewalk);
        resident.sidewalkBounds=sidewalk.bounds;
        resident.bounds.add(sidewalk.bounds);
    }
    for (const auto& e : c.entities) {
        if (e.role != Role::Static && e.role != Role::Decor) continue;
        resident.objects[static_cast<unsigned>(e.shape)].push_back({makeInstance(e),length(validHalf(e.half))});
        resident.bounds.add(entityBounds(e));
    }
    chunks.insert_or_assign(c.key,std::move(resident));
    counters.chunks = static_cast<unsigned>(chunks.size());
    ++counters.uploads;
}

UINT Renderer::Impl::batchDraw(const InstanceBatch& batch, UINT firstInstance) {
    constexpr UINT strides[]{sizeof(Vertex),sizeof(Instance)};
    constexpr UINT offsets[]{0,0};
    UINT submissions=0;
    auto draw = [&](const GpuMesh& mesh, UINT count, UINT instanceOffset) {
        ID3D11Buffer* buffers[]{mesh.vertices.Get(),instanceBuffer.Get()};
        context->IASetVertexBuffers(0,2,buffers,strides,offsets);
        context->IASetIndexBuffer(mesh.indices.Get(),DXGI_FORMAT_R32_UINT,0);
        context->DrawIndexedInstanced(mesh.count,count,0,0,firstInstance+instanceOffset);
        ++submissions;
    };
    for (const auto* ground : batch.grounds) draw(*ground,1,0);
    for (const auto* pavement : batch.pavements) draw(*pavement,1,batch.pavementInstance);
    for (const auto* gravel : batch.gravels) draw(*gravel,1,batch.gravelInstance);
    for (const auto* sidewalk : batch.sidewalks) draw(*sidewalk,1,batch.sidewalkInstance);
    for (unsigned i = 0; i < shapeCount; ++i) {
        if (!batch.objects[i].empty()) draw(shapes[i],static_cast<UINT>(batch.objects[i].size()),batch.offsets[i]);
    }
    return submissions;
}

void Renderer::Impl::updateLight(const Physics& physics,Vec3 eye){
    if(!probeFilter){
        D3D11_SAMPLER_DESC filter{};
        filter.Filter=D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        filter.AddressU=filter.AddressV=filter.AddressW=D3D11_TEXTURE_ADDRESS_CLAMP;
        filter.MaxAnisotropy=1;
        filter.ComparisonFunc=D3D11_COMPARISON_NEVER;
        filter.MaxLOD=D3D11_FLOAT32_MAX;
        check(device->CreateSamplerState(&filter,&probeFilter),"Create irradiance sampler");
        D3D11_TEXTURE3D_DESC desc{Irradiance::width,Irradiance::height,Irradiance::depth,1,
                                 DXGI_FORMAT_R32G32B32A32_FLOAT,D3D11_USAGE_DEFAULT,D3D11_BIND_SHADER_RESOURCE,0,0};
        for(unsigned i=0;i<4;++i){
            check(device->CreateTexture3D(&desc,nullptr,&probeTextures[i]),"Create irradiance texture");
            check(device->CreateShaderResourceView(probeTextures[i].Get(),nullptr,&probeViews[i]),"Create irradiance view");
        }
    }
    std::array<Vec3,12> colors{};
    for(unsigned i=0;i<colors.size();++i)colors[i]={palette[i].r,palette[i].g,palette[i].b};
    cache.update(physics,eye,sun,colors);
    counters.probes=cache.valid;
    counters.rays=cache.rays;
    ID3D11ShaderResourceView* empty[4]{};
    context->PSSetShaderResources(1,4,empty);
    constexpr UINT row=Irradiance::width*sizeof(Irradiance::Coefficient);
    for(unsigned i=0;i<4;++i){
        context->UpdateSubresource(probeTextures[i].Get(),0,nullptr,cache.data[i].data(),row,row*Irradiance::height);
        context->PSSetShaderResources(i+1,1,probeViews[i].GetAddressOf());
    }
    context->PSSetSamplers(1,1,probeFilter.GetAddressOf());
}

void Renderer::Impl::measureGpu(){
    for(auto& q:timers){
        D3D11_QUERY_DESC desc{D3D11_QUERY_TIMESTAMP_DISJOINT,0};
        check(device->CreateQuery(&desc,&q.frequency),"Create GPU clock query");
        desc.Query=D3D11_QUERY_TIMESTAMP;
        check(device->CreateQuery(&desc,&q.begin),"Create GPU begin query");
        check(device->CreateQuery(&desc,&q.shadowEnd),"Create GPU shadow timestamp");
        check(device->CreateQuery(&desc,&q.sceneEnd),"Create GPU scene timestamp");
        check(device->CreateQuery(&desc,&q.end),"Create GPU end query");
    }
    measuring=true;
}

void Renderer::Impl::render(const Camera& camera, std::span<const Entity> entities, bool targeted, bool vsync, const Overlay& overlay,
                            std::span<const ViewModelPart> viewmodel) {
    const Vec3 forward = length(camera.forward) > .001f ? unit(camera.forward) : Vec3{0,0,1};
    const Vec3 horizontal = cross({0,1,0},forward);
    const Vec3 right = length(horizontal) > .001f ? unit(horizontal) : Vec3{1,0,0};
    const Vec3 up = cross(forward,right);
    const float aspect = static_cast<float>(width) / static_cast<float>(height);
    const float fov = std::clamp(camera.verticalFov,.18f,2.72f);
    const float vt = std::tan(fov*.5f), ht = vt*aspect;
    const ViewVolume view{camera.eye,forward,right,up,ht,vt,std::sqrt(1+ht*ht),std::sqrt(1+vt*vt)};
    const Vec3 lightRight = unit(cross({0,1,0},sun*-1.f));
    const Vec3 lightUp = cross(sun*-1.f,lightRight);
    const Vec3 shadowCenter = camera.eye + forward*7.f;
    const float pitch = 2*shadowExtent / shadowSize;
    auto snap = [&](Vec3 axis) {
        const float value = dot(shadowCenter,axis);
        return axis*(std::round(value/pitch)*pitch-value);
    };
    const Vec3 snapped = shadowCenter + snap(lightRight) + snap(lightUp);
    const LightVolume light{snapped,lightRight,lightUp};

    visible.clear();
    casters.clear();
    counters.terrainDepth=counters.roofDepth=counters.canopyDepth=0;
    for (const auto& [key,chunk] : chunks) {
        const bool inView = view.contains(chunk.bounds);
        const bool inLight = light.contains(chunk.bounds);
        if (!inView && !inLight) continue;
        if(chunk.ground.count&&inView&&view.contains(chunk.groundBounds)){
            visible.grounds.push_back(&chunk.ground);
            if(measuring){
                const auto& bounds=chunk.groundBounds;
                const float farDepth=dot(bounds.center()-camera.eye,forward)+dot(bounds.half(),absolute(forward));
                counters.terrainDepth=std::max(counters.terrainDepth,std::min(farPlane,farDepth));
            }
        }
        if (chunk.ground.count && inLight && light.contains(chunk.groundBounds)) casters.grounds.push_back(&chunk.ground);
        if(chunk.pavement.count&&inView&&view.contains(chunk.pavementBounds))visible.pavements.push_back(&chunk.pavement);
        if(chunk.gravel.count&&inView&&view.contains(chunk.gravelBounds))visible.gravels.push_back(&chunk.gravel);
        if(chunk.sidewalk.count&&inView&&view.contains(chunk.sidewalkBounds))visible.sidewalks.push_back(&chunk.sidewalk);
        for (unsigned i = 0; i < shapeCount; ++i) {
            for (const auto& object : chunk.objects[i]) {
                if(inView&&view.contains(object.data.position,object.radius)){
                    visible.objects[i].push_back(object.data);
                    if(measuring){
                        const float objectDepth=dot(object.data.position-camera.eye,forward);
                        if(objectDepth<=farPlane&&object.data.material==static_cast<float>(Material::Roof))
                            counters.roofDepth=std::max(counters.roofDepth,objectDepth);
                        if(objectDepth<=farPlane&&object.data.material==static_cast<float>(Material::Foliage))
                            counters.canopyDepth=std::max(counters.canopyDepth,objectDepth);
                    }
                }
                if (inLight && light.contains(object.data.position,object.radius)) casters.objects[i].push_back(object.data);
            }
        }
    }
    counters.dynamicInstances=0;
    for (const auto& e : entities) {
        const float radius = length(validHalf(e.half));
        const auto shape = static_cast<unsigned>(e.shape);
        if (view.contains(e.pose.p,radius)){visible.objects[shape].push_back(makeInstance(e));++counters.dynamicInstances;}
        if (light.contains(e.pose.p,radius)) casters.objects[shape].push_back(makeInstance(e));
    }

    Entity ground;
    ground.material = Material::Grass;
    ground.half = {1,1,1};
    const Instance identity = makeInstance(ground);
    visible.pack(identity);
    casters.pack(identity);
    counters.instances = static_cast<unsigned>(visible.all.size()-visible.offsets[0] + visible.grounds.size());
    counters.shadowInstances=static_cast<unsigned>(casters.all.size()-casters.offsets[0]+casters.grounds.size());
    const UINT total = std::max(static_cast<UINT>(visible.all.size()+casters.all.size()),
                                static_cast<UINT>(viewmodel.size()));
    if (total > capacity) {
        const UINT next = std::bit_ceil(total);
        instanceBuffer = makeBuffer(device.Get(),next*sizeof(Instance),D3D11_BIND_VERTEX_BUFFER,D3D11_USAGE_DYNAMIC);
        capacity = next;
    }
    D3D11_MAPPED_SUBRESOURCE mapped{};
    check(context->Map(instanceBuffer.Get(),0,D3D11_MAP_WRITE_DISCARD,0,&mapped), "Map frame instances");
    auto* instances = static_cast<Instance*>(mapped.pData);
    std::memcpy(instances,visible.all.data(),visible.all.size()*sizeof(Instance));
    std::memcpy(instances+visible.all.size(),casters.all.data(),casters.all.size()*sizeof(Instance));
    context->Unmap(instanceBuffer.Get(),0);

    Frame frame{};
    XMStoreFloat4x4(&frame.viewProjection, XMMatrixLookToLH(vector(camera.eye),vector(forward),vector(up))
                   * XMMatrixPerspectiveFovLH(fov,aspect,.055f,farPlane));
    XMStoreFloat4x4(&frame.lightProjection, XMMatrixLookToLH(vector(snapped + sun*79.f),vector(sun*-1.f),vector(lightUp))
                   * XMMatrixOrthographicLH(2*shadowExtent,2*shadowExtent,.5f,157.f));
    frame.eye = padded(camera.eye);
    frame.forwardTan = padded(forward,vt);
    frame.rightTan = padded(right,ht);
    frame.cameraUp = padded(up);
    frame.screen = {static_cast<float>(width),static_cast<float>(height),targeted ? 1.f : 0.f,1.f/shadowSize};
    frame.sunDirection = padded(sun);
    if(probeFilter){
        frame.probeOrigin={float(cache.origin.x),float(cache.origin.y),float(cache.origin.z),0};
        frame.inverseProbeSpacing={1.f/Irradiance::spacing.x,1.f/Irradiance::spacing.y,1.f/Irradiance::spacing.z,0};
        frame.probeDimensions={Irradiance::width,Irradiance::height,Irradiance::depth,0};
    }
    frame.colors = palette;
    context->UpdateSubresource(constants.Get(),0,nullptr,&frame,0,0);

    const D3D11_VIEWPORT shadowViewport{0,0,shadowSize,shadowSize,0,1};
    const D3D11_VIEWPORT viewport{0,0,static_cast<float>(width),static_cast<float>(height),0,1};
    ID3D11ShaderResourceView* unbind{};
    context->PSSetShaderResources(0,1,&unbind);
    context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    context->IASetInputLayout(layout.Get());
    context->VSSetConstantBuffers(0,1,constants.GetAddressOf());
    context->PSSetConstantBuffers(0,1,constants.GetAddressOf());
    Timers* timing=nullptr;
    if(measuring){
        auto& q=timers[nextTimer++%timers.size()];
        D3D11_QUERY_DATA_TIMESTAMP_DISJOINT frequency{};
        UINT64 begin{},shadowEnd{},sceneEnd{},end{};
        constexpr UINT flags=D3D11_ASYNC_GETDATA_DONOTFLUSH;
        if(q.pending && context->GetData(q.frequency.Get(),&frequency,sizeof(frequency),flags)==S_OK
           && context->GetData(q.begin.Get(),&begin,sizeof(begin),flags)==S_OK
           && context->GetData(q.shadowEnd.Get(),&shadowEnd,sizeof(shadowEnd),flags)==S_OK
           && context->GetData(q.sceneEnd.Get(),&sceneEnd,sizeof(sceneEnd),flags)==S_OK
           && context->GetData(q.end.Get(),&end,sizeof(end),flags)==S_OK){
            if(!frequency.Disjoint&&frequency.Frequency&&begin<=shadowEnd&&shadowEnd<=sceneEnd&&sceneEnd<=end){
                const double scale=1000./double(frequency.Frequency);
                gpuTimes.push_back(double(end-begin)*scale);
                phaseTimes.push_back({gpuTimes.back(),double(shadowEnd-begin)*scale,double(sceneEnd-shadowEnd)*scale});
            }
            q.pending=false;
        }
        if(!q.pending){
            timing=&q;
            context->Begin(q.frequency.Get());
            context->End(q.begin.Get());
        }
    }
    context->RSSetViewports(1,&shadowViewport);
    context->RSSetState(shadowRaster.Get());
    context->OMSetDepthStencilState(depthWrite.Get(),0);
    context->OMSetRenderTargets(0,nullptr,shadowTarget.Get());
    context->ClearDepthStencilView(shadowTarget.Get(),D3D11_CLEAR_DEPTH,1.f,0);
    context->VSSetShader(shadowVS.Get(),nullptr,0);
    context->PSSetShader(nullptr,nullptr,0);
    counters.shadowDraws=batchDraw(casters,static_cast<UINT>(visible.all.size()));
    if(timing)context->End(timing->shadowEnd.Get());

    context->RSSetViewports(1,&viewport);
    context->RSSetState(raster.Get());
    context->OMSetRenderTargets(1,colorTarget.GetAddressOf(),depthTarget.Get());
    context->ClearDepthStencilView(depthTarget.Get(),D3D11_CLEAR_DEPTH,1.f,0);
    context->VSSetShader(sceneVS.Get(),nullptr,0);
    context->PSSetShader(scenePS.Get(),nullptr,0);
    context->PSSetShaderResources(0,1,shadowResource.GetAddressOf());
    context->PSSetSamplers(0,1,shadowSampler.GetAddressOf());
    counters.sceneDraws=batchDraw(visible,0);
    if(timing)context->End(timing->sceneEnd.Get());

    context->IASetInputLayout(nullptr);
    context->RSSetState(fullRaster.Get());
    context->OMSetDepthStencilState(skyDepth.Get(),0);
    context->VSSetShader(fullVS.Get(),nullptr,0);
    context->PSSetShader(skyPS.Get(),nullptr,0);
    context->Draw(3,0);
    if(!viewmodel.empty()){
        firstPerson.clear();
        firstPerson.reserve(viewmodel.size());
        for(const auto& part:viewmodel){
            firstPerson.push_back(makeInstance({0,Role::Decor,part.shape,part.material,viewModelPartPose(part),part.half,part.tint}));
        }
        D3D11_MAPPED_SUBRESOURCE viewMap{};
        check(context->Map(instanceBuffer.Get(),0,D3D11_MAP_WRITE_DISCARD,0,&viewMap),"Map first-person instances");
        std::memcpy(viewMap.pData,firstPerson.data(),firstPerson.size()*sizeof(Instance));
        context->Unmap(instanceBuffer.Get(),0);
        Frame viewFrame=frame;
        XMStoreFloat4x4(&viewFrame.viewProjection,XMMatrixPerspectiveFovLH(1.08f,aspect,.015f,2.f));
        XMStoreFloat4x4(&viewFrame.lightProjection,XMMatrixTranslation(3.f,3.f,3.f));
        viewFrame.eye={};
        viewFrame.probeDimensions={};
        viewFrame.inverseProbeSpacing={};
        viewFrame.probeOrigin={};
        viewFrame.sunDirection=padded(unit({-.45f,.70f,-.50f}));
        context->UpdateSubresource(constants.Get(),0,nullptr,&viewFrame,0,0);
        context->ClearDepthStencilView(depthTarget.Get(),D3D11_CLEAR_DEPTH,1.f,0);
        context->OMSetDepthStencilState(depthWrite.Get(),0);
        context->IASetInputLayout(layout.Get());
        context->VSSetShader(sceneVS.Get(),nullptr,0);
        context->PSSetShader(scenePS.Get(),nullptr,0);
        const UINT strides[]{sizeof(Vertex),sizeof(Instance)};
        const UINT offsets[]{0,0};
        context->VSSetConstantBuffers(0,1,constants.GetAddressOf());
        for(unsigned i=0;i<viewmodel.size();++i){
            const auto shape=static_cast<unsigned>(viewmodel[i].shape);
            ID3D11Buffer* buffers[]{shapes[shape].vertices.Get(),instanceBuffer.Get()};
            context->IASetVertexBuffers(0,2,buffers,strides,offsets);
            context->IASetIndexBuffer(shapes[shape].indices.Get(),DXGI_FORMAT_R32_UINT,0);
            context->DrawIndexedInstanced(shapes[shape].count,1,0,0,i);
        }
        context->UpdateSubresource(constants.Get(),0,nullptr,&frame,0,0);
    }
    context->OMSetDepthStencilState(noDepth.Get(),0);
    if(overlay.panelY<.6f){
        context->PSSetShader(hudPS.Get(),nullptr,0);
        context->Draw(3,0);
    }
    drawOverlay(overlay);

    context->OMSetRenderTargets(0,nullptr,nullptr);
    context->CopyResource(backBuffer.Get(),color.Get());
    if(timing){
        context->End(timing->end.Get());
        context->End(timing->frequency.Get());
        timing->pending=true;
    }
    const auto presentStart=std::chrono::steady_clock::now();
    check(swap->Present(vsync ? 1 : 0,!vsync && swapFlags ? DXGI_PRESENT_ALLOW_TEARING : 0), "Present");
    presentMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-presentStart).count();
    drewFrame = true;
}

void Renderer::Impl::drawOverlay(const Overlay& overlay) {
    auto& vertices=overlayVertices;
    vertices.clear();
    auto quad = [&](float x, float y, float w, float h, float u0, float v0, float u1, float v1, XMFLOAT4 color) {
        const float l=2*x/width-1, r=2*(x+w)/width-1, t=1-2*y/height, b=1-2*(y+h)/height;
        const OverlayVertex a{{l,t},{u0,v0},color}, b0{{r,t},{u1,v0},color};
        const OverlayVertex c{{l,b},{u0,v1},color}, d{{r,b},{u1,v1},color};
        vertices.insert(vertices.end(),{a,b0,c,c,b0,d});
    };
    constexpr float u=255.5f/256.f, v=167.5f/168.f;
    if (overlay.panelW>0 && overlay.panelH>0) {
        quad(overlay.panelX*width,overlay.panelY*height,overlay.panelW*width,overlay.panelH*height,u,v,u,v,{.025f,.035f,.05f,.88f});
    }
    for(const auto& r:overlay.rectangles)
        quad(r.x*width,r.y*height,r.w*width,r.h*height,u,v,u,v,{r.color.x,r.color.y,r.color.z,1.f});
    const float scale=std::min(static_cast<float>(height)/1080.f,static_cast<float>(width)/1440.f);
    for (const auto& line : overlay.lines) {
        float x=line.x*width, y=line.y*height;
        const XMFLOAT4 ink=line.accent ? XMFLOAT4{1.f,.78f,.38f,1.f} : XMFLOAT4{.97f,.97f,.94f,1.f};
        for (unsigned char raw : line.text) {
            if (raw=='\n') { x=line.x*width; y+=24*scale; continue; }
            const unsigned c=raw>=32 && raw<127 ? raw : '?';
            if (c!=' ') {
                const float u0=float(c%16*16)/256.f, v0=float((c/16-2)*24)/168.f;
                quad(x,y,16*scale,24*scale,u0,v0,u0+16.f/256.f,v0+24.f/168.f,ink);
            }
            x+=12*scale;
        }
    }
    if (vertices.empty()) return;
    const UINT count=static_cast<UINT>(vertices.size());
    if (count>overlayCapacity) {
        overlayCapacity=std::bit_ceil(count);
        overlayBuffer=makeBuffer(device.Get(),overlayCapacity*sizeof(OverlayVertex),D3D11_BIND_VERTEX_BUFFER,D3D11_USAGE_DYNAMIC);
    }
    D3D11_MAPPED_SUBRESOURCE mapped{};
    check(context->Map(overlayBuffer.Get(),0,D3D11_MAP_WRITE_DISCARD,0,&mapped),"Map overlay vertices");
    std::memcpy(mapped.pData,vertices.data(),vertices.size()*sizeof(OverlayVertex));
    context->Unmap(overlayBuffer.Get(),0);
    const UINT stride=sizeof(OverlayVertex), offset=0;
    context->IASetInputLayout(overlayLayout.Get());
    context->IASetVertexBuffers(0,1,overlayBuffer.GetAddressOf(),&stride,&offset);
    context->VSSetShader(overlayVS.Get(),nullptr,0); context->PSSetShader(overlayPS.Get(),nullptr,0);
    context->PSSetShaderResources(5,1,overlayAtlas.GetAddressOf());
    context->PSSetSamplers(2,1,overlaySampler.GetAddressOf());
    context->OMSetBlendState(overlayBlend.Get(),nullptr,0xffffffff);
    context->Draw(count,0);
    context->OMSetBlendState(nullptr,nullptr,0xffffffff);
}

void Renderer::Impl::capture(const std::filesystem::path& filename) {
    if (!drewFrame) throw std::runtime_error("No rendered frame is available for capture");
    if (!readback) {
        D3D11_TEXTURE2D_DESC desc{};
        color->GetDesc(&desc);
        desc.BindFlags = 0;
        desc.Usage = D3D11_USAGE_STAGING;
        desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        check(device->CreateTexture2D(&desc,nullptr,&readback), "Create frame readback texture");
    }
    const auto imageBytes = width * height * 4;
    BITMAPFILEHEADER file{};
    file.bfType = 0x4d42;
    file.bfOffBits = sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER);
    file.bfSize = file.bfOffBits + imageBytes;
    BITMAPINFOHEADER info{};
    info.biSize = sizeof(info);
    info.biWidth = static_cast<LONG>(width);
    info.biHeight = -static_cast<LONG>(height);
    info.biPlanes = 1;
    info.biBitCount = 32;
    info.biCompression = BI_RGB;
    info.biSizeImage = imageBytes;
    std::ofstream output(filename,std::ios::binary);
    if (!output) throw std::runtime_error("Could not open frame capture");
    output.write(reinterpret_cast<const char*>(&file),sizeof(file));
    output.write(reinterpret_cast<const char*>(&info),sizeof(info));
    std::vector<char> row(width*4);
    context->CopyResource(readback.Get(),color.Get());
    D3D11_MAPPED_SUBRESOURCE mapped{};
    check(context->Map(readback.Get(),0,D3D11_MAP_READ,0,&mapped), "Map frame readback");
    for (UINT y = 0; y < height; ++y) {
        const auto* source = static_cast<const char*>(mapped.pData) + size_t(y)*mapped.RowPitch;
        for (UINT x = 0; x < width; ++x) {
            row[4*x] = source[4*x+2];
            row[4*x+1] = source[4*x+1];
            row[4*x+2] = source[4*x];
            row[4*x+3] = static_cast<char>(255);
        }
        output.write(row.data(),static_cast<std::streamsize>(row.size()));
    }
    context->Unmap(readback.Get(),0);
    if (!output) throw std::runtime_error("Could not write frame capture");
}

Renderer::Renderer(void* hwnd) : impl(std::make_unique<Impl>(static_cast<HWND>(hwnd))) {}
Renderer::~Renderer() = default;
void Renderer::resize(unsigned w, unsigned h) { impl->resize(w,h); }
void Renderer::upload(const Chunk& c) { impl->upload(c); }
void Renderer::unload(ChunkKey key) {
    impl->chunks.erase(key);
    impl->counters.chunks = static_cast<unsigned>(impl->chunks.size());
}
void Renderer::invalidate(Vec3 point, float radius) { impl->cache.invalidate(point,radius); }
void Renderer::invalidateChunk(ChunkKey key){impl->cache.invalidateChunk(key);}
void Renderer::updateLight(const Physics& physics, Vec3 eye) { impl->updateLight(physics,eye); }
void Renderer::draw(const Camera& camera, std::span<const Entity> dynamic, bool targeted, bool vsync, const Overlay& overlay,
                    std::span<const ViewModelPart> viewmodel) {
    impl->render(camera,dynamic,targeted,vsync,overlay,viewmodel);
}
void Renderer::capture(const std::filesystem::path& filename) { impl->capture(filename); }
DisplaySample Renderer::displaySample() const {
    DXGI_FRAME_STATISTICS stats{};
    const bool valid=impl->swap->GetFrameStatistics(&stats)==S_OK&&stats.SyncQPCTime.QuadPart!=0;
    DXGI_QUERY_VIDEO_MEMORY_INFO memory{};
    if(impl->videoMemoryAdapter)
        impl->videoMemoryAdapter->QueryVideoMemoryInfo(0,DXGI_MEMORY_SEGMENT_GROUP_LOCAL,&memory);
    return {stats.PresentCount,stats.PresentRefreshCount,stats.SyncRefreshCount,
        stats.SyncQPCTime.QuadPart,memory.CurrentUsage,valid};
}
double Renderer::presentMilliseconds() const { return impl->presentMs; }
RenderStats Renderer::stats() const { return impl->counters; }
void Renderer::measureGpu(){impl->measureGpu();}
std::span<const double> Renderer::gpuMilliseconds() const{return impl->gpuTimes;}
std::span<const GpuPhases> Renderer::gpuPhases() const{return impl->phaseTimes;}
const wchar_t* Renderer::adapter() const{return impl->adapterDetails.Description;}
} // namespace cg
