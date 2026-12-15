#pragma once
#include "scene.hpp"
#include "viewmodel.hpp"
#include <filesystem>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>
namespace cg {
class Physics;
struct OverlayLine { std::string text; float x{}, y{}; bool accent{}; };
struct OverlayRect { float x{},y{},w{},h{}; Vec3 color; };
struct Overlay {
    std::vector<OverlayLine> lines;
    float panelX{}, panelY{}, panelW{}, panelH{};
    std::vector<OverlayRect> rectangles;
};
struct RenderStats {
    unsigned chunks{}, instances{}, probes{}, rays{}, uploads{};
    float terrainDepth{}, roofDepth{}, canopyDepth{};
    unsigned sceneDraws{},shadowDraws{},shadowInstances{},dynamicInstances{};
};
struct GpuPhases { double total{},shadow{},scene{}; };
struct DisplaySample {
    unsigned present{}, refresh{}, syncRefresh{};
    std::int64_t syncQpc{};
    std::uint64_t localVideoBytes{};
    bool valid{};
};
class Renderer {
public:
    explicit Renderer(void* hwnd); ~Renderer();
    Renderer(const Renderer&)=delete; Renderer& operator=(const Renderer&)=delete;
    void resize(unsigned width,unsigned height);
    void upload(const Chunk& chunk); // static/decor and ground only
    void unload(ChunkKey key);
    void invalidate(Vec3 position,float radius);
    void invalidateChunk(ChunkKey key);
    void updateLight(const Physics&, Vec3 eye);
    void draw(const Camera& camera,std::span<const Entity> dynamic,bool targeted,bool vsync,const Overlay& overlay={},
              std::span<const ViewModelPart> viewmodel={});
    void capture(const std::filesystem::path& bmp); // readback from the actual last rendered frame
    RenderStats stats() const;
    void measureGpu();
    std::span<const double> gpuMilliseconds() const;
    std::span<const GpuPhases> gpuPhases() const;
    DisplaySample displaySample() const;
    double presentMilliseconds() const;
    const wchar_t* adapter() const;
private:
    struct Impl; std::unique_ptr<Impl> impl;
};
}
