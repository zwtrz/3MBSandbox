#pragma once
#include "gameplay.hpp"
#include <filesystem>
#include <map>
#include <optional>
#include <set>
namespace cg {
struct SavedBody { Entity entity; ChunkKey home; Motion motion; };
inline constexpr unsigned explorationLimit=65536;
inline constexpr unsigned brokenPaneLimit=65536;
inline constexpr unsigned runningTapLimit=4096;
struct SaveState {
    Vec3 feet{}; float yaw{},pitch{}; bool driving{};
    std::map<Id,SavedBody> bodies;
    Progress progress;
    std::set<ChunkKey> explored;
    std::set<Id> brokenPanes;
    WorldGeneration generation{WorldGeneration::Legacy};
    Id cargo{};
    std::set<Id> runningTaps;
};
bool writeSave(const std::filesystem::path&,unsigned seed,const SaveState&);
bool readSave(const std::filesystem::path&,unsigned seed,SaveState&);
std::optional<std::filesystem::path> readSaveSlot(const std::filesystem::path&,unsigned seed,
    std::optional<WorldGeneration>,SaveState&);
}
