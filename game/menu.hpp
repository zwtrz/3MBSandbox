#pragma once

#include "session.hpp"

namespace cg {
enum class HandlingProfile { Tuned, Balanced, Original };
struct Settings {
    bool vsync{true},extendedView{true};
    int volume{65},mouseSensitivity{100};
    HandlingProfile handling{HandlingProfile::Tuned};
};

Settings readSettings(const std::filesystem::path&);
bool writeSettings(const std::filesystem::path&,const Settings&);
std::filesystem::path worldSavePath(const std::filesystem::path& base,unsigned seed,WorldGeneration);
bool worldSaveExists(const std::filesystem::path&);

struct SaveSlot {
    unsigned seed;
    WorldGeneration generation;
    std::string description;
    std::filesystem::file_time_type modified;
};

class Menu {
public:
    enum class Action { None, NewGame, Resume, Save, Load, SettingsChanged, MainMenu, Quit };
    explicit Menu(const std::filesystem::path& base):base(base){}
    Action update(Input,bool inGame,Settings&);
    Overlay overlay(bool inGame,const Settings&) const;
    void reset();
    void status(std::string text){feedback=std::move(text);}
    const SaveSlot& slot() const{return slots.at(selected);}
private:
    enum class Page { Root, Slots, Options };
    std::vector<SaveSlot> scanSlots() const;
    std::string title(bool inGame) const;
    std::vector<std::string> rows(bool inGame,const Settings&) const;
    void open(Page);

    std::filesystem::path base;
    Page page{Page::Root};
    size_t selected{},rootSelection{};
    std::vector<SaveSlot> slots;
    std::string feedback;
};
}
