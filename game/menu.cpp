#include "menu.hpp"

#include <windows.h>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <set>

namespace cg {
namespace {
constexpr size_t perPage=6;
constexpr float rowTop=.315f,rowHeight=.063f;
constexpr WorldGeneration generations[]{WorldGeneration::Living,WorldGeneration::Neighborhood,WorldGeneration::Network,WorldGeneration::Regional,
    WorldGeneration::Ridge,WorldGeneration::Legacy};

const wchar_t* prefix(WorldGeneration generation){
    switch(generation){
    case WorldGeneration::Living:return L"world-living-";
    case WorldGeneration::Neighborhood:return L"world-neighborhood-";
    case WorldGeneration::Network:return L"world-network-";
    case WorldGeneration::Regional:return L"world-regional-";
    case WorldGeneration::Ridge:return L"world-ridge-";
    default:return L"world-";
    }
}

std::string dateLabel(std::filesystem::file_time_type modified){
    if(modified==std::filesystem::file_time_type::min())return "Date unavailable";
    const auto time=std::chrono::system_clock::to_time_t(std::chrono::clock_cast<std::chrono::system_clock>(modified));
    std::tm local{};
    char label[24]{};
    if(localtime_s(&local,&time)==0&&std::strftime(label,sizeof(label),"%Y-%m-%d %H:%M",&local))return label;
    return "Date unavailable";
}
}

Settings readSettings(const std::filesystem::path& file){
    std::ifstream in(file);
    std::string format;
    Settings settings;
    if(!(in>>format>>settings.vsync>>settings.extendedView>>settings.volume>>settings.mouseSensitivity)||
       settings.volume<0||settings.volume>100||settings.mouseSensitivity<25||settings.mouseSensitivity>250)return {};
    if(format=="CGOPTIONS1")return settings;
    unsigned handling{};
    if(format!="CGOPTIONS2"||!(in>>handling)||handling>unsigned(HandlingProfile::Original))return {};
    settings.handling=HandlingProfile(handling);
    return settings;
}

bool writeSettings(const std::filesystem::path& file,const Settings& settings){
    std::error_code error;
    std::filesystem::create_directories(file.parent_path(),error);
    if(error)return false;
    auto temporary=file;
    temporary+=L".tmp."+std::to_wstring(GetCurrentProcessId());
    std::ofstream out(temporary);
    out<<"CGOPTIONS2 "<<settings.vsync<<' '<<settings.extendedView<<' '
       <<settings.volume<<' '<<settings.mouseSensitivity<<' '<<unsigned(settings.handling)<<'\n';
    out.close();
    if(out&&MoveFileExW(temporary.c_str(),file.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH))return true;
    std::filesystem::remove(temporary,error);
    return false;
}

std::filesystem::path worldSavePath(const std::filesystem::path& base,unsigned seed,WorldGeneration generation){
    return base/(prefix(generation)+std::to_wstring(seed)+L".sav");
}

bool worldSaveExists(const std::filesystem::path& file){
    auto recovery=file;recovery+=L".auto";
    return std::filesystem::exists(file)||std::filesystem::exists(recovery);
}

std::vector<SaveSlot> Menu::scanSlots() const{
    std::vector<SaveSlot> result;
    std::set<std::pair<unsigned,WorldGeneration>> seen;
    std::error_code error;
    std::filesystem::directory_iterator entry(base,error),end;
    for(;entry!=end&&!error;entry.increment(error)){
        auto name=entry->path().filename().wstring();
        if(name.ends_with(L".auto"))name.resize(name.size()-5);
        if(!name.ends_with(L".sav"))continue;
        for(const auto generation:generations){
            const std::wstring_view start=prefix(generation);
            if(!name.starts_with(start)||name.size()<=start.size()+4)continue;
            const auto digits=name.substr(start.size(),name.size()-start.size()-4);
            if(digits.size()>10||digits.find_first_not_of(L"0123456789")!=std::wstring::npos)continue;
            const auto parsed=std::stoull(digits);
            if(parsed>UINT_MAX)break;
            const auto seed=static_cast<unsigned>(parsed);
            const auto path=worldSavePath(base,seed,generation);
            if(path.filename()!=name||!seen.emplace(seed,generation).second)break;
            SaveState state;
            const auto file=readSaveSlot(path,seed,generation,state);
            if(!file)break;
            std::error_code dateError;
            auto modified=std::filesystem::last_write_time(*file,dateError);
            if(dateError)modified=std::filesystem::file_time_type::min();
            const auto location=chunkAt(state.feet);
            std::string description="Seed "+std::to_string(seed)+"  |  v"+std::to_string(unsigned(generation))+
                "  |  Area "+std::to_string(location.x)+", "+std::to_string(location.z)+"  |  "+dateLabel(modified);
            result.push_back({seed,generation,std::move(description),modified});
            break;
        }
    }
    std::sort(result.begin(),result.end(),[](const SaveSlot& a,const SaveSlot& b){
        if(a.modified!=b.modified)return a.modified>b.modified;
        if(a.seed!=b.seed)return a.seed<b.seed;
        return a.generation>b.generation;
    });
    return result;
}

void Menu::reset(){rootSelection=0;open(Page::Root);}

void Menu::open(Page next){
    if(page==Page::Root&&next!=Page::Root)rootSelection=selected;
    page=next;
    selected=page==Page::Root?rootSelection:0;
    feedback.clear();
    if(page==Page::Slots)slots=scanSlots();
}

std::string Menu::title(bool inGame) const{
    if(page==Page::Options)return "Options";
    if(page==Page::Slots)return inGame?"Load Game":"Resume Game";
    return inGame?"Paused":"Compressedgame";
}

std::vector<std::string> Menu::rows(bool inGame,const Settings& settings) const{
    constexpr const char* profiles[]{"Vehicle handling   Tuned","Vehicle handling   Balanced","Vehicle handling   Original"};
    if(page==Page::Options)return {settings.vsync?"VSync   On":"VSync   Off",
        settings.extendedView?"View distance   Extended":"View distance   Near",
        "Volume   "+std::to_string(settings.volume)+"%",
        "Mouse sensitivity   "+std::to_string(settings.mouseSensitivity)+"%",profiles[unsigned(settings.handling)],"Back"};
    if(page==Page::Slots){
        std::vector<std::string> labels;
        for(const auto& slot:slots)labels.push_back(slot.description);
        labels.push_back("Back");
        return labels;
    }
    if(inGame)return {"Resume","Save Game","Load Game","Options","Main Menu","Quit"};
    return {"New Game","Resume Game","Multiplayer   Coming Soon","Options","Quit"};
}

Menu::Action Menu::update(Input in,bool inGame,Settings& settings){
    if(in.back){
        if(page!=Page::Root){open(Page::Root);return Action::None;}
        return inGame?Action::Resume:Action::Quit;
    }
    const size_t count=page==Page::Slots?slots.size()+1:inGame||page==Page::Options?6:5;
    if(in.mapPanZ>0&&selected>0)--selected;
    if(in.mapPanZ<0&&selected+1<count)++selected;
    const size_t first=(selected/perPage)*perPage,last=std::min(first+perPage,count);
    const bool click=in.click&&in.pointerX>=.16f&&in.pointerX<=.84f&&in.pointerY>=rowTop&&
        in.pointerY<rowTop+rowHeight*float(last-first);
    if(click)selected=first+size_t((in.pointerY-rowTop)/rowHeight);
    const bool activate=in.confirm||click;
    if(page==Page::Options){
        if(selected==5){if(activate)open(Page::Root);return Action::None;}
        const int direction=in.mapPanX?in.mapPanX:int(activate);
        if(!direction)return Action::None;
        if(selected==0)settings.vsync=!settings.vsync;
        if(selected==1)settings.extendedView=!settings.extendedView;
        if(selected==2)settings.volume=std::clamp(settings.volume+5*direction,0,100);
        if(selected==3)settings.mouseSensitivity=std::clamp(settings.mouseSensitivity+5*direction,25,250);
        if(selected==4)settings.handling=HandlingProfile((int(settings.handling)+direction+3)%3);
        return Action::SettingsChanged;
    }
    if(!activate)return Action::None;
    if(page==Page::Slots){
        if(selected<slots.size())return Action::Load;
        open(Page::Root);return Action::None;
    }
    if(selected==0)return inGame?Action::Resume:Action::NewGame;
    if(selected==1&&inGame)return Action::Save;
    if((selected==1&&!inGame)||(selected==2&&inGame)){open(Page::Slots);return Action::None;}
    if(selected==3){open(Page::Options);return Action::None;}
    if(selected==4&&inGame)return Action::MainMenu;
    if(selected>=4)return Action::Quit;
    return Action::None;
}

Overlay Menu::overlay(bool inGame,const Settings& settings) const{
    Overlay menu;
    menu.panelX=.135f;menu.panelY=.15f;menu.panelW=.73f;menu.panelH=.70f;
    menu.lines.push_back({title(inGame),.17f,.22f,true});
    const auto labels=rows(inGame,settings);
    const size_t first=(selected/perPage)*perPage,last=std::min(first+perPage,labels.size());
    for(size_t i=first;i<last;++i){
        const float y=rowTop+rowHeight*float(i-first);
        if(i==selected)menu.rectangles.push_back({.155f,y,.69f,rowHeight*.87f,{.14f,.20f,.24f}});
        const bool enabled=inGame||page!=Page::Root||i!=2;
        menu.lines.push_back({std::string(i==selected?">  ":"    ")+labels[i],.17f,y+.012f,i==selected&&enabled});
    }
    if(!feedback.empty())menu.lines.push_back({feedback,.17f,.715f,true});
    else if(page==Page::Slots&&slots.empty())menu.lines.push_back({"No readable saves yet",.17f,.715f,false});
    else if(page==Page::Slots&&labels.size()>perPage)
        menu.lines.push_back({"Page "+std::to_string(first/perPage+1)+" / "+std::to_string((labels.size()+perPage-1)/perPage),.17f,.715f,false});
    const char* hint=page==Page::Options?"Up / Down  |  Left / Right to adjust  |  Esc to go back":
        "Up / Down  |  Enter or click to select  |  Esc";
    menu.lines.push_back({hint,.17f,.78f,false});
    return menu;
}
}
