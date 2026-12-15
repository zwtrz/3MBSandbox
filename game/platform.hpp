#pragma once
#include <windows.h>
#include "session.hpp"
#include <array>

namespace cg {
class Window {
public:
    Window(HINSTANCE, bool visible, int width, int height,bool borderless=false);
    ~Window();
    bool pump();
    Input sample();
    std::array<float,2> takeMouseLook();
    bool takeEscape();
    bool takeSeedChange();
    bool takeMusicPreview();
    bool takeAudioMute();
    int takeAudioVolume();
    void setPanel(bool open,bool map=false);
    void setCrouchKey(unsigned key){crouchKey=key;}
    void setMouseSensitivity(float value){mouseSensitivity=value;}
    HWND handle() const { return hwnd; }
private:
    HWND hwnd{};
    bool captured{},closed{};
    bool panel{},mapPanel{},resumeCapture{},clicked{};
    float pointerX{},pointerY{};
    float mapDragX{},mapDragY{},mapWheel{},wheelX{},wheelY{};
    int panelDownX{},panelDownY{};
    bool panelPointerDown{},panelDrag{};
    unsigned crouchKey{VK_CONTROL};
    float mouseSensitivity{1.f};
    std::array<bool,256> keys{},edges{};
    float dx{},dy{};
    void capture(bool);
    LRESULT dispatch(UINT,WPARAM,LPARAM);
    static LRESULT CALLBACK procedure(HWND,UINT,WPARAM,LPARAM);
};
}
