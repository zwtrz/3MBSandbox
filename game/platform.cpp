#include "platform.hpp"
#include <windowsx.h>
#include <stdexcept>
#include <utility>

namespace cg {
Window::Window(HINSTANCE instance,bool visible,int width,int height,bool borderless) {
    WNDCLASSW c{};
    c.hInstance=instance;
    c.lpfnWndProc=procedure;
    c.lpszClassName=L"CompressedgameWindow";
    c.hCursor=LoadCursorW(nullptr,IDC_ARROW);
    if(!RegisterClassW(&c))throw std::runtime_error("RegisterClass failed");
    RECT rect{0,0,width,height};
    const DWORD style=borderless?WS_POPUP:WS_OVERLAPPEDWINDOW;
    AdjustWindowRect(&rect,style,FALSE);
    const int location=borderless?0:CW_USEDEFAULT;
    hwnd=CreateWindowW(c.lpszClassName,L"Compressedgame",style,location,location,
                       rect.right-rect.left,rect.bottom-rect.top,nullptr,nullptr,instance,this);
    if(!hwnd)throw std::runtime_error("CreateWindow failed");
    RAWINPUTDEVICE mouse{1,2,0,hwnd};
    if(!RegisterRawInputDevices(&mouse,1,sizeof(mouse)))throw std::runtime_error("Raw mouse registration failed");
    if(visible)ShowWindow(hwnd,SW_SHOW);
}
Window::~Window(){capture(false);if(IsWindow(hwnd))DestroyWindow(hwnd);}
void Window::setPanel(bool open,bool map){
    if(panel==open&&mapPanel==map)return;
    mapPanel=map;
    keys.fill(false);edges.fill(false);clicked=false;
    if(GetCapture()==hwnd)ReleaseCapture();
    panelPointerDown=panelDrag=false;mapDragX=mapDragY=mapWheel=0.f;
    if(panel==open)return;
    panel=open;
    if(open){resumeCapture=captured;capture(false);}
    else if(resumeCapture&&GetForegroundWindow()==hwnd)capture(true);
}
void Window::capture(bool value){
    if(captured==value)return;
    captured=value;
    keys.fill(false);edges.fill(false);dx=dy=0;
    if(value){
        RECT r{};GetClientRect(hwnd,&r);
        MapWindowPoints(hwnd,nullptr,reinterpret_cast<POINT*>(&r),2);
        ClipCursor(&r);ShowCursor(FALSE);
    }else{ClipCursor(nullptr);ShowCursor(TRUE);}
}
LRESULT CALLBACK Window::procedure(HWND w,UINT msg,WPARAM a,LPARAM b){
    if(msg==WM_NCCREATE){
        auto* self=static_cast<Window*>(reinterpret_cast<CREATESTRUCTW*>(b)->lpCreateParams);
        self->hwnd=w;SetWindowLongPtrW(w,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(self));
    }
    auto* self=reinterpret_cast<Window*>(GetWindowLongPtrW(w,GWLP_USERDATA));
    return self?self->dispatch(msg,a,b):DefWindowProcW(w,msg,a,b);
}
LRESULT Window::dispatch(UINT msg,WPARAM a,LPARAM b){
    switch(msg){
    case WM_CLOSE:
        closed=true;capture(false);
        if(GetCapture()==hwnd)ReleaseCapture();
        panelPointerDown=panelDrag=false;mapDragX=mapDragY=mapWheel=0.f;return 0;
    case WM_KILLFOCUS:
        capture(false);resumeCapture=false;keys.fill(false);edges.fill(false);clicked=false;
        if(GetCapture()==hwnd)ReleaseCapture();
        panelPointerDown=panelDrag=false;mapDragX=mapDragY=mapWheel=0.f;return 0;
    case WM_CAPTURECHANGED:
        if(panelPointerDown&&reinterpret_cast<HWND>(b)!=hwnd){panelPointerDown=panelDrag=false;mapDragX=mapDragY=0.f;}
        break;
    case WM_CANCELMODE:
        if(GetCapture()==hwnd)ReleaseCapture();
        panelPointerDown=panelDrag=false;mapDragX=mapDragY=0.f;break;
    case WM_MOVE: case WM_SIZE:
        if(captured){
            RECT r{};
            GetClientRect(hwnd,&r);
            MapWindowPoints(hwnd,nullptr,reinterpret_cast<POINT*>(&r),2);
            ClipCursor(&r);
        }
        break;
    case WM_LBUTTONDOWN:
        if(GetForegroundWindow()==hwnd){
            if(panel){
                RECT rect{};GetClientRect(hwnd,&rect);
                if(rect.right>0&&rect.bottom>0){
                    pointerX=float(GET_X_LPARAM(b))/float(rect.right);
                    pointerY=float(GET_Y_LPARAM(b))/float(rect.bottom);
                    panelDownX=GET_X_LPARAM(b);panelDownY=GET_Y_LPARAM(b);
                    panelPointerDown=true;panelDrag=false;mapDragX=mapDragY=0.f;
                }
            }else if(captured)edges[VK_LBUTTON]=true;
            else capture(true);
        }
        return 0;
    case WM_MOUSEMOVE:
        if(panel){
            RECT rect{};GetClientRect(hwnd,&rect);
            if(rect.right>0&&rect.bottom>0){
                const int x=GET_X_LPARAM(b),y=GET_Y_LPARAM(b);
                pointerX=float(x)/float(rect.right);pointerY=float(y)/float(rect.bottom);
                if(panelPointerDown){
                    const int tx=x-panelDownX,ty=y-panelDownY;
                    if(!panelDrag&&std::hypot(float(tx),float(ty))>=4.f){
                        panelDrag=true;
                        if(mapPanel)SetCapture(hwnd);
                    }
                    if(panelDrag){mapDragX+=float(tx)/float(rect.right);mapDragY+=float(ty)/float(rect.bottom);panelDownX=x;panelDownY=y;}
                }
            }
        }
        return 0;
    case WM_LBUTTONUP:
        if(panel&&panelPointerDown){
            const bool wasDrag=panelDrag;
            panelPointerDown=panelDrag=false;
            if(GetCapture()==hwnd)ReleaseCapture();
            if(!wasDrag){
                RECT rect{};GetClientRect(hwnd,&rect);
                if(rect.right>0&&rect.bottom>0){
                    pointerX=float(GET_X_LPARAM(b))/float(rect.right);
                    pointerY=float(GET_Y_LPARAM(b))/float(rect.bottom);
                    clicked=true;
                }
            }
        }
        return 0;
    case WM_MOUSEWHEEL:
        if(mapPanel){
            POINT p{GET_X_LPARAM(b),GET_Y_LPARAM(b)};ScreenToClient(hwnd,&p);
            RECT rect{};GetClientRect(hwnd,&rect);
            if(rect.right>0&&rect.bottom>0){wheelX=float(p.x)/float(rect.right);wheelY=float(p.y)/float(rect.bottom);}
            mapWheel+=float(GET_WHEEL_DELTA_WPARAM(a))/float(WHEEL_DELTA);
        }
        return 0;
    case WM_RBUTTONDOWN: keys[VK_RBUTTON]=captured;return 0;
    case WM_RBUTTONUP: keys[VK_RBUTTON]=false;return 0;
    case WM_KEYUP: if(a<keys.size())keys[a]=false;return 0;
    case WM_KEYDOWN:
        if((captured||panel||a==VK_ESCAPE)&&a<keys.size()){
            if(!(b&(1LL<<30)))edges[a]=true;
            keys[a]=true;
        }
        return 0;
    case WM_INPUT:
        if(captured){
            RAWINPUT raw{};UINT size=sizeof(raw);
            if(GetRawInputData(reinterpret_cast<HRAWINPUT>(b),RID_INPUT,&raw,&size,sizeof(RAWINPUTHEADER))==sizeof(raw)
                &&raw.header.dwType==RIM_TYPEMOUSE&&!(raw.data.mouse.usFlags&MOUSE_MOVE_ABSOLUTE)){
                dx+=float(raw.data.mouse.lLastX);dy+=float(raw.data.mouse.lLastY);
            }
        }
        break;
    }
    return DefWindowProcW(hwnd,msg,a,b);
}
bool Window::pump(){
    MSG msg{};
    while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){TranslateMessage(&msg);DispatchMessageW(&msg);}
    return !closed;
}
Input Window::sample(){
    auto press=[this](unsigned k){return std::exchange(edges[k],false);};
    Input in{};
    if(panel){
        const bool enter=press(VK_RETURN), use=press('E');
        in.confirm=enter;in.use=use;in.back=press(VK_ESCAPE);
        in.inventory=press('I');in.map=press(VK_TAB);in.orders=press('J');in.click=std::exchange(clicked,false);
        in.pointerX=pointerX;in.pointerY=pointerY;
        in.mapPointerX=wheelX;in.mapPointerY=wheelY;
        in.mapDragX=std::exchange(mapDragX,0.f);in.mapDragY=std::exchange(mapDragY,0.f);
        in.mapWheel=std::exchange(mapWheel,0.f);
        in.mapPanX=int(press(VK_RIGHT))-int(press(VK_LEFT));
        in.mapPanZ=int(press(VK_UP))-int(press(VK_DOWN));
        const bool plus=press(VK_OEM_PLUS),add=press(VK_ADD);
        const bool minus=press(VK_OEM_MINUS),subtract=press(VK_SUBTRACT);
        in.mapZoom=int(plus||add)-int(minus||subtract);
        in.mapRecenter=press(VK_HOME);
        return in;
    }
    in.forward=float(keys['W'])-float(keys['S']);in.side=float(keys['D'])-float(keys['A']);
    in.lookX=.026f*(float(keys[VK_RIGHT])-float(keys[VK_LEFT]));
    in.lookY=.026f*(float(keys[VK_UP])-float(keys[VK_DOWN]));
    in.run=keys[VK_SHIFT];in.jump=keys[VK_SPACE];in.use=press('E');
    in.crouch=keys[crouchKey];
    in.handbrake=keys[VK_CONTROL];in.map=press(VK_TAB);in.orders=press('J');
    in.equip=press('Q');in.reload=press('R');in.fire=press(VK_LBUTTON);in.aim=keys[VK_RBUTTON];
    in.tool=press('G');in.changeView=press('V');
    in.inventory=press('I');in.honk=press('H');in.save=press(VK_F5);in.load=press(VK_F9);
    return in;
}
std::array<float,2> Window::takeMouseLook(){
    const float scale=.0022f*mouseSensitivity;
    return {std::exchange(dx,0.f)*scale,-std::exchange(dy,0.f)*scale};
}
bool Window::takeEscape(){return std::exchange(edges[VK_ESCAPE],false);}
bool Window::takeSeedChange(){return std::exchange(edges[VK_F2],false);}
bool Window::takeMusicPreview(){return captured&&std::exchange(edges['M'],false);}
bool Window::takeAudioMute(){return captured&&std::exchange(edges['U'],false);}
int Window::takeAudioVolume(){
    if(!captured)return 0;
    return int(std::exchange(edges[VK_OEM_6],false))-int(std::exchange(edges[VK_OEM_4],false));
}
}
