// OmegaBot: пульт Windows. C++17.
// Для запуска v7 соберите OmegaBot.exe из этого файла (команда ниже).
// Сборка (MinGW-w64):
// g++ -std=c++17 -Os -s -static -mwindows -Wall -Wextra -finput-charset=UTF-8 pc_5.cpp -o OmegaBot.exe -lws2_32 -lgdiplus -lshlwapi -lshell32 -lgdi32 -luser32

// ============================================================================
// Подключения, типы и объявления функций
// ============================================================================

// Пульт OmegaBot. C++17, системные средства Windows. Команда сборки в начале файла.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#ifndef UNICODE
#define UNICODE
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <shlobj.h>
#include <shlwapi.h>
#include <gdiplus.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
using namespace std;

#include <vector>
#include <cctype>
#include <cwchar>

enum { CONNECT = 1, START, PHOTO, STOP, VIDEO };
constexpr UINT NETWORK = WM_APP + 1;
extern HWND window, ip, linkBtn, status, info, journal, startBtn, photoBtn, stopBtn, videoBtn, arrows[4];
extern RECT screen;
extern SOCKET sock;
extern bool wanted, online, requireRelease, startPending;
extern string input, session, mode, jpeg;
extern char sent;
extern int run, frame, frameRun;
extern long cursor;
extern ULONGLONG retry, lastReply, lastKey, lastFrame;
wstring wide(const string&); void logLine(wstring); void buttons(); void noVideo();
void disconnect(); void connectPi(); void sendPacket(char, const string& = {}); void receive();
void capture(); void videoPacket(char, const string&); void cancelVideo();
void tick(); void action(int); void paintVideo();
bool initializeConsole(HINSTANCE);
void consoleLoop();
void shutdownConsole();

// ============================================================================
// Точка входа
// ============================================================================

int WINAPI WinMain(HINSTANCE app, HINSTANCE, LPSTR, int) {
    if (!initializeConsole(app)) {
        shutdownConsole();
        return 1;
    }
    consoleLoop();
    shutdownConsole();
    return 0;
}

// ============================================================================
// Состояние приложения
// ============================================================================

HWND window, ip, linkBtn, status, info, journal, startBtn, photoBtn, stopBtn, videoBtn, arrows[4];
RECT screen{16, 94, 624, 550};
SOCKET sock = INVALID_SOCKET;
bool wanted = false, online = false;
string input, session, mode, jpeg;
char sent = '0';
bool requireRelease = true, startPending = false;
ULONGLONG startRequestedAt = 0;
int run = 0, frame = 0, frameRun = 0;
long cursor = 0;
ULONGLONG retry = 0, lastReply = 0, lastKey = 0, lastFrame = 0;

// ============================================================================
// Интерфейс и отображение камеры
// ============================================================================

wstring wide(const string &s) {
    wstring w(s.size(), 0);
    w.resize(MultiByteToWideChar(CP_UTF8, 0, s.data(), int(s.size()), w.data(), int(w.size())));
    return w;
}

void logLine(wstring line) {
    if (GetWindowTextLength(journal) > 160000) SetWindowText(journal, L"");
    SendMessage(journal, EM_SETSEL, -1, -1);
    SendMessage(journal, EM_REPLACESEL, FALSE, (LPARAM)(line + L"\r\n").c_str());
    SendMessage(journal, EM_SCROLLCARET, 0, 0);
}

void buttons() {
    bool active = mode == "MANUAL" || mode == "RETURN" || mode == "SCAN";
    EnableWindow(startBtn, online && !mode.empty() && !active);
    EnableWindow(photoBtn, online && active && frame && frameRun == run);
    EnableWindow(stopBtn, online);
    EnableWindow(videoBtn, online && !mode.empty() && mode != "RETURN" && mode != "SCAN" && mode != "FAULT" && frame && frameRun == run);
    for (auto h : arrows) EnableWindow(h, online && mode == "MANUAL");
}

void noVideo() {
    frame = 0;
    jpeg.clear();
    InvalidateRect(window, &screen, FALSE);
}

// JPEG декодирует сама Windows. Масштабируем с сохранением пропорций.
void paintVideo() {
    PAINTSTRUCT ps;
    HDC dc = BeginPaint(window, &ps);
    FillRect(dc, &screen, (HBRUSH)GetStockObject(BLACK_BRUSH));
    IStream *stream = jpeg.empty() ? nullptr : SHCreateMemStream((BYTE*)jpeg.data(), UINT(jpeg.size()));
    if (stream) {
        Gdiplus::Graphics g(dc);
        Gdiplus::Image img(stream);
        if (img.GetWidth() && img.GetHeight()) {
            double k = min(608.0/img.GetWidth(), 456.0/img.GetHeight());
            int w = int(img.GetWidth()*k), h = int(img.GetHeight()*k);
            g.DrawImage(&img, 16+(608-w)/2, 94+(456-h)/2, w, h);
        }
    } else {
        SetBkMode(dc, TRANSPARENT);
        SetTextColor(dc, RGB(240,240,240));
        DrawText(dc, L"Нет видео", -1, &screen, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }
    if (stream) stream->Release();
    EndPaint(window, &ps);
}

// ============================================================================
// Сохранение фото и видео
// ============================================================================

void capture() {
    if (!frame || frameRun != run || GetTickCount64() - lastFrame >= 1500) return;
    wchar_t root[MAX_PATH];
    if (SHGetFolderPath(nullptr, CSIDL_MYPICTURES | CSIDL_FLAG_CREATE, nullptr, 0, root) == S_OK) {
        wstring dir = wstring(root) + L"\\OmegaBot\\" + wide(session) + L"\\run-" + to_wstring(run);
        SHCreateDirectoryEx(nullptr, dir.c_str(), nullptr);
        wstring path = dir + L"\\mark-" + to_wstring(frame) + L".jpg";
        FILE *f = _wfopen(path.c_str(), L"wb");
        if (f) {
            size_t n = fwrite(jpeg.data(), 1, jpeg.size(), f);
            if (!fclose(f) && n == jpeg.size()) logLine(L"ПК  " + path);
            else { DeleteFile(path.c_str()); logLine(L"Ошибка записи снимка на ПК"); }
        } else logLine(L"Не удалось сохранить снимок на ПК");
    } else logLine(L"Нет доступа к папке изображений");
    sendPacket('P', to_string(frame));
}


namespace {
    FILE* output = nullptr;
    wstring tempPath, finalPath;
    string videoName;
    long long expected=0, received=0;
    bool writeOk=false;
}
void cancelVideo() {
    if(output) { fclose(output); output=nullptr; }
    if(!tempPath.empty()) DeleteFile(tempPath.c_str());
    tempPath.clear(); finalPath.clear(); videoName.clear(); expected=received=0; writeOk=false;
}
void videoPacket(char type, const string& data) {
    if(type=='B') {
        cancelVideo();
        int runId=0; char name[64]={}; long long size=0;
        if(sscanf(data.c_str(), "%d %63s %lld", &runId, name, &size)!=3 || runId<=0 || size<=0 || size>100LL*1024*1024) return;
        videoName=name;
        if(videoName.size()<10 || videoName.compare(0,5,"scan-") || videoName.substr(videoName.size()-4)!=".avi" ||
            videoName.substr(5,videoName.size()-9).find_first_not_of("0123456789")!=string::npos) { videoName.clear(); return; }
        expected=size;
        wchar_t root[MAX_PATH];
        if(SHGetFolderPath(nullptr,CSIDL_MYPICTURES | CSIDL_FLAG_CREATE,nullptr,0,root)==S_OK) {
            wstring dir=wstring(root)+L"\\OmegaBot\\"+wide(session)+L"\\run-"+to_wstring(runId);
            SHCreateDirectoryEx(nullptr,dir.c_str(),nullptr);
            finalPath=dir+L"\\"+wide(videoName); tempPath=finalPath+L".part";
            output=_wfopen(tempPath.c_str(),L"wb"); writeOk=output!=nullptr;
        }
    } else if(type=='D' && !videoName.empty()) {
        received+=data.size();
        if(received>expected || !output || fwrite(data.data(),1,data.size(),output)!=data.size()) writeOk=false;
    } else if(type=='E' && !videoName.empty()) {
        if(output) { if(fclose(output)) writeOk=false; output=nullptr; }
        bool saved=writeOk && received==expected && data==videoName && MoveFileEx(tempPath.c_str(),finalPath.c_str(),MOVEFILE_REPLACE_EXISTING);
        string name=videoName;
        if(saved) logLine(L"Видео сохранено на ПК: "+finalPath);
        else logLine(L"Не удалось сохранить копию видео на ПК. Оригинал на Raspberry Pi.");
        cancelVideo(); sendPacket(saved?'U':'N',name);
    }
}

// ============================================================================
// Сетевой обмен
// ============================================================================

void disconnect() {
    if (sock != INVALID_SOCKET) closesocket(sock);
    sock = INVALID_SOCKET;
    input.clear();
    online = false;
    sent = '0';
    requireRelease = true; startPending = false; cancelVideo();
    mode.clear();
    noVideo();
    retry = GetTickCount64() + 1000;
    SetWindowText(status, wanted ? L"Ожидание сети…" : L"Нет связи");
    SetWindowText(info, L"Режим —                       Расстояние —                       Снимков на борту —");
    buttons();
}

void connectPi() {
    char text[64];
    GetWindowTextA(ip, text, sizeof text);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(5004);
    if (inet_pton(AF_INET, text, &addr.sin_addr) != 1) {
        wanted = false;
        EnableWindow(ip, TRUE);
        SetWindowText(linkBtn, L"Подключиться");
        SetWindowText(status, L"Проверь IP-адрес");
        return;
    }
    lastReply = GetTickCount64();
    SetWindowText(status, L"Подключение…");
    sock = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, (char*)&one, sizeof one);
    if (WSAAsyncSelect(sock, window, NETWORK, FD_READ | FD_CLOSE | FD_CONNECT) ||
        (connect(sock, (sockaddr*)&addr, sizeof addr) && WSAGetLastError() != WSAEWOULDBLOCK))
        disconnect();
}

void sendPacket(char type, const string &data) {
    if (!online) return;
    u_long size = htonl(u_long(data.size()));
    string bytes = string(1, type) + string((char*)&size, 4) + data;
    if (send(sock, bytes.data(), int(bytes.size()), 0) != int(bytes.size())) disconnect();
}

// H — сеанс, T — состояние, J — кадр, L — журнал, A — снимок записан.
void packet(char type, const string &p) {
    if (type == 'H') {
        if (online || p.size() != 24 || p.find_first_not_of("0123456789abcdef-") != string::npos) {
            disconnect(); return;
        }
        if (p != session) { session = p; cursor = 0; SetWindowText(journal, L""); }
        online = true;
        if (GetForegroundWindow() == window) SetFocus(window);
        sendPacket('R', to_string(cursor));
        sendPacket('K', "0");
    } else if (!online) return;
    else if (type == 'T') {
        char name[16];
        int mm, count, video, blocked;
        if (sscanf(p.c_str(), "%15[^|]|%d|%d|%d|%d|%d", name, &mm, &run, &count, &video, &blocked) != 6) return;
        lastReply = GetTickCount64();
        SetWindowText(status, L"На связи");
        if (mode != name) {
            if (mode == "SCAN" || string(name) == "SCAN" || string(name) == "RETURN" || string(name) == "FAULT") requireRelease = true;
            startPending = false;
        }
        mode = name;
        wstring label = L"Ошибка на борту";
        if (mode == "READY") label = L"Готов к старту";
        if (mode == "MANUAL") label = L"Ручное управление";
        if (mode == "SCAN") label = L"Видеообзор: запись на борту";
        if (mode == "RETURN") label = L"Возврат к старту";
        if (mode == "HOME") label = L"Обратный маршрут выполнен";
        if (mode == "STOPPED") label = L"Заезд остановлен";
        if (blocked) label += L" · препятствие";
        wstring dist = mm == -1 ? L"нет эха" : L"нет данных";
        if (mm >= 0) dist = to_wstring(mm/10) + L"," + to_wstring(mm%10) + L" см";
        SetWindowText(info, (label + L"          Дальномер  " + dist + L"          Снимков на борту  " + to_wstring(count)).c_str());
        if (!video && frame) noVideo();
    } else if (type == 'J') {
        auto end = p.find('\n');
        if (end > 40 || sscanf(p.c_str(), "%d %d", &frame, &frameRun) != 2) return;
        jpeg = p.substr(end + 1);
        lastFrame = GetTickCount64();
        InvalidateRect(window, &screen, FALSE);
    } else if (type == 'L') {
        auto end = p.find('\n');
        if (end == string::npos) return;
        string lines = p.substr(end + 1);
        cursor += long(lines.size());
        if (cursor != atol(p.c_str())) { cursor = 0; disconnect(); return; }
        for (size_t i = 0; (i = lines.find('\n', i)) != string::npos; i += 2) lines.replace(i, 1, "\r\n");
        if (lines.size() >= 2) logLine(wide(lines.substr(0, lines.size() - 2)));
    } else if (type == 'B' || type == 'D' || type == 'E') videoPacket(type, p);
    else if (type == 'A') logLine(L"Снимок сохранён на Raspberry Pi");
    buttons();
}

void receive() {
    char buf[65536];
    int n = recv(sock, buf, sizeof buf, 0);
    if (n < 0 && WSAGetLastError() == WSAEWOULDBLOCK) return;
    if (n <= 0) { disconnect(); return; }
    input.append(buf, n);
    while (input.size() >= 5) {
        u_long size;
        memcpy(&size, input.data() + 1, 4);
        size = ntohl(size);
        if (size > 1024 * 1024) { disconnect(); return; }
        if (input.size() < 5 + size) break;
        char type = input[0];
        string data = input.substr(5, size);
        input.erase(0, size + 5);
        packet(type, data);
    }
}

// ============================================================================
// Управление роботом
// ============================================================================

// Проверка связи, повторное подключение и подтверждение удерживаемой кнопки.
void tick() {
    auto t = GetTickCount64();
    if (wanted && sock == INVALID_SOCKET && t >= retry) { connectPi(); return; }
    if (sock != INVALID_SOCKET && t - lastReply >= 2600) { disconnect(); return; }
    if (!online) return;
    if (frame && t - lastFrame >= 1500) { noVideo(); buttons(); }
    char d = '0';
    bool foreground = GetForegroundWindow() == window;
    char held = '0';
    if (foreground) {
        const int keys[] = {'W', 'A', 'S', 'D'};
        const int vk[] = {VK_UP, VK_LEFT, VK_DOWN, VK_RIGHT};
        for (int i = 0; i < 4; ++i)
            if ((GetAsyncKeyState(keys[i]) & 0x8000) || (GetAsyncKeyState(vk[i]) & 0x8000)) held = "FLBR"[i];
    }
    if (foreground && held == '0') requireRelease = false;
    if (startPending && t - startRequestedAt >= 1500) { startPending = false; requireRelease = true; }
    if (foreground && !requireRelease && held != '0' && !startPending &&
        (mode == "READY" || mode == "HOME" || mode == "STOPPED")) {
        startPending = true; startRequestedAt = GetTickCount64(); sendPacket('S');
    }
    if (mode == "MANUAL" && foreground && !requireRelease) {
        d = held;
        for (int i = 0; i < 4; ++i)
            if (SendMessage(arrows[i], BM_GETSTATE, 0, 0) & BST_PUSHED) d = "FLBR"[i];
    }
    if (d != sent || t - lastKey >= 100) {
        sent = d;
        lastKey = t;
        sendPacket('K', string(1, d));
    }
}

void action(int id) {
    if (id == CONNECT) {
        wanted = !wanted;
        disconnect();
        retry = 0;
        EnableWindow(ip, !wanted);
        SetWindowText(linkBtn, wanted ? L"Отключиться" : L"Подключиться");
    }
    if (id == START) { startPending = true; startRequestedAt = GetTickCount64(); sendPacket('S'); }
    if (id == STOP)  { requireRelease = true; sendPacket('X'); }
    if (id == VIDEO && IsWindowEnabled(videoBtn)) { requireRelease = true; sendPacket('K', "0"); sendPacket('V'); }
    if (id == PHOTO) capture();
}

// ============================================================================
// Инициализация и цикл сообщений
// ============================================================================

LRESULT CALLBACK events(HWND h, UINT m, WPARAM w, LPARAM l) {
    switch (m) {
    case WM_COMMAND: if (HIWORD(w) == BN_CLICKED) action(LOWORD(w)); return 0;
    case WM_TIMER: tick(); return 0;
    case WM_ACTIVATEAPP: if (!w) { requireRelease = true; if (online) sendPacket('K', "0"); } return 0;
    case WM_PAINT: paintVideo(); return 0;
    case WM_DESTROY: PostQuitMessage(0); return 0;
    case NETWORK:
        if (w != sock) return 0;
        if (WSAGETSELECTERROR(l) || WSAGETSELECTEVENT(l) == FD_CLOSE) disconnect();
        else if (WSAGETSELECTEVENT(l) == FD_READ) receive();
        return 0;
    }
    return DefWindowProc(h, m, w, l);
}

namespace {
    ULONG_PTR token=0;
    HFONT font=nullptr;
    bool winsock=false, gdiplus=false;
}
bool initializeConsole(HINSTANCE app) {
    WSADATA wsa;
    Gdiplus::GdiplusStartupInput init;
    if (WSAStartup(MAKEWORD(2,2), &wsa)) return false;
    winsock=true;
    if (Gdiplus::GdiplusStartup(&token, &init, nullptr)) return false;
    gdiplus=true;
    WNDCLASS wc{};
    wc.lpszClassName = L"OmegaBot";
    wc.lpfnWndProc = events;
    wc.hInstance = app;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE+1);
    RegisterClass(&wc);
    DWORD style = WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    RECT rect{0,0,960,648};
    AdjustWindowRect(&rect, style, FALSE);
    window = CreateWindow(wc.lpszClassName, L"OmegaBot v7  ·  Пульт управления", style,
        CW_USEDEFAULT, CW_USEDEFAULT, rect.right-rect.left, rect.bottom-rect.top, nullptr, nullptr, app, nullptr);
    if (!window) return false;
    font = CreateFont(-17,0,0,0,FW_NORMAL,0,0,0,DEFAULT_CHARSET,0,0,0,0,L"Segoe UI");
    auto add = [&](const wchar_t *cls, const wchar_t *text, int x, int y, int w, int h, int id=0, DWORD flags=0) {
        HWND item = CreateWindow(cls, text, WS_CHILD | WS_VISIBLE | flags, x,y,w,h,window,(HMENU)(INT_PTR)id,app,nullptr);
        SendMessage(item, WM_SETFONT, (WPARAM)font, TRUE);
        return item;
    };
    add(L"STATIC",L"IP робота",16,21,85,25);
    ip = add(L"EDIT",L"10.1.100.126",112,17,180,28,0,WS_BORDER | ES_AUTOHSCROLL);
    linkBtn = add(L"BUTTON",L"Подключиться",306,13,170,36,CONNECT);
    status = add(L"STATIC",L"",506,21,420,26);
    info = add(L"STATIC",L"",16,61,925,26);
    add(L"STATIC",L"Бортовой журнал",640,94,300,26);
    journal = add(L"EDIT",L"",640,123,304,314,0,WS_VSCROLL | WS_BORDER | ES_MULTILINE | ES_READONLY | ES_AUTOVSCROLL);
    SendMessage(journal, EM_SETLIMITTEXT, 200000, 0);
    arrows[0] = add(L"BUTTON",L"↑",747,449,90,46);
    arrows[1] = add(L"BUTTON",L"←",640,504,90,46);
    arrows[2] = add(L"BUTTON",L"↓",747,504,90,46);
    arrows[3] = add(L"BUTTON",L"→",854,504,90,46);
    startBtn = add(L"BUTTON",L"Начать заезд",16,566,222,42,START);
    photoBtn = add(L"BUTTON",L"Снять метку",250,566,222,42,PHOTO);
    videoBtn = add(L"BUTTON",L"Видеообзор 360°",486,566,222,42,VIDEO);
    stopBtn = add(L"BUTTON",L"Стоп заезда",722,566,222,42,STOP);
    add(L"STATIC",L"W/A/S/D или стрелки — движение и автоматический старт. Пробел — стоп.",16,619,928,24);
    disconnect();
    ShowWindow(window, SW_SHOW);
    SetTimer(window, 1, 20, nullptr);
    return true;
}
void consoleLoop() {
    MSG msg;
    while (GetMessage(&msg, nullptr, 0, 0) > 0) {
        if (msg.message == WM_KEYDOWN || msg.message == WM_KEYUP) {
            bool down = msg.message == WM_KEYDOWN;
            int k = int(msg.wParam);
            if (down && k == VK_RETURN && !wanted) { action(CONNECT); continue; }
            if (online && k == VK_SPACE) { if (down && !(msg.lParam & (1<<30))) action(STOP); continue; }
            bool movement = k == 'W' || k == 'A' || k == 'S' || k == 'D' ||
                            k == VK_UP || k == VK_DOWN || k == VK_LEFT || k == VK_RIGHT;
            if (movement && online) continue;
        }
        TranslateMessage(&msg);
        DispatchMessage(&msg);
    }
}
void shutdownConsole() {
    cancelVideo();
    if (sock != INVALID_SOCKET) closesocket(sock);
    if(font) DeleteObject(font);
    if(gdiplus) Gdiplus::GdiplusShutdown(token);
    if(winsock) WSACleanup();
}
