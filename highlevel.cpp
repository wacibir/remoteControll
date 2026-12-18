// OmegaBot: Raspberry Pi. C++17.
// Сборка: g++ -std=c++17 -O2 -Wall -Wextra robot_5.cpp -o robot

// ============================================================================
// Настройки
// ============================================================================

// Настройки движения. Время полного оборота калибруется на реальном роботе.
constexpr int PORT = 5004, PWM = 170, LIMIT_MM = 120, ADDRESS = 0x12;
constexpr int HOLD = 300, LOST = 900, WATCHDOG = 350;
constexpr int SCAN_FORWARD_MS = 1000;
constexpr int SCAN_TURN_MS = 2500; // начальная оценка, не измеренный угол
constexpr int VIDEO_FPS = 10;

// ============================================================================
// Типы, состояние и объявления функций
// ============================================================================

// Raspberry Pi OS. Сборка: g++ -std=c++17 -O2 robot.cpp -o robot
#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <string>
#include <vector>
#include <fcntl.h>
#include <unistd.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <linux/videodev2.h>
using namespace std;
using Millis = long long;
using Byte = unsigned char;


#include <memory>
#include <fstream>

extern int bus, peer, mm, run, photos;
extern volatile sig_atomic_t quit;
Millis nowMs();
Byte crc8(const Byte*, int);
int leftPwm(int); int rightPwm(int); bool motors(int); int distanceMm();
enum Mode { READY, MANUAL, RETURN, HOME, STOPPED, FAULT, SCAN };
extern const char *names[];
extern Mode mode;
struct Step { int direction; Millis ms; };
extern vector<Step> path;
extern int requested, driving;
extern Millis lastKey, lastFeed, lastTick, reverseAt;
extern bool blocked;
extern FILE *journal;
extern string session, folder, runDir;
void record(const string&); void fault(const string&); void account(Millis);
void drive(int, Millis); void moveRobot(Millis);
void packet(char, const string&); void receive(int, Millis); void publish(Millis, bool, string&);
void resetTransfer(); void queueVideo(const string&, const string&, int);
void scanStart(Millis); void scanFinish(const string&); void scanFrame(const string&, Millis);
int scanDirection(); void scanAccount(Millis); bool scanExpired(Millis);
void cameraFrameSeen(const string&, Millis);
bool initializeRobot(const char*);
void robotTick();
void shutdownRobot();

// ============================================================================
// Точка входа
// ============================================================================

int main(int argc, char **argv) {
    if (!initializeRobot(argc > 1 ? argv[1] : "/dev/video0")) {
        shutdownRobot();
        return 1;
    }
    while (!quit) robotTick();
    shutdownRobot();
    return 0;
}

// ============================================================================
// Камера
// ============================================================================

// USB-камера с MJPEG через драйвер Linux или поток JPEG на стандартном входе.
struct Camera {
    const char *path;
    explicit Camera(const char *device) : path(device) {}
    int fd = -1;
    struct Buffer { void *ptr; size_t size; };
    vector<Buffer> buffers;
    string input;
    Millis retry = 0;

    void closeVideo() {
        for (auto b : buffers) munmap(b.ptr, b.size);
        buffers.clear();
        if (fd > 0) close(fd);
        fd = -1;
    }
    bool openVideo() {
        if (!strcmp(path, "-")) {
            fd = STDIN_FILENO;
            return fcntl(fd, F_SETFL, O_NONBLOCK) == 0;
        }
        fd = open(path, O_RDWR | O_NONBLOCK);
        if (fd < 0) return false;
        v4l2_format f{};
        f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        f.fmt.pix.width = 640;
        f.fmt.pix.height = 480;
        f.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        if (ioctl(fd, VIDIOC_S_FMT, &f) || f.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) return false;
        v4l2_requestbuffers req{};
        req.count = 3;
        req.type = f.type;
        req.memory = V4L2_MEMORY_MMAP;
        if (ioctl(fd, VIDIOC_REQBUFS, &req) || !req.count) return false;
        for (unsigned i = 0; i < req.count; ++i) {
            v4l2_buffer b{};
            b.index = i;
            b.type = req.type;
            b.memory = req.memory;
            if (ioctl(fd, VIDIOC_QUERYBUF, &b)) return false;
            void *p = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            if (p == MAP_FAILED) return false;
            buffers.push_back({p, b.length});
            if (ioctl(fd, VIDIOC_QBUF, &b)) return false;
        }
        return !ioctl(fd, VIDIOC_STREAMON, &f.type);
    }
    string readFrame(Millis t, bool moving) {
        if (fd < 0) {
            if (t < retry || moving) return {};  // Открываем USB только на стоянке
            retry = t + 2000;
            if (!openVideo()) { closeVideo(); return {}; }
        }
        if (buffers.empty()) {
            char buf[65536];
            for (int i = 0; i < 8; ++i) {
                int n = read(fd, buf, sizeof buf);
                if (n <= 0) break;
                input.append(buf, n);
            }
            auto b = input.rfind("\xff\xd9"), a = input.rfind("\xff\xd8", b);
            if (a < b && b != string::npos) {
                string jpeg = input.substr(a, b + 2 - a);
                input.erase(0, b + 2);
                return jpeg;
            }
            if (input.size() > 1024 * 1024) input.clear();
            return {};
        }
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (ioctl(fd, VIDIOC_DQBUF, &b)) {
            if (errno != EAGAIN && errno != EINTR) closeVideo();
            return {};
        }
        string jpeg;
        if (b.index < buffers.size() && b.bytesused <= buffers[b.index].size && !(b.flags & V4L2_BUF_FLAG_ERROR))
            jpeg.assign((char*)buffers[b.index].ptr, b.bytesused);
        if (ioctl(fd, VIDIOC_QBUF, &b)) closeVideo();
        return jpeg;
    }
    ~Camera() { closeVideo(); }
};

// ============================================================================
// Запись AVI/MJPEG
// ============================================================================

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

// Контейнер AVI/MJPEG: JPEG-кадры сохраняются без повторного кодирования.
class AviWriter {
    struct Entry { uint32_t offset, size; };
    FILE* file = nullptr;
    std::vector<Entry> index;
    long riffSize=0, moviSize=0, moviBase=0, totalFrames=0, streamFrames=0;
    unsigned width=0, height=0;
    bool ok=true;
    void bytes(const void* p, size_t n) { if (std::fwrite(p,1,n,file)!=n) ok=false; }
    void tag(const char* s) { bytes(s,4); }
    void u32(uint32_t n) { unsigned char b[]={static_cast<unsigned char>(n),static_cast<unsigned char>(n>>8),static_cast<unsigned char>(n>>16),static_cast<unsigned char>(n>>24)}; bytes(b,4); }
    void u16(uint16_t n) { unsigned char b[]={static_cast<unsigned char>(n),static_cast<unsigned char>(n>>8)}; bytes(b,2); }
    long pos() { long n=std::ftell(file); if(n<0) ok=false; return n; }
    void patch(long at, uint32_t n) { long end=pos(); if(std::fseek(file,at,SEEK_SET)) {ok=false;return;} u32(n); if(std::fseek(file,end,SEEK_SET)) ok=false; }
    long list(const char* kind) { tag("LIST"); long n=pos(); u32(0); tag(kind); return n; }
    void endList(long n) { patch(n, uint32_t(pos()-n-4)); }
public:
    static bool dimensions(const std::string& jpeg, unsigned& w,unsigned& h) {
        if(jpeg.size()<4 || jpeg.compare(0,2,"\xff\xd8")) return false;
        auto b=[&](size_t i){return static_cast<unsigned char>(jpeg[i]);};
        for(size_t i=2;i+3<jpeg.size();) {
            if(b(i++)!=0xff) return false;
            while(i<jpeg.size() && b(i)==0xff) ++i;
            if(i>=jpeg.size()) break;
            unsigned marker=b(i++);
            if(marker==0xda || marker==0xd9) break;
            if(marker==0x01 || (marker>=0xd0 && marker<=0xd7)) continue;
            if(i+2>jpeg.size()) return false;
            unsigned len=(b(i)<<8)|b(i+1);
            if(len<2 || i+len>jpeg.size()) return false;
            if((marker>=0xc0 && marker<=0xc3) || (marker>=0xc5 && marker<=0xc7) || (marker>=0xc9 && marker<=0xcb) || (marker>=0xcd && marker<=0xcf)) {
                if(len<8) return false;
                h=(b(i+3)<<8)|b(i+4); w=(b(i+5)<<8)|b(i+6); return w && h;
            }
            i+=len;
        }
        return false;
    }
    bool open(const std::string& path, const std::string& jpeg, unsigned fps) {
        if(file || !fps || !dimensions(jpeg,width,height)) return false;
        file=std::fopen(path.c_str(),"wb"); if(!file) return false;
        ok=true; index.clear();
        tag("RIFF"); riffSize=pos(); u32(0); tag("AVI ");
        long hdrl=list("hdrl"); tag("avih"); u32(56);
        u32(1000000/fps); u32(0); u32(0); u32(0x10); totalFrames=pos(); u32(0); u32(0); u32(1); u32(1048576); u32(width); u32(height); for(int i=0;i<4;i++)u32(0);
        long strl=list("strl"); tag("strh"); u32(56); tag("vids"); tag("MJPG"); u32(0); u16(0); u16(0); u32(0); u32(1); u32(fps); u32(0); streamFrames=pos(); u32(0); u32(1048576); u32(0xffffffff); u32(0); u16(0); u16(0); u16(width); u16(height);
        tag("strf"); u32(40); u32(40); u32(width); u32(height); u16(1); u16(24); tag("MJPG"); u32(width*height*3); for(int i=0;i<4;i++)u32(0);
        endList(strl); endList(hdrl); moviSize=list("movi"); moviBase=moviSize+4;
        return ok;
    }
    bool add(const std::string& jpeg) {
        unsigned w,h; if(!file || !ok || !dimensions(jpeg,w,h) || w!=width || h!=height || jpeg.size()>1048576) return false;
        index.push_back({uint32_t(pos()-moviBase),uint32_t(jpeg.size())});
        tag("00dc"); u32(jpeg.size()); bytes(jpeg.data(),jpeg.size()); if(jpeg.size()%2) {char zero=0;bytes(&zero,1);} return ok;
    }
    bool finish() {
        if(!file) return false;
        endList(moviSize); tag("idx1"); u32(index.size()*16);
        for(auto e:index) {tag("00dc");u32(0x10);u32(e.offset);u32(e.size);}
        patch(totalFrames,index.size()); patch(streamFrames,index.size()); patch(riffSize,uint32_t(pos()-8));
        if(std::fclose(file)) ok=false;
        file=nullptr;
        return ok && !index.empty();
    }
    ~AviWriter(){if(file)std::fclose(file);}
};

// ============================================================================
// Обмен с Arduino
// ============================================================================

int bus = -1, peer = -1, mm = -2, run = 0, photos = 0;
volatile sig_atomic_t quit = 0;
Millis nowMs() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000LL + t.tv_nsec / 1000000;
}

// Arduino. Направления: 1 вперёд, -1 назад, 2 влево, -2 вправо, 0 стоп.
Byte crc8(const Byte *p, int n) {
    Byte crc = 0;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
    }
    return crc;
}

int leftPwm(int d)  { return d == 0 ? 0 : d > 0 ? PWM : -PWM; }
int rightPwm(int d) { return abs(d) == 2 ? -leftPwm(d) : leftPwm(d); }

bool motors(int d) {
    int l = leftPwm(d), r = rightPwm(d);
    Byte p[] = {131, 5, Byte(max(l,0)), Byte(max(-l,0)), Byte(max(r,0)), Byte(max(-r,0)), 0};
    p[6] = crc8(p + 2, 4);
    return write(bus, p, 7) == 7;
}

int distanceMm() {
    Byte reg = 233, data[3] = {};
    i2c_msg msg[] = {{ADDRESS, 0, 1, &reg}, {ADDRESS, I2C_M_RD, 3, data}};
    i2c_rdwr_ioctl_data req{msg, 2};
    if (ioctl(bus, I2C_RDWR, &req) != 2 || crc8(data, 2) != data[2]) return -2;
    int v = data[0] * 256 + data[1];
    if (v == 65535) return -1;                 // Нет эха
    return v >= 20 && v <= 4000 ? v : -2;      // -2 означает ошибку обмена
}

// ============================================================================
// Движение и возврат
// ============================================================================

const char *names[] = {"READY", "MANUAL", "RETURN", "HOME", "STOPPED", "FAULT", "SCAN"};
Mode mode = READY;
vector<Step> path;
int requested = 0, driving = 0;
Millis lastKey = 0, lastFeed = 0, lastTick = 0, reverseAt = 0;
bool blocked = false;
FILE *journal;
string session, folder, runDir;

void record(const string &event) {
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    char stamp[32];
    strftime(stamp, sizeof stamp, "%FT%T", gmtime(&ts.tv_sec));
    if (fprintf(journal, "%s.%03ldZ  %s\n", stamp, ts.tv_nsec / 1000000, event.c_str()) < 0 || fflush(journal)) {
        motors(0);
        perror("flight.log");
        exit(2);
    }
}

void fault(const string &why) {
    motors(0);
    if (mode == SCAN) scanFinish("авария");
    requested = driving = 0;
    blocked = false;
    if (mode != FAULT) record("FAULT " + why);
    mode = FAULT;
}

void account(Millis t) {
    Millis dt = t - lastTick;
    lastTick = t;
    if (!driving) return;
    if (t - lastFeed >= WATCHDOG) { fault("пропуск обновления моторов"); return; }
    if (mode == MANUAL || mode == SCAN) {
        if (path.empty() || path.back().direction != driving) path.push_back({driving, 0});
        path.back().ms += dt;
        if (mode == SCAN) scanAccount(dt);
    } else if (mode == RETURN && !path.empty()) {
        path.back().ms -= dt;
        if (path.back().ms <= 0) path.pop_back();
    }
}

void drive(int d, Millis t) {
    if (d == driving && t - lastFeed < 80) return;
    if (!motors(d)) { fault("нет ответа Arduino"); return; }
    lastFeed = t;
    if (d != driving)
        record("MOTOR L=" + to_string(leftPwm(d)) + " R=" + to_string(rightPwm(d)));
    driving = d;
}

void moveRobot(Millis t) {
    int d = 0;
    if (mode == MANUAL && t - lastKey < HOLD) d = requested;
    if (mode == RETURN && t >= reverseAt) {
        if (path.empty()) { mode = HOME; record("HOME обратный маршрут выполнен"); }
        else d = -path.back().direction;        // Последний участок проезжаем первым
    }
    if (mode == SCAN) {
        if (scanExpired(t)) { drive(0,t); if (mode == SCAN) { scanFinish("нет кадров"); mode = MANUAL; } return; }
        d = scanDirection();
        if (!d) { drive(0,t); if (mode == SCAN) { scanFinish("завершено"); mode = MANUAL; } return; }
        if (d == 1 && mm >= 0 && mm < LIMIT_MM) {
            drive(0,t); if (mode == SCAN) { scanFinish("препятствие"); mode = MANUAL; } return;
        }
    }
    bool obstacle = d == 1 && mm >= 0 && mm < LIMIT_MM;
    if (blocked != obstacle) record(obstacle ? "RANGE препятствие" : "RANGE конец паузы");
    blocked = obstacle;
    drive(blocked ? 0 : d, t);
}

// ============================================================================
// Сетевой обмен
// ============================================================================

// TCP совместим с прежним пультом. Тип, длина в четырёх байтах, данные.
struct Frame { int id; Millis time; string jpeg; };
deque<Frame> frames;
int frameId = 0;
bool synced = false;
string in, out;
long cursor = 0;
Millis lastStatus = 0;
struct VideoJob { string path, name; int run; };
deque<VideoJob> videos;
ifstream transfer;
bool transferStarted = false, transferAwaiting = false;
void resetTransfer() { transfer.close(); transfer.clear(); transferStarted = transferAwaiting = false; }
void queueVideo(const string& file, const string& name, int runId) { videos.push_back({file,name,runId}); }
void transferVideo() {
    if (videos.empty() || transferAwaiting) return;
    auto &v = videos.front();
    if (!transferStarted) {
        transfer.open(v.path, ios::binary);
        if (!transfer) { record("VIDEO ошибка чтения " + v.name); videos.pop_front(); resetTransfer(); return; }
        transfer.seekg(0, ios::end); auto length=transfer.tellg(); transfer.seekg(0);
        if (length <= 0) { videos.pop_front(); resetTransfer(); return; }
        packet('B', to_string(v.run) + " " + v.name + " " + to_string(static_cast<long long>(length)));
        transferStarted = true;
    } else {
        char bytes[32768]; transfer.read(bytes, sizeof bytes);
        auto count = transfer.gcount();
        if (count) packet('D', string(bytes, size_t(count)));
        if (transfer.eof()) { packet('E', v.name); transfer.close(); transferAwaiting = true; }
        else if (!transfer) { packet('E', "error"); record("VIDEO ошибка передачи " + v.name); videos.pop_front(); resetTransfer(); }
    }
}

void packet(char type, const string &data) {
    uint32_t size = htonl(data.size());
    out += type;
    out.append((char*)&size, 4);
    out += data;
}

void lostLink(Millis t) {
    close(peer);
    peer = -1;
    synced = false;
    resetTransfer();
    if (mode == MANUAL || mode == SCAN) {
        requested = 0;
        drive(0, t);
        if (mode == SCAN) scanFinish("потеря связи");
        if (mode != FAULT) {
            mode = RETURN;
            reverseAt = t + 150;
            record("RETURN потеря связи, возврат к старту");
        }
    }
    record("LINK пульт отключён");
}

void photo(int id, Millis t) {
    if (mode != MANUAL && mode != RETURN && mode != SCAN) return;
    for (auto &f : frames) if (f.id == id && t - f.time <= 3000) {
        string name = "mark-" + to_string(id) + ".jpg";
        string file = runDir + "/" + name;
        if (access(file.c_str(), F_OK) != 0) {
            FILE *s = fopen(file.c_str(), "wb");
            if (!s) { record("PHOTO нет доступа к файлу"); return; }
            size_t n = fwrite(f.jpeg.data(), 1, f.jpeg.size(), s);
            if (fclose(s) || n != f.jpeg.size()) {
                remove(file.c_str());
                record("PHOTO ошибка записи");
                return;
            }
            ++photos;
            record("PHOTO run-" + to_string(run) + "/" + name);
        }
        packet('A', to_string(run) + " " + to_string(id));
        return;
    }
    record("PHOTO кадр устарел");
}

void command(char type, const string &data, Millis t) {
    if (!synced) {
        if (type != 'R') return;
        cursor = strtol(data.c_str(), nullptr, 10);
        if (cursor < 0 || cursor > ftell(journal)) cursor = 0;
        synced = true;
        lastStatus = t - 150;
    } else if ((type == 'U' || type == 'N') && transferAwaiting && !videos.empty() && data == videos.front().name) {
        if (type == 'N') record("VIDEO ПК не сохранил копию " + data);
        videos.pop_front(); resetTransfer();
    } else if (type == 'K' && data.size() == 1) {
        const int directions[] = {0, 1, -1, 2, -2};
        auto i = string("0FBLR").find(data[0]);
        if (i == string::npos) return;
        lastKey = t;
        if (mode == MANUAL) requested = directions[i];
    } else if (type == 'S' && mode != MANUAL && mode != RETURN && mode != SCAN) {
        if (!motors(0) || (mm = distanceMm()) == -2) { fault("проверь Arduino"); return; }
        runDir = folder + "/run-" + to_string(run + 1);
        if (mkdir(runDir.c_str(), 0755)) { fault("не создана папка снимков"); return; }
        ++run;
        path.clear();
        frames.clear();
        requested = photos = 0;
        mode = MANUAL;
        record("START заезд " + to_string(run));
    } else if (type == 'V' && mode == MANUAL) {
        scanStart(t);
    } else if (type == 'X') {
        requested = 0;
        drive(0, t);
        if (mode == SCAN) scanFinish("остановка оператором");
        if (mode != FAULT) mode = STOPPED;
        record("STOP остановка оператором");
    } else if (type == 'P') photo(strtol(data.c_str(), nullptr, 10), t);
}

void receive(int server, Millis t) {
    int fd = accept4(server, nullptr, nullptr, SOCK_NONBLOCK);
    if (fd >= 0 && peer >= 0) close(fd);
    else if (fd >= 0) {
        peer = fd;
        int one = 1, size = 65536;
        setsockopt(peer, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        setsockopt(peer, SOL_SOCKET, SO_SNDBUF, &size, sizeof size);
        in.clear();
        out.clear();
        lastKey = t;
        packet('H', session);
        record("LINK пульт подключён");
    }
    if (peer < 0) return;
    if (t - lastKey >= LOST) { lostLink(t); return; }
    char buf[1024];
    int n = recv(peer, buf, sizeof buf, 0);
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) return;
    if (n <= 0) { lostLink(t); return; }
    in.append(buf, n);
    while (in.size() >= 5) {
        uint32_t size;
        memcpy(&size, in.data() + 1, 4);
        size = ntohl(size);
        if (size > 64 || out.size() > 1100000) { lostLink(t); return; }
        if (in.size() < 5 + size) break;
        command(in[0], in.substr(5, size), t);
        in.erase(0, 5 + size);
    }
}

void publish(Millis t, bool video, string &jpeg) {
    if (peer < 0) return;
    if (synced && out.empty()) {
        if (t - lastStatus >= 150) {
            lastStatus = t;
            packet('T', string(names[mode]) + "|" + to_string(mm) + "|" + to_string(run) +
                   "|" + to_string(photos) + "|" + to_string(video) + "|" + to_string(blocked));
        }
        if (cursor < ftell(journal)) {
            char buf[8192];
            int n = pread(fileno(journal), buf, sizeof buf, cursor);
            while (n > 0 && buf[n-1] != '\n') --n;
            if (n > 0) {
                cursor += n;
                packet('L', to_string(cursor) + "\n" + string(buf, n));
            }
        }
        if (!jpeg.empty()) {
            packet('J', to_string(++frameId) + " " + to_string(run) + "\n" + jpeg);
            frames.push_back({frameId, t, std::move(jpeg)});
            if (frames.size() > 32) frames.pop_front();
        }
        transferVideo();
    }
    if (out.empty()) return;
    int n = send(peer, out.data(), out.size(), MSG_NOSIGNAL);
    if (n > 0) out.erase(0, n);
    else if (errno != EAGAIN && errno != EINTR) lostLink(t);
}

// ============================================================================
// Видеообзор
// ============================================================================

namespace {
    AviWriter writer;
    string latest, filename, temporary;
    Millis latestAt=-10000, forwardLeft=0, turnLeft=0;
    bool active=false, failed=false;
    unsigned number=0;
}
void cameraFrameSeen(const string& jpeg, Millis t) { latest=jpeg; latestAt=t; }
void scanStart(Millis t) {
    if (latest.empty() || t-latestAt>500) { record("VIDEO запуск отменён: нет свежего кадра"); return; }
    requested=0; drive(0,t); if(mode==FAULT) return;
    filename="scan-"+to_string(++number)+".avi";
    temporary=runDir+"/"+filename+".part";
    if(!writer.open(temporary,latest,VIDEO_FPS) || !writer.add(latest)) {
        writer.finish(); remove(temporary.c_str()); record("VIDEO не удалось начать запись"); return;
    }
    forwardLeft=SCAN_FORWARD_MS; turnLeft=SCAN_TURN_MS;
    active=true; failed=false; mode=SCAN;
    record("VIDEO START "+filename);
}
void scanFrame(const string& jpeg, Millis) { if(active && !failed && !writer.add(jpeg)) failed=true; }
void scanAccount(Millis dt) {
    if(driving==1) forwardLeft=max(0LL,forwardLeft-dt);
    if(driving==2) turnLeft=max(0LL,turnLeft-dt);
}
int scanDirection() { return forwardLeft>0 ? 1 : turnLeft>0 ? 2 : 0; }
bool scanExpired(Millis t) { return failed || t-latestAt>1500; }
void scanFinish(const string& reason) {
    if(!active) return;
    active=false; requested=0;
    string final=runDir+"/"+filename;
    if(writer.finish() && !rename(temporary.c_str(),final.c_str())) {
        record("VIDEO "+reason+"; сохранено run-"+to_string(run)+"/"+filename);
        queueVideo(final,filename,run);
    } else { remove(temporary.c_str()); record("VIDEO ошибка сохранения "+filename); }
}

// ============================================================================
// Инициализация и рабочий цикл
// ============================================================================

namespace {
int server=-1;
unique_ptr<Camera> camera;
bool video=false;
Millis sampled=0, measured=0, lastFrame=-2000;
}
bool initializeRobot(const char* device) {
    signal(SIGINT, [](int){ quit = 1; });
    signal(SIGTERM, [](int){ quit = 1; });
    server = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
    int one = 1;
    if (server < 0) { perror("socket"); return false; }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(PORT);
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (bind(server, (sockaddr*)&addr, sizeof addr) || listen(server, 2)) { perror("TCP 5004"); return false; }
    bus = open("/dev/i2c-1", O_RDWR);
    if (bus < 0 || ioctl(bus, I2C_SLAVE, ADDRESS) || !motors(0) || (mm = distanceMm()) == -2) {
        fprintf(stderr, "Проверь /dev/i2c-1, Arduino и адрес 0x12\n");
        return false;
    }
    time_t start = time(nullptr);
    char stamp[32], suffix[16];
    strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", gmtime(&start));
    snprintf(suffix, sizeof suffix, "-%08x", unsigned(nowMs() ^ getpid()));
    session = string(stamp) + suffix;
    folder = "blackbox/" + session;
    mkdir("blackbox", 0755);
    if (mkdir(folder.c_str(), 0755) || !(journal = fopen((folder + "/flight.log").c_str(), "w+"))) {
        perror("blackbox"); return false;
    }
    printf("TCP %d | %s/flight.log\n", PORT, folder.c_str());
    fflush(stdout);
    record("BOOT " + session);
    camera=make_unique<Camera>(device);
    lastTick=nowMs();
    return true;
}
void robotTick() {
    Millis t = nowMs();
    account(t);
    receive(server, t);
    if (t - measured >= 100) {
        measured = t;
        mm = distanceMm();
        if (mm == -2 && mode != FAULT) fault("ошибка I2C");
    }
    moveRobot(t);
    if (t - sampled >= 1000) {
        sampled = t;
        record(string("DATA ") + names[mode] + " mm=" + to_string(mm) +
               " L=" + to_string(leftPwm(driving)) + " R=" + to_string(rightPwm(driving)));
    }
    string jpeg = camera->readFrame(t, driving != 0);
    if (t - lastFrame < 90 || jpeg.size() > 1048500 || jpeg.compare(0, 2, "\xff\xd8")) jpeg.clear();
    if (!jpeg.empty()) { lastFrame = t; cameraFrameSeen(jpeg,t); scanFrame(jpeg,t); }
    bool online = t - lastFrame < 1500;
    if (online != video) record(online ? "CAMERA есть видео" : "CAMERA нет кадров");
    video = online;
    publish(t, video, jpeg);
    Millis wait = mode == RETURN && driving && !path.empty() ? min(10LL, path.back().ms) : 10;
    usleep(1000 * max(1LL, wait - (nowMs() - t)));
}
void shutdownRobot() {
    if(bus>=0) motors(0);
    if (mode == SCAN) scanFinish("выключение программы");
    if(journal) { record("SHUTDOWN остановка программы"); fclose(journal); journal=nullptr; }
    camera.reset();
    if(bus>=0) close(bus);
    if(server>=0) close(server);
    if(peer>=0) close(peer);
}
