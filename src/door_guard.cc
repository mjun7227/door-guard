// Door Guard: PIR 감지 -> LED + 부저 + 웹캠 녹화 + 서보 문잠금, DHT11 온습도, 웹 대시보드
//
// 핀 (BCM)
//   PIR  (HC-SR501, 기판 실장) : GPIO 26
//   LED                        : GPIO 17
//   부저 (액티브)              : GPIO 18
//   서보 (문잠금)              : GPIO 12  (물리 핀 32, 5V=핀 2/4, GND=핀 34)
//   DHT11                      : GPIO 4
//   카메라                     : USB 웹캠 /dev/video0 (ffmpeg 로 MJPEG 그대로 저장)
//
// 동작
//   - 움직임 감지 -> LED ON, 부저 3번 삐삐, 녹화 시작, 서보 잠금
//   - 감지가 끝나고 kHoldSec 초 동안 움직임이 없으면 녹화/LED 종료 (서보 잠금은 유지)
//   - 잠금 해제는 웹 대시보드의 "잠금 해제" 버튼으로만 (수동)
//   - 녹화는 clips/ 에 저장 (최근 kMaxClips 개만 유지)
//
// 로그 (logs/, 날짜별 파일, 대시보드에서 다운로드 가능)
//   events_YYYYMMDD.log   작동 로그: 시작/종료, PIR 상승/하강(유지 시간), 알람, 녹화 시작/종료(파일 크기),
//                         서보 잠금/해제(원인), 웹 명령(요청 IP), DHT 실패/복구, 카메라 오류
//   sensors_YYYYMMDD.csv  1초마다 센서/상태 스냅샷 (PIR, 온도, 습도, DHT 상태, 잠금, 알람, 녹화, 감지 수)
//   ffmpeg.log            ffmpeg 오류 출력
//
// 빌드 (Pi, mep/doorguard 에서):
//   g++ -std=c++17 -O2 -pthread -I../common door_guard.cc -o door_guard -llgpio
// 실행:
//   ./door_guard        (워밍업 필요 시: ./door_guard --warmup 30)  대시보드: http://<PI-IP>:8081/

#include <lgpio.h>

#include <arpa/inet.h>
#include <dirent.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/sendfile.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gpio.hpp"
#include "signal_stop.hpp"

namespace {

// ---------------- 설정 ----------------
constexpr int kPirPin = 26;
constexpr int kLedPin = 17;
constexpr int kBuzzerPin = 18;
constexpr int kServoPin = 12;
constexpr int kDhtPin = 4;

constexpr int kServoUnlockUs = 1000;   // 열림 위치 펄스 폭 (us)
constexpr int kServoLockUs = 2000;     // 잠김 위치 펄스 폭 (us)
constexpr int kServoMoveMs = 700;      // 이 시간 동안만 펄스를 내고 끈다 (떨림/발열 방지)

constexpr int kWarmupSec = 0;          // 워밍업 없음 (필요하면 --warmup N)
constexpr int kHoldSec = 10;           // 마지막 감지 후 이 시간 지나면 알람 종료
constexpr int kMaxClipSec = 60;        // 한 파일 최대 길이, 넘으면 새 파일로
constexpr int kMaxClips = 50;          // 보관할 최대 녹화 파일 수
constexpr int kMaxExtends = 3;         // 알람 한 번당 재감지로 연장할 수 있는 최대 횟수
constexpr int kBeepCount = 3;
constexpr int kBeepMs = 200;
constexpr int kPollMs = 10;
constexpr int kDhtPeriodSec = 2;
constexpr int kPort = 8081;

const char* const kCamera = "/dev/video0";
const char* const kClipDir = "clips";
const char* const kLogDir = "logs";
constexpr int kSensorLogPeriodSec = 1;  // 센서 CSV 기록 주기
constexpr int kDhtFailWarn = 5;         // DHT 연속 실패 이만큼이면 이벤트 로그에 경고

// ---------------- 공용 ----------------
double NowSec() { return lguTimestamp() / 1e9; }

std::string Clock(const char* fmt = "%Y-%m-%d %H:%M:%S") {
    std::time_t t = std::time(nullptr);
    std::tm local {};
    localtime_r(&t, &local);
    char buf[64];
    std::strftime(buf, sizeof(buf), fmt, &local);
    return buf;
}

std::mutex g_log_mutex;
std::string g_last_event = "-";

void LogEvent(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void LogEvent(const char* fmt, ...) {
    char msg[256];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    const std::string line = "[" + Clock() + "] " + msg;
    const std::string path = std::string(kLogDir) + "/events_" + Clock("%Y%m%d") + ".log";
    std::lock_guard<std::mutex> guard(g_log_mutex);
    std::printf("%s\n", line.c_str());
    std::fflush(stdout);
    if (FILE* f = std::fopen(path.c_str(), "a")) {
        std::fprintf(f, "%s\n", line.c_str());
        std::fclose(f);
    }
    g_last_event = line;
}

long long FileSize(const std::string& path) {
    struct stat st {};
    return stat(path.c_str(), &st) == 0 ? static_cast<long long>(st.st_size) : -1;
}

// 센서 CSV 한 줄 추가. 날짜가 바뀌면 새 파일 + 헤더.
struct SensorRow {
    int pir;
    float temperature;
    float humidity;
    bool dht_ok;
    double dht_age;      // 마지막 DHT 성공 후 경과 초 (-1: 아직 없음)
    bool locked;
    bool alarm;
    bool recording;
    bool ready;
    int detect_count;
    std::string clip;
};

void AppendSensorRow(const SensorRow& r) {
    const std::string path = std::string(kLogDir) + "/sensors_" + Clock("%Y%m%d") + ".csv";
    const bool is_new = FileSize(path) <= 0;
    FILE* f = std::fopen(path.c_str(), "a");
    if (!f) return;
    if (is_new) {
        std::fprintf(f, "time,pir,temperature_c,humidity_pct,dht_ok,dht_age_s,"
                        "locked,alarm,recording,ready,detect_count,clip\n");
    }
    if (r.dht_ok) {
        std::fprintf(f, "%s,%d,%.1f,%.1f,1,%.0f,%d,%d,%d,%d,%d,%s\n",
                     Clock().c_str(), r.pir,
                     static_cast<double>(r.temperature), static_cast<double>(r.humidity),
                     r.dht_age, r.locked, r.alarm, r.recording, r.ready,
                     r.detect_count, r.clip.c_str());
    } else {
        std::fprintf(f, "%s,%d,,,0,,%d,%d,%d,%d,%d,%s\n",
                     Clock().c_str(), r.pir, r.locked, r.alarm, r.recording, r.ready,
                     r.detect_count, r.clip.c_str());
    }
    std::fclose(f);
}

// ---------------- 공유 상태 ----------------
struct State {
    std::mutex mutex;
    float temperature = 0.0f;
    float humidity = 0.0f;
    bool dht_ok = false;
    std::string dht_time = "-";
    double dht_read_at = 0.0;   // 마지막 성공 시각 (NowSec)
    int dht_fail_streak = 0;
    bool locked = false;
    bool alarm = false;
    bool recording = false;
    bool motion = false;
    bool armed_ready = false;   // 워밍업 끝났는지
    int detect_count = 0;
    std::string clip = "-";
};

State g_state;

// 웹에서 들어온 서보 명령: 0 없음, 1 잠금, 2 해제
std::atomic<int> g_servo_request {0};

// ---------------- 서보 ----------------
class Servo {
public:
    Servo(int handle, int pin) : handle_(handle), pin_(pin) {
        ok_ = lgGpioClaimOutput(handle_, 0, pin_, 0) == LG_OKAY;
    }
    ~Servo() {
        if (ok_) {
            lgTxServo(handle_, pin_, 0, 50, 0, 0);
            lgGpioFree(handle_, pin_);
        }
    }
    bool ok() const { return ok_; }

    // 펄스를 내기 시작하고, kServoMoveMs 후 Update() 에서 끈다.
    void MoveTo(int pulse_us) {
        if (!ok_) return;
        lgTxServo(handle_, pin_, pulse_us, 50, 0, 0);
        off_at_ = NowSec() + kServoMoveMs / 1000.0;
        moving_ = true;
    }
    void Update() {
        if (moving_ && NowSec() >= off_at_) {
            lgTxServo(handle_, pin_, 0, 50, 0, 0);
            moving_ = false;
        }
    }

private:
    int handle_;
    int pin_;
    bool ok_ = false;
    bool moving_ = false;
    double off_at_ = 0.0;
};

// ---------------- 녹화 (ffmpeg 자식 프로세스) ----------------
class Recorder {
public:
    ~Recorder() { Stop(); }

    bool Start() {
        if (pid_ > 0) return true;
        name_ = "clip_" + Clock("%Y%m%d_%H%M%S") + ".avi";
        const std::string path = std::string(kClipDir) + "/" + name_;
        // fork 이후 자식에서는 메모리 할당을 하면 안 된다 (다른 스레드가 malloc 락을
        // 잡은 순간 fork 되면 교착). 필요한 문자열은 전부 fork 전에 만든다.
        const std::string ff_log = std::string(kLogDir) + "/ffmpeg.log";
        const std::string mark = "--- " + Clock() + " " + name_ + "\n";

        pid_t pid = fork();
        if (pid < 0) return false;
        if (pid == 0) {
            setpgid(0, 0);  // 터미널 Ctrl+C 가 ffmpeg 에 직접 가지 않게
            int devnull = open("/dev/null", O_RDWR);
            if (devnull >= 0) { dup2(devnull, 0); dup2(devnull, 1); }
            // ffmpeg 오류는 터미널 대신 logs/ffmpeg.log 로
            int errfd = open(ff_log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
            if (errfd >= 0) {
                (void)!write(errfd, mark.data(), mark.size());
                dup2(errfd, 2);
            }
            execlp("ffmpeg", "ffmpeg", "-nostdin", "-loglevel", "error",
                   "-f", "v4l2", "-input_format", "mjpeg",
                   "-video_size", "640x480", "-framerate", "15",
                   "-i", kCamera, "-c:v", "copy", "-y", path.c_str(),
                   static_cast<char*>(nullptr));
            _exit(127);
        }
        pid_ = pid;
        started_ = NowSec();
        return true;
    }

    void Stop() {
        if (pid_ <= 0) return;
        kill(pid_, SIGINT);   // ffmpeg 가 파일을 정상 마무리하도록 SIGINT
        for (int i = 0; i < 50; ++i) {          // 최대 5초 대기
            if (waitpid(pid_, nullptr, WNOHANG) == pid_) { pid_ = -1; return; }
            usleep(100000);
        }
        kill(pid_, SIGKILL);
        waitpid(pid_, nullptr, 0);
        pid_ = -1;
    }

    // ffmpeg 가 혼자 죽었는지 (카메라 빠짐 등)
    bool CheckAlive() {
        if (pid_ <= 0) return false;
        if (waitpid(pid_, nullptr, WNOHANG) == pid_) { pid_ = -1; return false; }
        return true;
    }

    bool running() const { return pid_ > 0; }
    double elapsed() const { return pid_ > 0 ? NowSec() - started_ : 0.0; }
    const std::string& name() const { return name_; }
    std::string path() const { return std::string(kClipDir) + "/" + name_; }

private:
    pid_t pid_ = -1;
    double started_ = 0.0;
    std::string name_;
};

std::vector<std::string> ListClips() {
    std::vector<std::string> names;
    if (DIR* dir = opendir(kClipDir)) {
        while (dirent* e = readdir(dir)) {
            if (std::strncmp(e->d_name, "clip_", 5) == 0) names.push_back(e->d_name);
        }
        closedir(dir);
    }
    std::sort(names.begin(), names.end());   // 이름에 시각이 들어 있어 시간순
    return names;
}

void PruneClips() {
    std::vector<std::string> names = ListClips();
    while (static_cast<int>(names.size()) > kMaxClips) {
        std::remove((std::string(kClipDir) + "/" + names.front()).c_str());
        names.erase(names.begin());
    }
}

// ---------------- DHT11 (별도 스레드) ----------------
// 이 기판의 DHT11 은 시작 신호가 짧거나 핀을 Free 했다가 다시 잡으면 응답을 자주 놓친다.
// 실측: 20ms LOW + Free/Claim -> 1/5 응답,  30ms LOW + Free 없이 재클레임 -> 6/6 응답.
// 그래서 Gpio 클래스(Reconfigure 가 Free 를 함) 대신 lgpio 를 직접 쓴다.
constexpr int kDhtStartLowUs = 30000;

long WaitLevel(int handle, int level, long timeout_us) {
    const uint64_t start = lguTimestamp();
    while (true) {
        const int v = lgGpioRead(handle, kDhtPin);
        if (v < 0) return -1;
        const long elapsed = static_cast<long>((lguTimestamp() - start) / 1000);
        if (v == level) return elapsed;
        if (elapsed > timeout_us) return -1;
    }
}

bool ReadDht(int handle, float* temperature, float* humidity) {
    uint8_t data[5] = {0};
    if (lgGpioClaimOutput(handle, 0, kDhtPin, 0) != LG_OKAY) return false;
    usleep(kDhtStartLowUs);
    if (lgGpioClaimInput(handle, 0, kDhtPin) != LG_OKAY) return false;

    if (WaitLevel(handle, 0, 200) < 0) return false;
    if (WaitLevel(handle, 1, 200) < 0) return false;
    if (WaitLevel(handle, 0, 200) < 0) return false;

    for (int bit = 0; bit < 40; ++bit) {
        if (WaitLevel(handle, 1, 200) < 0) return false;
        const long high_us = WaitLevel(handle, 0, 200);
        if (high_us < 0) return false;
        data[bit / 8] <<= 1;
        if (high_us > 50) data[bit / 8] |= 1;
    }

    const uint8_t sum = static_cast<uint8_t>(data[0] + data[1] + data[2] + data[3]);
    if (sum != data[4]) return false;
    if (data[0] == 0 && data[2] == 0) return false;   // 전부 0인 가짜 프레임

    *humidity = data[0] + data[1] * 0.1f;
    *temperature = data[2] + data[3] * 0.1f;
    return true;
}

void DhtLoop(int handle) {
    if (lgGpioClaimInput(handle, 0, kDhtPin) != LG_OKAY) {
        LogEvent("DHT11: GPIO %d 사용 불가", kDhtPin);
        return;
    }
    while (!StopRequested()) {
        float t = 0, h = 0;
        const bool ok = ReadDht(handle, &t, &h);   // 재시도는 다음 주기(2초 후)에
        int streak = 0;
        {
            std::lock_guard<std::mutex> guard(g_state.mutex);
            if (ok) {          // 실패하면 직전 값 유지
                streak = g_state.dht_fail_streak;
                g_state.temperature = t;
                g_state.humidity = h;
                g_state.dht_ok = true;
                g_state.dht_time = Clock("%H:%M:%S");
                g_state.dht_read_at = NowSec();
                g_state.dht_fail_streak = 0;
            } else {
                streak = ++g_state.dht_fail_streak;
            }
        }
        if (!ok && streak == kDhtFailWarn) {
            LogEvent("DHT11 경고: %d회 연속 읽기 실패 (직전 값 유지 중)", streak);
        } else if (ok && streak >= kDhtFailWarn) {
            LogEvent("DHT11 복구: %d회 실패 후 정상 (%.1f°C, %.1f%%)", streak,
                     static_cast<double>(t), static_cast<double>(h));
        }
        for (int i = 0; i < kDhtPeriodSec * 10 && !StopRequested(); ++i) usleep(100000);
    }
    lgGpioFree(handle, kDhtPin);
}

// ---------------- 웹 서버 (별도 스레드) ----------------
const char* const kPage = R"HTML(<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Door Guard</title>
<style>
body{font-family:sans-serif;margin:0;background:#f4f4f5;color:#18181b}
main{max-width:640px;margin:2rem auto;background:#fff;padding:24px;border-radius:12px}
h1{margin:0 0 4px}.sub{color:#71717a;margin:0 0 20px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.card{border:1px solid #e4e4e7;border-radius:10px;padding:14px}
.label{font-size:13px;color:#71717a}.val{font-size:22px;font-weight:700;margin-top:4px}
.on{color:#dc2626}.off{color:#16a34a}
button{font-size:16px;padding:10px 18px;border-radius:8px;border:0;cursor:pointer;margin-right:8px}
.lock{background:#18181b;color:#fff}.unlock{background:#e4e4e7}
ul{padding-left:18px}li{margin:4px 0}
#ev{font-family:monospace;font-size:13px;color:#3f3f46}
</style><main>
<h1>Door Guard</h1><p class="sub">PIR 감지 · 녹화 · 문잠금 · 온습도</p>
<div class="grid">
 <div class="card"><div class="label">문</div><div class="val" id="lock">-</div></div>
 <div class="card"><div class="label">알람</div><div class="val" id="alarm">-</div></div>
 <div class="card"><div class="label">온도</div><div class="val" id="temp">-</div></div>
 <div class="card"><div class="label">습도</div><div class="val" id="hum">-</div></div>
 <div class="card"><div class="label">현재 움직임</div><div class="val" id="motion">-</div></div>
 <div class="card"><div class="label">총 감지</div><div class="val" id="count">-</div></div>
</div>
<p><button class="lock" onclick="cmd('/lock')">잠금</button>
<button class="unlock" onclick="cmd('/unlock')">잠금 해제</button></p>
<p class="label">최근 이벤트</p><p id="ev">-</p>
<p class="label">녹화 파일 (최근 10개)</p><ul id="clips"></ul>
<p class="label">로그 파일 (작동 로그 .log · 센서 기록 .csv)</p><ul id="logs"></ul>
</main><script>
const $=id=>document.getElementById(id);
async function cmd(p){await fetch(p,{method:'POST'});update();}
async function update(){try{
 const s=await (await fetch('/api')).json();
 $('lock').textContent=s.locked?'잠김':'열림';$('lock').className='val '+(s.locked?'on':'off');
 $('alarm').textContent=!s.ready?'워밍업 중':(s.alarm?(s.recording?'감지 · 녹화 중':'감지'):'대기');
 $('alarm').className='val '+(s.alarm?'on':'off');
 $('temp').textContent=s.dht_ok?s.temperature.toFixed(1)+' °C':'--';
 $('hum').textContent=s.dht_ok?s.humidity.toFixed(1)+' %':'--';
 $('motion').textContent=s.motion?'있음':'없음';$('count').textContent=s.detect_count;
 $('ev').textContent=s.last_event;
 $('clips').innerHTML=s.clips.slice().reverse().map(c=>`<li><a href="/clips/${c}">${c}</a></li>`).join('')||'<li>없음</li>';
 $('logs').innerHTML=s.logs.slice().reverse().map(c=>`<li><a href="/logs/${c}">${c}</a></li>`).join('')||'<li>없음</li>';
}catch(e){$('ev').textContent='서버 연결 실패';}}
update();setInterval(update,1000);
</script></html>)HTML";

bool SendAll(int fd, const char* data, size_t size) {
    size_t sent = 0;
    while (sent < size) {
        ssize_t n = ::write(fd, data + sent, size - sent);
        if (n <= 0) return false;
        sent += static_cast<size_t>(n);
    }
    return true;
}

void SendText(int client, int code, const char* type, const std::string& body) {
    char head[256];
    int n = std::snprintf(head, sizeof(head),
        "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
        "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
        code, code == 200 ? "OK" : "Not Found", type, body.size());
    SendAll(client, head, static_cast<size_t>(n));
    SendAll(client, body.data(), body.size());
}

std::vector<std::string> ListLogs() {
    std::vector<std::string> names;
    if (DIR* dir = opendir(kLogDir)) {
        while (dirent* e = readdir(dir)) {
            if (e->d_name[0] != '.') names.push_back(e->d_name);
        }
        closedir(dir);
    }
    std::sort(names.begin(), names.end());
    return names;
}

const char* ContentTypeFor(const std::string& name) {
    auto ends = [&](const char* ext) {
        const size_t n = std::strlen(ext);
        return name.size() >= n && name.compare(name.size() - n, n, ext) == 0;
    };
    if (ends(".avi")) return "video/x-msvideo";
    if (ends(".csv")) return "text/csv; charset=utf-8";
    return "text/plain; charset=utf-8";
}

// dir 안의 name 파일을 다운로드로 보낸다. 경로 조작(/, ..) 은 거부.
void SendFile(int client, const char* dir, const std::string& name) {
    if (name.empty() || name.find('/') != std::string::npos ||
        name.find("..") != std::string::npos) {
        SendText(client, 404, "text/plain", "not found");
        return;
    }
    const std::string path = std::string(dir) + "/" + name;
    int fd = open(path.c_str(), O_RDONLY);
    struct stat st {};
    if (fd < 0 || fstat(fd, &st) != 0) {
        if (fd >= 0) close(fd);
        SendText(client, 404, "text/plain", "not found");
        return;
    }
    char head[320];
    int n = std::snprintf(head, sizeof(head),
        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %lld\r\n"
        "Content-Disposition: attachment; filename=\"%s\"\r\nConnection: close\r\n\r\n",
        ContentTypeFor(name), static_cast<long long>(st.st_size), name.c_str());
    SendAll(client, head, static_cast<size_t>(n));
    off_t offset = 0;
    while (offset < st.st_size) {
        ssize_t s = sendfile(client, fd, &offset, static_cast<size_t>(st.st_size - offset));
        if (s <= 0) break;
    }
    close(fd);
}

std::string JsonEscape(const std::string& in) {
    std::string out;
    for (char c : in) {
        if (c == '"' || c == '\\') { out += '\\'; out += c; }
        else if (static_cast<unsigned char>(c) < 0x20) out += ' ';
        else out += c;
    }
    return out;
}

std::string BuildJson() {
    std::vector<std::string> clips = ListClips();
    if (clips.size() > 10) clips.erase(clips.begin(), clips.end() - 10);
    const std::vector<std::string> logs = ListLogs();

    std::string last_event;
    {
        std::lock_guard<std::mutex> guard(g_log_mutex);
        last_event = g_last_event;
    }

    std::lock_guard<std::mutex> guard(g_state.mutex);
    char buf[512];
    std::snprintf(buf, sizeof(buf),
        "{\"time\":\"%s\",\"ready\":%s,\"locked\":%s,\"alarm\":%s,\"recording\":%s,"
        "\"motion\":%s,\"detect_count\":%d,\"temperature\":%.1f,\"humidity\":%.1f,"
        "\"dht_ok\":%s,\"dht_time\":\"%s\",\"clip\":\"%s\",",
        Clock().c_str(),
        g_state.armed_ready ? "true" : "false",
        g_state.locked ? "true" : "false",
        g_state.alarm ? "true" : "false",
        g_state.recording ? "true" : "false",
        g_state.motion ? "true" : "false",
        g_state.detect_count,
        static_cast<double>(g_state.temperature),
        static_cast<double>(g_state.humidity),
        g_state.dht_ok ? "true" : "false",
        g_state.dht_time.c_str(), g_state.clip.c_str());

    auto array = [](const std::vector<std::string>& items) {
        std::string out = "[";
        for (size_t i = 0; i < items.size(); ++i) {
            if (i) out += ",";
            out += "\"" + JsonEscape(items[i]) + "\"";
        }
        return out + "]";
    };

    std::string json = buf;
    json += "\"last_event\":\"" + JsonEscape(last_event) + "\"";
    json += ",\"clips\":" + array(clips);
    json += ",\"logs\":" + array(logs);
    json += "}";
    return json;
}

void ServerLoop() {
    int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    const int reuse = 1;
    sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(kPort);
    if (listener < 0 ||
        ::setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) != 0 ||
        ::bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
        ::listen(listener, 8) != 0) {
        LogEvent("웹 서버 시작 실패 (포트 %d): %s", kPort, std::strerror(errno));
        if (listener >= 0) ::close(listener);
        return;
    }

    while (!StopRequested()) {
        pollfd p {listener, POLLIN, 0};
        if (::poll(&p, 1, 300) <= 0) continue;
        sockaddr_in peer {};
        socklen_t peer_len = sizeof(peer);
        int client = ::accept(listener, reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (client < 0) continue;
        char ip[INET_ADDRSTRLEN] = "?";
        inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof(ip));

        timeval tv {2, 0};
        setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        char req[1024];
        ssize_t got = ::read(client, req, sizeof(req) - 1);
        if (got > 0) {
            req[got] = '\0';
            char method[8] = {0}, path[256] = {0};
            std::sscanf(req, "%7s %255s", method, path);
            const std::string p_str = path;

            if (p_str == "/api") {
                SendText(client, 200, "application/json", BuildJson());
            } else if (p_str == "/lock") {
                LogEvent("웹 요청: 잠금 (%s)", ip);
                g_servo_request = 1;
                SendText(client, 200, "application/json", "{\"ok\":true}");
            } else if (p_str == "/unlock") {
                LogEvent("웹 요청: 잠금 해제 (%s)", ip);
                g_servo_request = 2;
                SendText(client, 200, "application/json", "{\"ok\":true}");
            } else if (p_str.rfind("/clips/", 0) == 0) {
                LogEvent("웹: 녹화 다운로드 %s (%s)", p_str.c_str() + 7, ip);
                SendFile(client, kClipDir, p_str.substr(7));
            } else if (p_str.rfind("/logs/", 0) == 0) {
                SendFile(client, kLogDir, p_str.substr(6));
            } else if (p_str == "/" || p_str == "/index.html") {
                SendText(client, 200, "text/html; charset=utf-8", kPage);
            } else {
                SendText(client, 404, "text/plain", "not found");
            }
        }
        ::close(client);
    }
    ::close(listener);
}

}  // namespace

int main(int argc, char** argv) {
    // 워밍업은 기본 0초. 필요하면 ./door_guard --warmup 30
    int warmup_sec = kWarmupSec;
    if (argc >= 3 && std::strcmp(argv[1], "--warmup") == 0) warmup_sec = std::atoi(argv[2]);

    if (!InstallStopHandler()) {
        std::perror("sigaction");
        return 1;
    }
    signal(SIGPIPE, SIG_IGN);   // 브라우저가 중간에 끊어도 죽지 않게
    mkdir(kClipDir, 0755);
    mkdir(kLogDir, 0755);

    const int handle = lgGpiochipOpen(0);
    if (handle < 0) {
        std::fprintf(stderr, "lgGpiochipOpen 실패: %s\n", lguErrorText(handle));
        return 1;
    }

    int exit_code = 0;
    {
        Gpio pir(handle, kPirPin, Gpio::Input);
        Gpio led(handle, kLedPin, Gpio::OutputLow);
        Gpio buzzer(handle, kBuzzerPin, Gpio::OutputLow);
        Servo servo(handle, kServoPin);

        if (!pir.ok() || !led.ok() || !buzzer.ok() || !servo.ok()) {
            LogEvent("GPIO 설정 실패 (PIR %d, LED %d, 부저 %d, 서보 %d)",
                     pir.ok(), led.ok(), buzzer.ok(), servo.ok());
            exit_code = 1;
        } else {
            Recorder recorder;
            std::thread dht_thread(DhtLoop, handle);
            std::thread web_thread(ServerLoop);

            LogEvent("Door Guard 시작. 대시보드: http://<PI-IP>:%d/", kPort);
            servo.MoveTo(kServoUnlockUs);   // 시작 시 열림 위치로 맞춤
            if (warmup_sec > 0) LogEvent("PIR 워밍업 %d초...", warmup_sec);

            const double start = NowSec();
            bool ready = false;
            bool alarm = false;
            bool locked = false;
            int prev = 0;
            int detect_count = 0;
            double last_motion = 0.0;
            double beep_start = 0.0;        // 부저 삐-삐-삐 기준 시각 (연장 때마다 다시 울림)
            int extend_count = 0;           // 이번 알람에서 연장한 횟수
            bool ignore_motion = false;     // 연장 한도를 넘은 뒤엔 움직임으로 알람 시간을 늘리지 않음
            double next_cam_retry = 0.0;
            double next_sensor_log = 0.0;
            double pir_high_since = 0.0;

            // 녹화 종료 + 파일 크기 기록
            auto stop_recording = [&](const char* reason) {
                if (!recorder.running()) return;
                const std::string clip_path = recorder.path();
                const double secs = recorder.elapsed();
                recorder.Stop();
                LogEvent("녹화 종료 (%s): %s, %.1f초, %.1f MB", reason,
                         recorder.name().c_str(), secs, FileSize(clip_path) / 1048576.0);
                PruneClips();
            };

            while (!StopRequested()) {
                const double now = NowSec();
                const int cur = pir.Get();
                servo.Update();

                // 웹 명령 처리
                const int req = g_servo_request.exchange(0);
                if (req == 1 && !locked) {
                    servo.MoveTo(kServoLockUs);
                    locked = true;
                    LogEvent("서보: 잠금 (원인: 웹)");
                } else if (req == 2 && locked) {
                    servo.MoveTo(kServoUnlockUs);
                    locked = false;
                    LogEvent("서보: 잠금 해제 (원인: 웹)");
                } else if (req != 0) {
                    LogEvent("서보: 이미 %s 상태라 무시", locked ? "잠김" : "열림");
                }

                if (!ready && now - start >= warmup_sec) {
                    ready = true;
                    prev = cur;
                    if (cur == 1) pir_high_since = now;   // 워밍업 끝날 때 이미 HIGH 인 경우
                    LogEvent("%s", warmup_sec > 0 ? "워밍업 완료, 감시 시작" : "감시 시작 (워밍업 없음)");
                }

                if (cur < 0) {
                    static double next_pir_err = 0.0;
                    if (now >= next_pir_err) {
                        LogEvent("PIR 읽기 오류: %s", lguErrorText(cur));
                        next_pir_err = now + 10.0;
                    }
                }

                if (ready && cur >= 0) {
                    if (cur == 1 && !ignore_motion) last_motion = now;

                    if (cur == 0 && prev == 1 && pir_high_since > 0.0) {
                        LogEvent("PIR 하강 (HIGH 유지 %.2f초)", now - pir_high_since);
                    }

                    if (cur == 1 && prev == 0) {
                        pir_high_since = now;
                        ++detect_count;
                        if (!alarm) {
                            alarm = true;
                            beep_start = now;
                            extend_count = 0;
                            ignore_motion = false;
                            last_motion = now;
                            led.Set(1);
                            if (recorder.Start()) {
                                LogEvent("움직임 감지 #%d -> 녹화 시작 (%s)",
                                         detect_count, recorder.name().c_str());
                            } else {
                                LogEvent("움직임 감지 #%d -> 녹화 시작 실패", detect_count);
                            }
                            if (!locked) {
                                servo.MoveTo(kServoLockUs);
                                locked = true;
                                LogEvent("서보: 잠금 (원인: 움직임 감지)");
                            }
                        } else if (extend_count < kMaxExtends) {
                            ++extend_count;
                            last_motion = now;
                            beep_start = now;       // 연장될 때마다 부저 다시 울림
                            led.Set(1);
                            LogEvent("움직임 감지 #%d (알람 연장 %d/%d)",
                                     detect_count, extend_count, kMaxExtends);
                        } else {
                            ignore_motion = true;
                            LogEvent("움직임 감지 #%d (연장 한도 %d회 초과, 알람 연장 안 함)",
                                     detect_count, kMaxExtends);
                        }
                    }
                    prev = cur;

                    if (alarm) {
                        // 부저: 알람 시작 / 연장 때마다 kBeepCount 번 삐-삐-삐
                        const int slot = static_cast<int>((now - beep_start) * 1000 / kBeepMs);
                        buzzer.Set(slot < kBeepCount * 2 && slot % 2 == 0 ? 1 : 0);

                        // 카메라가 죽었으면 다시 시도, 너무 길면 파일 나누기
                        if (recorder.running() && recorder.elapsed() > kMaxClipSec) {
                            stop_recording("최대 길이");
                            recorder.Start();
                            LogEvent("녹화 파일 분할 -> %s", recorder.name().c_str());
                        } else if (!recorder.CheckAlive() && now >= next_cam_retry) {
                            // ffmpeg 가 죽었으면 (카메라 빠짐 등) 5초마다 재시도
                            next_cam_retry = now + 5.0;
                            LogEvent("녹화 중단됨 (카메라 오류, logs/ffmpeg.log 참고) -> 재시도");
                            recorder.Start();
                        }

                        if (now - last_motion > kHoldSec) {
                            alarm = false;
                            ignore_motion = false;
                            led.Set(0);
                            buzzer.Set(0);
                            LogEvent("알람 종료: 움직임 없음 %d초, 연장 %d회 (문은 %s)",
                                     kHoldSec, extend_count,
                                     locked ? "잠금 유지, 대시보드에서 수동 해제" : "열림");
                            stop_recording("알람 종료");
                        }
                    }
                }

                {
                    std::lock_guard<std::mutex> guard(g_state.mutex);
                    g_state.armed_ready = ready;
                    g_state.alarm = alarm;
                    g_state.locked = locked;
                    g_state.motion = cur == 1;
                    g_state.recording = recorder.running();
                    g_state.detect_count = detect_count;
                    g_state.clip = recorder.running() ? recorder.name() : "-";
                }

                // 센서 CSV: kSensorLogPeriodSec 마다 한 줄
                if (now >= next_sensor_log) {
                    next_sensor_log = now + kSensorLogPeriodSec;
                    SensorRow row {};
                    {
                        std::lock_guard<std::mutex> guard(g_state.mutex);
                        row.temperature = g_state.temperature;
                        row.humidity = g_state.humidity;
                        row.dht_ok = g_state.dht_ok;
                        row.dht_age = g_state.dht_ok ? now - g_state.dht_read_at : -1.0;
                    }
                    row.pir = cur;
                    row.locked = locked;
                    row.alarm = alarm;
                    row.recording = recorder.running();
                    row.ready = ready;
                    row.detect_count = detect_count;
                    row.clip = recorder.running() ? recorder.name() : "";
                    AppendSensorRow(row);
                }

                lguSleep(kPollMs / 1000.0);
            }

            LogEvent("종료 중...");
            stop_recording("프로그램 종료");
            led.Set(0);
            buzzer.Set(0);
            dht_thread.join();
            web_thread.join();
            LogEvent("종료. 총 감지 %d회", detect_count);
        }
    }

    lgGpiochipClose(handle);
    return exit_code;
}
