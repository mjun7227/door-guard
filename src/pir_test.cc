// HC-SR501 PIR 모션 센서 테스트 (BCM GPIO 26)
//
// 센서는 기판에 실장되어 OUT이 GPIO 26에 이미 연결되어 있음 (별도 배선 없음)
//
// 빌드 (Pi에서):
//   g++ -std=c++17 -O2 -I../common pir_test.cc -o pir_test -llgpio
// 실행:
//   ./pir_test        (Ctrl+C 로 종료)

#include <lgpio.h>

#include <cstdio>
#include <ctime>

#include "gpio.hpp"
#include "signal_stop.hpp"

namespace {

constexpr int kPirPin = 26;
constexpr int kPollMs = 10;          // 10ms 마다 읽기
constexpr int kWarmupSec = 30;       // 전원 인가 후 센서 안정화 시간 (대략 30~60초)

double NowSec() {
    return lguTimestamp() / 1e9;
}

void PrintClock() {
    std::time_t t = std::time(nullptr);
    char buf[16];
    std::strftime(buf, sizeof(buf), "%H:%M:%S", std::localtime(&t));
    std::printf("[%s] ", buf);
}

}  // namespace

int main() {
    if (!InstallStopHandler()) {
        std::perror("sigaction");
        return 1;
    }

    const int handle = lgGpiochipOpen(0);
    if (handle < 0) {
        std::fprintf(stderr, "lgGpiochipOpen 실패: %s\n", lguErrorText(handle));
        return 1;
    }

    {
        Gpio pir(handle, kPirPin, Gpio::Input);
        if (!pir.ok()) {
            std::fprintf(stderr, "GPIO %d 입력 설정 실패 (다른 프로세스가 사용 중?)\n", kPirPin);
            lgGpiochipClose(handle);
            return 1;
        }

        std::printf("HC-SR501 테스트 시작 (GPIO %d)\n", kPirPin);
        std::printf("센서 워밍업 %d초 대기 중... (이 동안은 값이 튈 수 있음)\n", kWarmupSec);
        for (int i = kWarmupSec; i > 0 && !StopRequested(); --i) {
            std::printf("\r  남은 시간: %2d초 (현재 값: %d) ", i, pir.Get());
            std::fflush(stdout);
            lguSleep(1.0);
        }
        std::printf("\n감지 대기 중... Ctrl+C 로 종료\n");

        int prev = pir.Get();
        double rise_time = NowSec();
        int detect_count = 0;

        if (prev == 1) {
            PrintClock();
            std::printf("시작 시점에 이미 HIGH (감지 중)\n");
        }

        while (!StopRequested()) {
            const int cur = pir.Get();
            if (cur < 0) {
                std::fprintf(stderr, "읽기 오류: %s\n", lguErrorText(cur));
                break;
            }

            if (cur != prev) {
                const double now = NowSec();
                PrintClock();
                if (cur == 1) {
                    ++detect_count;
                    rise_time = now;
                    std::printf("움직임 감지! (#%d)\n", detect_count);
                } else {
                    std::printf("감지 종료 (HIGH 유지 %.2f초)\n", now - rise_time);
                }
                std::fflush(stdout);
                prev = cur;
            }

            lguSleep(kPollMs / 1000.0);
        }

        std::printf("\n종료. 총 감지 횟수: %d\n", detect_count);
    }  // Gpio 소멸자에서 핀 해제

    lgGpiochipClose(handle);
    return 0;
}
