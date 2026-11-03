// dance.cpp - 서보 2개 다이내믹 데모 (PCA9685, Raspberry Pi 4)
// 빌드: g++ -O2 -std=c++17 -o dance dance.cpp
// 사용: ./dance            (채널 0, 4 / 진폭 30도 = 60~120도)
//       ./dance 0 4 40     (채널 A, 채널 B, 진폭[도] 최대 60)
// Ctrl+C → 중앙 복귀 후 서보 힘 풀고 종료
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <csignal>
#include <random>
#include <thread>
#include <chrono>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>

// ---------- PCA9685 ----------
static int fd = -1;
static bool w(const uint8_t* b, size_t n) { return ::write(fd, b, n) == (ssize_t)n; }
static bool reg8(uint8_t r, uint8_t v) { uint8_t b[2] = {r, v}; return w(b, 2); }

static bool pcaBegin() {
    fd = open("/dev/i2c-1", O_RDWR);
    if (fd < 0 || ioctl(fd, I2C_SLAVE, 0x40) < 0) return false;
    if (!reg8(0x00, 0x10) || !reg8(0xFE, 121) || !reg8(0x01, 0x04) || !reg8(0x00, 0x20)) return false;
    std::this_thread::sleep_for(std::chrono::microseconds(500));
    return reg8(0x00, 0xA0);
}
static void setUs(int ch, double us) {
    int off = (int)(us * 4096.0 / 20000.0 + 0.5);
    if (off < 0) off = 0;
    if (off > 4095) off = 4095;
    uint8_t b[5] = {(uint8_t)(0x06 + 4 * ch), 0, 0, (uint8_t)(off & 0xFF), (uint8_t)(off >> 8)};
    w(b, 5);
}
static void release(int ch) {
    uint8_t b[5] = {(uint8_t)(0x06 + 4 * ch), 0, 0, 0, 0x10};
    w(b, 5);
}

// ---------- 서보 ----------
struct Servo {
    int ch;
    double lo, hi;                         // 허용 각도 (기구 보호)
    void angle(double deg) const {
        if (deg < lo) deg = lo;
        if (deg > hi) deg = hi;
        setUs(ch, 500.0 + 1900.0 * deg / 180.0);   // 0~180도 → 500~2400us
    }
};

static volatile std::sig_atomic_t g_stop = 0;
static void onSignal(int) { g_stop = 1; }

constexpr double PI = 3.14159265358979323846;
constexpr int DT_MS = 20;                  // 50 Hz 갱신 (서보 PWM 주기와 동일)

// 일정 시간 동안 매 프레임 f(t)를 호출하는 루프
template <class F>
static void run(const char* name, double seconds, F f) {
    if (g_stop) return;
    std::printf("\n▶ %s\n", name);
    std::fflush(stdout);
    auto start = std::chrono::steady_clock::now();
    auto next = start;
    while (!g_stop) {
        double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (t >= seconds) break;
        f(t);
        next += std::chrono::milliseconds(DT_MS);
        std::this_thread::sleep_until(next);
    }
}

static double easeInOut(double x) {        // 0~1 → 부드러운 0~1 (S자)
    if (x <= 0) return 0;
    if (x >= 1) return 1;
    return 0.5 - 0.5 * std::cos(PI * x);
}

int main(int argc, char** argv) {
    int chA = argc > 1 ? std::atoi(argv[1]) : 0;
    int chB = argc > 2 ? std::atoi(argv[2]) : 4;
    double amp = argc > 3 ? std::atof(argv[3]) : 30.0;
    if (amp > 60) amp = 60;
    if (amp < 5) amp = 5;

    std::signal(SIGINT, onSignal);
    if (!pcaBegin()) { std::fputs("PCA9685 연결 실패 (배선/I2C 확인)\n", stderr); return 1; }

    const double C = 90.0;
    Servo A{chA, C - amp, C + amp};
    Servo B{chB, C - amp, C + amp};
    std::printf("채널 %d, %d / 범위 %.0f~%.0f도 / Ctrl+C로 중단\n", chA, chB, C - amp, C + amp);

    // 0. 중앙 정렬
    A.angle(C); B.angle(C);
    std::this_thread::sleep_for(std::chrono::milliseconds(800));

    // 1. 동기 사인파: 둘이 똑같이
    run("1. Sync - 같이 흔들기", 4.0, [&](double t) {
        double s = std::sin(2 * PI * 0.5 * t);
        A.angle(C + amp * s); B.angle(C + amp * s);
    });

    // 2. 거울: 반대로
    run("2. Mirror - 서로 반대로", 4.0, [&](double t) {
        double s = std::sin(2 * PI * 0.5 * t);
        A.angle(C + amp * s); B.angle(C - amp * s);
    });

    // 3. 파도: 90도 위상차로 쫓아가기
    run("3. Wave - 따라가기", 4.0, [&](double t) {
        A.angle(C + amp * std::sin(2 * PI * 0.6 * t));
        B.angle(C + amp * std::sin(2 * PI * 0.6 * t - PI / 2));
    });

    // 4. 8자 (리사주): B가 A보다 2배 빠르게 → 팬틸트면 공중에 ∞ 그림
    run("4. Figure-8 - 8자 그리기", 6.0, [&](double t) {
        A.angle(C + amp * std::sin(2 * PI * 0.33 * t));
        B.angle(C + amp * 0.6 * std::sin(2 * PI * 0.66 * t));
    });

    // 5. 순간이동 vs 부드럽게: 같은 이동을 두 방식으로
    run("5a. Snap - 순간 이동", 3.0, [&](double t) {
        bool left = std::fmod(t, 1.0) < 0.5;
        A.angle(left ? C - amp * 0.8 : C + amp * 0.8);
        B.angle(left ? C - amp * 0.8 : C + amp * 0.8);
    });
    run("5b. Ease - 부드럽게 이동", 3.0, [&](double t) {
        double ph = std::fmod(t, 1.0);
        double x = ph < 0.5 ? easeInOut(ph / 0.5) : 1.0 - easeInOut((ph - 0.5) / 0.5);
        double a = C - amp * 0.8 + 2 * amp * 0.8 * x;
        A.angle(a); B.angle(a);
    });

    // 6. 랜덤 시선: 목표 지점을 무작위로 정하고 부드럽게 쳐다보기 (트래킹 흉내)
    {
        std::mt19937 rng(std::random_device{}());
        std::uniform_real_distribution<double> U(-amp, amp);
        double fromA = C, fromB = C, toA = C + U(rng), toB = C + U(rng), seg = 0.7, segStart = 0;
        run("6. Look around - 두리번거리기", 7.0, [&](double t) {
            if (t - segStart >= seg) {
                fromA = toA; fromB = toB;
                toA = C + U(rng); toB = C + U(rng);
                segStart = t;
            }
            double x = easeInOut((t - segStart) / seg);
            A.angle(fromA + (toA - fromA) * x);
            B.angle(fromB + (toB - fromB) * x);
        });
    }

    // 7. 가속: 점점 빨라지는 흔들기
    {
        double phase = 0, last = 0;
        run("7. Accelerate - 점점 빠르게", 6.0, [&](double t) {
            double f = 0.3 + (1.5 - 0.3) * t / 6.0;   // 0.3Hz → 1.5Hz
            phase += 2 * PI * f * (t - last);
            last = t;
            A.angle(C + amp * std::sin(phase));
            B.angle(C - amp * std::sin(phase));
        });
    }

    // 마무리: 인사(끄덕) 후 중앙
    run("8. Bow - 인사", 2.0, [&](double t) {
        double x = std::sin(PI * std::min(t / 1.2, 1.0));
        A.angle(C);
        B.angle(C + amp * 0.8 * x);
    });

    A.angle(C); B.angle(C);
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    release(chA); release(chB);
    std::puts(g_stop ? "\n중단됨 - 서보 해제" : "\n끝! 서보 해제");
    close(fd);
    return 0;
}
