// test_two.cpp - PCA9685로 서보 2개 테스트 (Raspberry Pi 4, /dev/i2c-1)
// 빌드: g++ -O2 -std=c++17 -o test_two test_two.cpp
// 실행: ./test_two
#include <cstdint>
#include <cstdio>
#include <csignal>
#include <stdexcept>
#include <string>
#include <thread>
#include <chrono>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>

class PCA9685 {
public:
    explicit PCA9685(const char* dev = "/dev/i2c-1", int addr = 0x40) {
        fd_ = open(dev, O_RDWR);
        if (fd_ < 0) throw std::runtime_error(std::string("open 실패: ") + dev);
        if (ioctl(fd_, I2C_SLAVE, addr) < 0) throw std::runtime_error("I2C 주소 설정 실패");
    }
    ~PCA9685() { if (fd_ >= 0) close(fd_); }

    // 서보용 50 Hz 설정
    void begin(double freq_hz = 50.0) {
        // prescale = round(25MHz / (4096 * freq)) - 1  → 50 Hz면 121
        int prescale = static_cast<int>(25000000.0 / (4096.0 * freq_hz) + 0.5) - 1;
        write8(MODE1, 0x10);            // SLEEP (prescale은 슬립 상태에서만 변경 가능)
        write8(PRESCALE, static_cast<uint8_t>(prescale));
        write8(MODE2, 0x04);            // 토템폴 출력
        write8(MODE1, 0x20);            // 깨우기 + 레지스터 자동 증가(AI)
        std::this_thread::sleep_for(std::chrono::microseconds(500));
        write8(MODE1, 0xA0);            // RESTART + AI
        period_us_ = 1e6 / freq_hz;     // 20000 us
    }

    // 펄스 폭(µs) 출력
    void setPulseUs(int ch, double us) {
        int off = static_cast<int>(us * 4096.0 / period_us_ + 0.5);  // 1 tick ≈ 4.9 µs
        if (off < 0) off = 0;
        if (off > 4095) off = 4095;
        setRaw(ch, 0, static_cast<uint16_t>(off));
    }

    // 출력 끄기 → 서보 힘 풀림
    void release(int ch) {
        uint8_t reg = LED0_ON_L + 4 * ch;
        uint8_t buf[5] = {reg, 0, 0, 0, 0x10};   // OFF_H bit4 = 항상 OFF
        writeBuf(buf, 5);
    }

private:
    static constexpr uint8_t MODE1 = 0x00, MODE2 = 0x01, LED0_ON_L = 0x06, PRESCALE = 0xFE;
    int fd_ = -1;
    double period_us_ = 20000.0;

    void setRaw(int ch, uint16_t on, uint16_t off) {
        uint8_t reg = LED0_ON_L + 4 * ch;
        uint8_t buf[5] = {reg,
                          static_cast<uint8_t>(on & 0xFF), static_cast<uint8_t>(on >> 8),
                          static_cast<uint8_t>(off & 0xFF), static_cast<uint8_t>(off >> 8)};
        writeBuf(buf, 5);
    }
    void write8(uint8_t reg, uint8_t val) {
        uint8_t buf[2] = {reg, val};
        writeBuf(buf, 2);
    }
    void writeBuf(const uint8_t* buf, size_t n) {
        if (::write(fd_, buf, n) != static_cast<ssize_t>(n))
            throw std::runtime_error("I2C 쓰기 실패 (배선/전원 확인)");
    }
};

class Servo {
public:
    Servo(PCA9685& pca, int ch, double min_us = 500, double max_us = 2400)
        : pca_(pca), ch_(ch), min_us_(min_us), max_us_(max_us) {}
    void angle(double deg) {
        if (deg < 0) deg = 0;
        if (deg > 180) deg = 180;
        pca_.setPulseUs(ch_, min_us_ + (max_us_ - min_us_) * deg / 180.0);
    }
    void release() { pca_.release(ch_); }
    int ch() const { return ch_; }
private:
    PCA9685& pca_;
    int ch_;
    double min_us_, max_us_;
};

static volatile std::sig_atomic_t g_stop = 0;
static void onSignal(int) { g_stop = 1; }

static void wait_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

int main() {
    std::signal(SIGINT, onSignal);   // Ctrl+C 누르면 서보 힘 풀고 종료
    try {
        PCA9685 pca;
        pca.begin(50.0);

        Servo s0(pca, 0), s4(pca, 4);   // 채널 0번, 4번

        auto sweep = [&](Servo& s) {
            for (double a : {90.0, 60.0, 120.0, 90.0}) {
                if (g_stop) return;
                s.angle(a);
                std::printf("ch%d -> %.0f\n", s.ch(), a);
                wait_ms(800);
            }
        };

        sweep(s0);   // 1개씩
        sweep(s4);

        for (double a : {70.0, 110.0, 90.0}) {   // 2개 동시
            if (g_stop) break;
            s0.angle(a);
            s4.angle(a);
            std::printf("both -> %.0f\n", a);
            wait_ms(800);
        }

        s0.release();
        s4.release();
        std::puts(g_stop ? "중단됨 (서보 해제)" : "done");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "에러: %s\n", e.what());
        return 1;
    }
    return 0;
}
