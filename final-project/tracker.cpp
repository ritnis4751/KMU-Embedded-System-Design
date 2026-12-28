// tracker.cpp - 원타워 테니스공 추적 + 레이저 조준
// Raspberry Pi 4 + Camera Module 3(imx708) + PCA9685 + MG90S x2 (ch0 팬, ch4 틸트) + 레이저(GPIO17)
//
// 설치: sudo apt install -y libopencv-core-dev libopencv-imgproc-dev libopencv-imgcodecs-dev
// 빌드: g++ -O2 -std=c++17 -I/usr/include/opencv4 -o tracker tracker.cpp -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -lpthread
// 실행: ./tracker                 검출 + 서보 추적 (레이저 꺼짐)
//       ./tracker --laser         레이저까지 사용 (조준되면 켜짐)
//       ./tracker --no-servo      서보 안 움직임 (HSV 튜닝용)
//       ./tracker --sample        화면 중앙 HSV 값 1초마다 출력 (공을 중앙에 들고)
//       ./tracker --log run.csv   프레임별 기록 저장
//       ./tracker --target pingpong   주황 탁구공 추적 (기본: tennis)
//       ./tracker --v-lo 185      검출 밝기(V) 하한 바꾸기 (배경이 공과 같은 색일 때 밝기로 구분)
//       ./tracker --pan-rev / --tilt-rev  서보가 공 반대로 돌면 (빌드 없이 방향 뒤집기)
//       ./tracker --no-rot        화면 180도 회전 끄기
//       ./tracker --swap-rb       색 빨강/파랑 뒤바뀜 보정
//       ./tracker --dircheck      공을 가만히 들고 실행 -> 팬/틸트 방향 자동 판정
//       ./tracker --manual        키보드로 팬/틸트 직접 조종 (보정용, 아래 키 설명)
//       ./tracker --off-x 18 --off-y 11   레이저 조준점 오프셋[px] 빌드 없이 바꾸기
//       (--laser 실행마다 레이저 점 위치를 자동 측정 -> laser_spot.csv, 종료 시 오프셋 추정값 출력)
//       ./tracker --predict       칼만 속도 피드포워드 추가 (기본은 P 제어)
//       ./tracker --predict --lat 0.06 --tau 0.08 --kff 0.8   예측 모델 값 (계단 응답 측정 결과로 설정)
//       ./tracker --stepresp      계단 응답 측정 (공 고정, 서보만 정해진 패턴으로 움직이며 step.csv 기록)
//       ./tracker --cam "--shutter 8000 --gain 6 --awb indoor"   노출/화이트밸런스 고정
//       ./tracker --smooth        서보 출력 보간 (부드럽지만 느림)
// 화면 보기: 노트북 브라우저 http://<Pi IP>:8080
// Ctrl+C -> 레이저 OFF, 서보 HOME 후 힘 풀고 종료
//
// 원리: 카메라와 레이저가 같은 틸트판에 있음(원타워)
//   -> 공을 "조준점(화면 중앙 + 레이저 오프셋)"에 오게 서보를 돌리면 레이저가 공을 가리킴
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <memory>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <netinet/in.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

// ======================= 설정 (여기 숫자만 바꾸면 됨) =======================
namespace cfg {
// --- 카메라 ---
constexpr int CAM_W = 640, CAM_H = 360;   // Module 3 = 16:9
int CAM_FPS = 60;                      // --fps. 12/15: 60 까지 처리 가능(처리 13ms), 90 은 처리가 못 따라감
// 게인·이동량·프레임 수는 모두 30fps 기준으로 튜닝됨 -> 아래 함수로 실제 fps 에 맞게 환산 (--fps 30 이면 예전과 동일)
inline double perFrame(double g30) { return 1 - std::pow(1 - g30, 30.0 / CAM_FPS); }   // 프레임당 비율 게인
inline double perStep(double s30) { return s30 * 30.0 / CAM_FPS; }                     // 프레임당 이동량[도]
inline int nFrames(int n30) { return std::max(1, static_cast<int>(std::lround(n30 * CAM_FPS / 30.0))); }
bool SWAP_RB = false;                                    // 화면 색이 빨강<->파랑 바뀌어 보이면 true (--swap-rb)
bool ROTATE180 = true;                                   // 카메라 거꾸로 장착 -> true (--no-rot 로 끔)
// imx708 초점 고정 (렌즈 위치 = 1/거리[m], 1.0 = 1m). V2 카메라면 "" 로
const char* CAM_EXTRA = "--autofocus-mode manual --lens-position 1.0";
// 색 안정화: 노출/화이트밸런스 고정 (--cam "..." 로 실행 시 지정, 비우면 자동)
//   예: --cam "--shutter 8000 --gain 6 --awb indoor"  (셔터 8ms = 빠른 공도 덜 번짐)
std::string CAM_LOCK = "";
constexpr double HFOV = 54.9, VFOV = 37.9;               // 계단 응답 실측(11/21): 팬 11.66px/도, 틸트 9.5px/도 (640x360)

// --- 공 검출 (OpenCV HSV: H 0~179, S/V 0~255) ---
// --target 으로 선택. 값은 --sample 로 재서 조정
struct HsvRange { const char* name; int h_lo, h_hi, s_lo, s_hi, v_lo, v_hi; };
constexpr HsvRange TARGETS[] = {
    {"tennis",   25, 45, 115, 255, 170, 255},   // 테니스공 노랑-연두 (기본). S 115 가 벽(S 103~117)과 공(S 130~148) 구분, V 170 은 움직이는 공(V 176~191) 살림 (12/15 사진 78장 시뮬레이션, 벽 0장)
    {"pingpong",  5, 22, 150, 255,  60, 255},   // 주황 탁구공 (S 150 이상: 나무색 제외, V 60: 그늘 허용)
};
int H_LO, H_HI, S_LO, S_HI, V_LO, V_HI;        // 실행 시 위에서 골라 채움
// 레이저 맞은 탁구공: 공 전체가 빛을 퍼뜨려 채도가 떨어지고(S 65~150), 세게 맞으면 분홍(H 168~179, 0~2)으로 바뀜 (11/21 실측)
//   바닥 반사는 대부분 S < 95 -> S 100 이상으로 구분. 레이저 켜져 있을 때만 사용 (피부 하이라이트 오검출 방지)
//   가운데 레이저 점은 하얗게 포화(S 낮음) -> 마스크 구멍은 윤곽 채우기로 메움
constexpr HsvRange LASER_LIT = {"lit", 0, 22, 100, 255, 200, 255};
constexpr int LASER_LIT_PINK_H = 168;          // H 168~179 도 허용 (분홍, 빨강 쪽으로 한 바퀴 돈 부분)
bool laserLit = false;                         // 레이저 켜짐 또는 꺼진 지 LASER_LIT_HOLD_S 이내 (pingpong 만)
constexpr double MIN_RADIUS = 6.0;     // px, 이보다 작으면 노이즈로 봄
constexpr double MAX_RING_FILL = 0.5;  // 공 바깥 고리에 같은 색이 이 비율 이상이면 공 아님
// 마스크 닫기 커널[px]: 테니스공은 흰 솔기(채도 낮음)가 공을 갈라 내접원이 절반이 됨 -> 11 로 솔기 메움 (12/15 실측 r 26->36, 실제 40)
//   ponytail: 고정 크기. 공이 아주 가까우면(r>60) 솔기도 두꺼워져 부족할 수 있음 -> 그때는 반지름 비례로
int CLOSE_K = 5;
// 테니스공: 가까우면 솔기가 15~20px 로 두꺼워져 CLOSE 11 로 안 메워짐 (12/15, r 65 공이 r 20~33 으로 검출) -> 볼록 껍질 채우기
bool HULL_FILL = false;
constexpr double ROUND_MIN = 0.8;      // 볼록 껍질 넓이 / 외접원 넓이: 이 이상이면 원(공)으로 봄 (실측 공 0.87~0.95, 손 붙은 공 0.40)
constexpr double HULL_MIN_AREA = 20;   // 이보다 작은 덩어리는 합치기 대상에서 뺌 (노이즈)
double EMA_ALPHA = 1.0;                // 중심 좌표 부드럽게 (1 = 안 씀, 30fps 기준). --ema. 칼만에는 안 들어감. 12/15: 흔들림은 연속 프레임 조건(정지 유지·레이저)으로 막고 EMA 는 끔 (예전 0.6)

// --- 서보 (calibrate 결과로 바꾸기) ---
constexpr int PAN_CH = 0, TILT_CH = 4;
constexpr double PAN_LO = 0, PAN_HI = 205, PAN_HOME = 90;   // 0 = 오른쪽 끝, 205 = 왼쪽 끝, 90 = 정면 (실측)
constexpr double TILT_LO = 15, TILT_HI = 135, TILT_HOME = 95;  // 실측 범위
int PAN_DIR = -1;                  // manual r 실측 (2026-11-20)
int TILT_DIR = +1;                 // manual r 실측 (2026-11-20)

// --- 제어 ---
constexpr double KP = 0.35;            // 오차의 몇 %를 한 프레임에 따라갈지
constexpr double KD = 0.10;            // 흔들림 줄이기
constexpr double MAX_STEP = 4.0;       // 한 프레임 최대 이동[도]
constexpr double DEADBAND_PX = 3.0;    // (예전 방식, 지금은 아래 HOLD 사용)
// 정지 유지(히스테리시스): 서보 1칸(PCA 1tick ≈ 0.46° ≈ 5px)보다 작은 오차를 쫓으면 계속 덜덜거림
//   -> 오차가 HOLD_IN 안으로 들어오면 "정지", HOLD_OUT 밖으로 HOLD_FRAMES 연속 나가야 다시 움직임
constexpr double HOLD_IN_PX = 5.0;
constexpr double HOLD_OUT_PX = 10.0;
constexpr int HOLD_FRAMES = 2;
constexpr double LOST_HOLD_S = 1.5;    // 공 놓치면 이 시간 동안 제자리
constexpr double RETURN_STEP = 0.5;    // 그 뒤 HOME으로 복귀 속도[도/프레임]
// --- 예측 (칼만 필터 속도 피드포워드) --- --predict 로 켬. 기본은 P 제어
//   구조: 서보각 += P항(오차) + KFF * (칼만이 추정한 공 각속도) * 프레임간격
//   P 루프는 그대로 -> 예측이 틀려도 최악은 P 성능. 맞으면 움직이는 공 뒤처짐 감소
// 계단 응답 실측(2026-11-21, --stepresp): 명령 후 약 60ms 동안 반응 없음 -> 이후 시간상수 약 20ms로 도착 (5도 이상 계단 중앙값)
double CAM_LATENCY = 0.10;              // 촬영 -> 프레임 도착 지연[s] (11/21 로그: 화면 속 서보 위치가 명령보다 약 0.11s 늦음, 0.06이면 서보 자기 움직임을 공 속도로 착각해 1.5Hz 흔들림)
double SERVO_TAU = 0.02;               // 서보 1차 지연 시간상수[s] (명령 각도를 실제 각도가 따라가는 속도)
constexpr double KF_ACC = 150.0;       // 공 가속도 표준편차[도/s^2] (클수록 방향 전환에 빨리 반응, 대신 흔들림)
constexpr double KF_MEAS = 0.6;        // 측정 오차 표준편차[도]
constexpr double KF_VMAX = 200.0;      // 추정 속도 상한[도/s]
constexpr int KF_MIN_UPDATES = 8;      // 연속 측정이 이 횟수 이상일 때만 속도 예측 사용
constexpr double PRED_ON_SPEED = 12.0;  // 공 속도가 이보다 빠르면 예측 켬 (멈춘 공은 P가 더 정확: 실측 5.2 vs 7.4px)
constexpr double PRED_OFF_SPEED = 6.0;  // 이보다 느려지면 예측 끔 (켜고 끄는 기준을 다르게 -> 경계에서 깜빡이지 않게)
constexpr double INNOV_GATE = 8.0;     // 칼만 예측과 측정 차이가 이 각도[도] 넘으면 이상값으로 보고 무시 (3번 연속이면 재시작)
constexpr double SIZE_JUMP = 2.0;      // 추적 중 반지름이 이 배율 이상 바뀐 후보는 계속 거부
constexpr int REJECT_MAX = 5;          // 크기/위치가 안 맞는 후보를 최대 몇 프레임까지 무시할지
double KFF = 0.625;                     // 속도 피드포워드 비율 (0 = P와 동일, 1 = 추정 속도 그대로)  12/15: 0.75 는 방향 바꿀 때 지나침 16%, 0.625 는 6% (25~50°/s 오차 16->20px 대신 정지·느린 공 정확)
int PRED_MODE = 1;                     // 1 = 스미스 예측(절대각 오차), 2 = 속도 피드포워드
double KS = 0.35;                      // 스미스 예측 게인 (프레임당 비율)
constexpr double FF_MAX_STEP = 3.0;    // 피드포워드 한 프레임 최대[도]
constexpr double LOST_PREDICT_S = 0.15;// 공을 놓쳐도 이 시간 동안만 속도로 따라감 (그 뒤 제자리)
constexpr double LOST_KEEP_S = 0.5;    // 이 시간 안에 다시 보이면 같은 공으로 보고 필터 유지
constexpr int ACQUIRE_FRAMES = 3;      // 처음 잡을 때 같은 자리에서 연속 몇 프레임 보여야 추적 시작 (순간 오검출 무시)
constexpr double GATE_PX = 80.0;       // 예측 위치에서 이 거리 안의 후보만 공으로 인정 (다른 물체로 튀는 것 방지)
constexpr double SMOOTH_TAU = 0.06;    // (--smooth 일 때만) 서보 출력 부드럽게 (목표까지 따라가는 시간상수[s], 클수록 부드럽고 느림)
constexpr double SMOOTH_VMAX = 400.0;  // 서보 최대 속도[도/s]

// --- 레이저 ---
constexpr int LASER_GPIO = 17;
// 레이저 점 위치 = 화면 중앙 + (AIM_OFF + AIM_K * 공 반지름px)
//   카메라-레이저 간격 때문에 가까울수록(공이 클수록) 점이 더 벌어짐 -> 반지름에 비례 보정
//   manual 모드 c/f 키로 측정하면 aim_offset.txt 에 저장되고 다음 실행부터 자동 사용
// 삼각측량: 레이저 점 = 중앙 + 각도 어긋남(OFF) + f*b/거리 (b = 카메라-레이저 간격). 거리 = f*공반지름mm/r 이므로
//   f*b/거리 = (b/공반지름mm)*r -> K 가 공 크기마다 다름. aim_offset.txt 의 K 는 탁구공(20mm) 기준 -> r 을 탁구공 기준으로 환산(rEq)
constexpr double AIM_REF_R_MM = 20.0;
double BALL_R_MM = 20.0;               // target 별 실제 반지름[mm]: pingpong 20, tennis 33.5
inline double rEq(double r) { return r * AIM_REF_R_MM / BALL_R_MM; }
inline double distCm(double r) {       // 공 거리[cm] = 초점거리[px] * 반지름[mm] / r[px] / 10
    return r > 0 ? CAM_W / 2.0 / std::tan(HFOV / 2 * CV_PI / 180) * BALL_R_MM / r / 10.0 : 0;
}
double AIM_OFF_X = 18.0, AIM_K_X = 0.0;
double AIM_OFF_Y = 11.0, AIM_K_Y = 0.0;
const char* AIM_FILE = "aim_offset.txt";
// 레이저 ON/OFF 기준 = 공 반지름 비례 (12/15): 고정 15/35px 이면 먼 공(r 13)에서 공 밖을 비춘 채 켜짐
//   ON: 오차 < max(LASER_ON_R * r, HOLD_OUT_PX)  (정지 유지로 공이 10px 까지 벗어나 멈출 수 있어 바닥값)
//   OFF: 오차 > max(LASER_OFF_R * r, ON + LASER_GAP_PX)
constexpr double LASER_ON_R = 0.5;
constexpr double LASER_OFF_R = 1.0;
constexpr double LASER_GAP_PX = 5.0;
constexpr int LASER_ON_FRAMES = 3;     // 연속 몇 프레임 조준돼야 ON (30fps 기준)
constexpr int LASER_OFF_FRAMES = 2;    // 연속 몇 프레임 벗어나야 OFF (30fps 기준, 12/15: EMA 대신 이걸로 깜빡임 방지)
constexpr double LASER_LOST_S = 0.3;   // 공을 이 시간 이상 놓쳐야 OFF (레이저 점 때문에 잠깐 놓치는 것 무시)
constexpr double LASER_LIT_HOLD_S = 0.25; // 레이저 꺼진 뒤에도 이 시간 동안 "맞은 공" 색 허용 (카메라 지연 ~0.1s)
constexpr int SPOT_AFTER_FRAMES = 4;   // 레이저 켜진 뒤 이 프레임부터 레이저 점 위치 측정 (그 전 프레임은 레이저 켜지기 전 화면)
constexpr int SPOT_MIN_V = 230;        // 공 안에서 이 밝기 이상 픽셀의 중심 = 레이저 점 (테니스공은 털이 빛을 흩어 점이 ~248, 12/15)

// --- 화면 스트림 ---
constexpr int HTTP_PORT = 8080;
}  // namespace cfg
// ============================================================================

static std::atomic<bool> g_stop{false};
static void onSignal(int) { g_stop = true; }

using Clock = std::chrono::steady_clock;
static double secSince(Clock::time_point t) {
    return std::chrono::duration<double>(Clock::now() - t).count();
}

// ---------------- PCA9685 / Servo (test_two.cpp와 동일) ----------------
class PCA9685 {
public:
    explicit PCA9685(const char* dev = "/dev/i2c-1", int addr = 0x40) {
        fd_ = open(dev, O_RDWR);
        if (fd_ < 0) throw std::runtime_error(std::string("open 실패: ") + dev);
        if (ioctl(fd_, I2C_SLAVE, addr) < 0) throw std::runtime_error("I2C 주소 설정 실패");
    }
    ~PCA9685() { if (fd_ >= 0) close(fd_); }
    void begin(double freq_hz = 50.0) {
        int prescale = static_cast<int>(25000000.0 / (4096.0 * freq_hz) + 0.5) - 1;
        write8(MODE1, 0x10);
        write8(PRESCALE, static_cast<uint8_t>(prescale));
        write8(MODE2, 0x04);
        write8(MODE1, 0x20);
        std::this_thread::sleep_for(std::chrono::microseconds(500));
        write8(MODE1, 0xA0);
        period_us_ = 1e6 / freq_hz;
    }
    void setPulseUs(int ch, double us) {
        int off = static_cast<int>(us * 4096.0 / period_us_ + 0.5);
        if (off < 0) off = 0;
        if (off > 4095) off = 4095;
        uint8_t buf[5] = {static_cast<uint8_t>(LED0_ON_L + 4 * ch), 0, 0,
                          static_cast<uint8_t>(off & 0xFF), static_cast<uint8_t>(off >> 8)};
        writeBuf(buf, 5);
    }
    void release(int ch) {
        uint8_t buf[5] = {static_cast<uint8_t>(LED0_ON_L + 4 * ch), 0, 0, 0, 0x10};
        writeBuf(buf, 5);
    }

private:
    static constexpr uint8_t MODE1 = 0x00, MODE2 = 0x01, LED0_ON_L = 0x06, PRESCALE = 0xFE;
    int fd_ = -1;
    double period_us_ = 20000.0;
    void write8(uint8_t reg, uint8_t val) { uint8_t b[2] = {reg, val}; writeBuf(b, 2); }
    void writeBuf(const uint8_t* buf, size_t n) {
        if (::write(fd_, buf, n) != static_cast<ssize_t>(n))
            throw std::runtime_error("I2C 쓰기 실패 (배선/전원 확인)");
    }
};

class Servo {
public:
    // pca == nullptr 이면 각도만 기억하고 출력 안 함 (--no-servo)
    Servo(PCA9685* pca, int ch, double lo, double hi, double min_us = 500, double max_us = 2400)
        : pca_(pca), ch_(ch), lo_(lo), hi_(hi), min_us_(min_us), max_us_(max_us) {}

    // 목표 각도 설정. smooth 모드면 모션 스레드가 50Hz로 부드럽게 따라감, 아니면 즉시 출력
    void angle(double deg) {
        deg = std::clamp(deg, lo_, hi_);
        std::lock_guard<std::mutex> lk(m_);
        target_ = deg;
        if (!smooth_) { out_ = deg; write(deg); }
    }
    double current() const { std::lock_guard<std::mutex> lk(m_); return target_; }   // 목표 각도
    double output() const { std::lock_guard<std::mutex> lk(m_); return out_; }        // 실제 출력 중인 각도

    void setSmooth(bool on) { std::lock_guard<std::mutex> lk(m_); smooth_ = on; }
    // 모션 스레드에서 20ms마다 호출: 1차 지연 + 최대 속도 제한
    void update(double dt) {
        std::lock_guard<std::mutex> lk(m_);
        if (!smooth_) return;
        double err = target_ - out_;
        double step = err * std::min(1.0, dt / cfg::SMOOTH_TAU);
        double vmax = cfg::SMOOTH_VMAX * dt;
        out_ += std::clamp(step, -vmax, vmax);
        write(out_);
    }
    void release() { if (pca_) pca_->release(ch_); }

private:
    PCA9685* pca_;
    int ch_;
    double lo_, hi_, min_us_, max_us_;
    mutable std::mutex m_;
    bool smooth_ = false;
    double target_ = 90.0, out_ = 90.0, sent_ = -999.0;
    void write(double deg) {
        if (std::fabs(deg - sent_) < 0.05) return;   // 변화 없으면 I2C 생략
        sent_ = deg;
        if (pca_) pca_->setPulseUs(ch_, min_us_ + (max_us_ - min_us_) * deg / 180.0);
    }
};

// 두 서보를 50Hz(서보 PWM 주기)로 부드럽게 움직이는 스레드
class Motion {
public:
    Motion(Servo& a, Servo& b) : a_(a), b_(b) {}
    void start() {
        a_.setSmooth(true);
        b_.setSmooth(true);
        run_ = true;
        th_ = std::thread([this] {
            auto next = Clock::now();
            while (run_) {
                a_.update(0.02);
                b_.update(0.02);
                next += std::chrono::milliseconds(20);
                std::this_thread::sleep_until(next);
            }
        });
    }
    void stop() {
        run_ = false;
        if (th_.joinable()) th_.join();
        a_.setSmooth(false);
        b_.setSmooth(false);
    }
    ~Motion() { stop(); }

private:
    Servo &a_, &b_;
    std::thread th_;
    std::atomic<bool> run_{false};
};

// ---------------- 레이저 GPIO (/dev/gpiomem 직접 접근, Pi 4) ----------------
class Laser {
public:
    explicit Laser(int pin) : pin_(pin) {
        int fd = open("/dev/gpiomem", O_RDWR | O_SYNC);
        if (fd < 0) throw std::runtime_error("/dev/gpiomem 열기 실패");
        void* m = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        close(fd);
        if (m == MAP_FAILED) throw std::runtime_error("gpiomem mmap 실패");
        g_ = static_cast<volatile uint32_t*>(m);
        int reg = pin_ / 10, sh = (pin_ % 10) * 3;
        g_[reg] = (g_[reg] & ~(7u << sh)) | (1u << sh);   // 출력 모드
        set(false);
    }
    ~Laser() {
        if (g_) { set(false); munmap(const_cast<uint32_t*>(g_), 4096); }
    }
    void set(bool on) {
        if (on) g_[7] = 1u << pin_;    // GPSET0
        else    g_[10] = 1u << pin_;   // GPCLR0
        on_ = on;
    }
    bool on() const { return on_; }

private:
    int pin_;
    volatile uint32_t* g_ = nullptr;
    bool on_ = false;
};

// ---------------- 카메라: rpicam-vid MJPEG 파이프, 최신 프레임만 유지 ----------------
class Camera {
public:
    void start() {
        std::string cmd = "exec rpicam-vid -t 0 -n --codec mjpeg -q 80 --flush";
        cmd += " --width " + std::to_string(cfg::CAM_W) + " --height " + std::to_string(cfg::CAM_H);
        cmd += " --framerate " + std::to_string(cfg::CAM_FPS);
        if (cfg::ROTATE180) cmd += " --rotation 180";
        cmd += std::string(" ") + cfg::CAM_EXTRA;
        if (!cfg::CAM_LOCK.empty()) cmd += " " + cfg::CAM_LOCK;
        cmd += " -o -";

        int fds[2];
        if (pipe(fds) < 0) throw std::runtime_error("pipe 실패");
        pid_ = fork();
        if (pid_ == 0) {
            dup2(fds[1], 1);
            int lg = open("/tmp/rpicam.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
            if (lg >= 0) dup2(lg, 2);
            close(fds[0]);
            close(fds[1]);
            execl("/bin/sh", "sh", "-c", cmd.c_str(), static_cast<char*>(nullptr));
            _exit(127);
        }
        close(fds[1]);
        fd_ = fds[0];
        th_ = std::thread([this] { readLoop(); });
    }
    void stop() {
        if (pid_ > 0) { kill(pid_, SIGTERM); waitpid(pid_, nullptr, 0); pid_ = -1; }
        if (th_.joinable()) th_.join();
        if (fd_ >= 0) { close(fd_); fd_ = -1; }
    }
    // 새 프레임 올 때까지 대기 (timeout이면 false)
    bool waitFrame(std::vector<uchar>& out, uint64_t& seen, double timeout_s, Clock::time_point* t = nullptr) {
        std::unique_lock<std::mutex> lk(m_);
        if (!cv_.wait_for(lk, std::chrono::duration<double>(timeout_s),
                          [&] { return seq_ != seen || g_stop || eof_; }))
            return false;
        if (seq_ == seen) return false;
        out = latest_;
        seen = seq_;
        if (t) *t = latestT_;
        return true;
    }
    bool eof() const { return eof_; }

private:
    int fd_ = -1;
    pid_t pid_ = -1;
    std::thread th_;
    std::mutex m_;
    std::condition_variable cv_;
    std::vector<uchar> latest_;
    Clock::time_point latestT_;   // 프레임 도착 시각
    uint64_t seq_ = 0;
    std::atomic<bool> eof_{false};

    void readLoop() {
        std::vector<uchar> buf;
        buf.reserve(1 << 20);
        std::vector<uchar> chunk(1 << 16);
        while (true) {
            ssize_t n = read(fd_, chunk.data(), chunk.size());
            if (n <= 0) break;
            buf.insert(buf.end(), chunk.begin(), chunk.begin() + n);
            // JPEG 한 장 = FFD8 ... FFD9
            size_t consumed = 0;
            while (true) {
                size_t s = find(buf, consumed, 0xD8);
                if (s == npos) break;
                size_t e = find(buf, s + 2, 0xD9);
                if (e == npos) { consumed = s; break; }
                {
                    std::lock_guard<std::mutex> lk(m_);
                    latest_.assign(buf.begin() + s, buf.begin() + e + 2);
                    latestT_ = Clock::now();
                    ++seq_;
                }
                cv_.notify_all();
                consumed = e + 2;
            }
            buf.erase(buf.begin(), buf.begin() + consumed);
            if (buf.size() > (8u << 20)) buf.clear();   // 비정상 데이터 보호
        }
        eof_ = true;
        cv_.notify_all();
    }
    static constexpr size_t npos = static_cast<size_t>(-1);
    static size_t find(const std::vector<uchar>& b, size_t from, uchar marker) {
        for (size_t i = from; i + 1 < b.size(); ++i)
            if (b[i] == 0xFF && b[i + 1] == marker) return i;
        return npos;
    }
};

// ---------------- 브라우저 스트림 (MJPEG over HTTP, 1명) ----------------
class Streamer {
public:
    std::atomic<bool> client{false};
    void start(int port) { th_ = std::thread([this, port] { loop(port); }); }
    void join() { if (th_.joinable()) th_.join(); }
    void push(const std::vector<uchar>& jpg) {
        std::lock_guard<std::mutex> lk(m_);
        jpg_ = jpg;
        ++seq_;
    }

private:
    std::thread th_;
    std::mutex m_;
    std::vector<uchar> jpg_;
    uint64_t seq_ = 0;

    static bool sendAll(int fd, const void* p, size_t n) {
        const char* c = static_cast<const char*>(p);
        while (n > 0) {
            ssize_t k = send(fd, c, n, MSG_NOSIGNAL);
            if (k <= 0) return false;
            c += k;
            n -= static_cast<size_t>(k);
        }
        return true;
    }
    void loop(int port) {
        int s = socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        timeval tv{1, 0};
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);   // accept 1초마다 깨어남
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = INADDR_ANY;
        a.sin_port = htons(port);
        if (bind(s, reinterpret_cast<sockaddr*>(&a), sizeof a) < 0 || listen(s, 1) < 0) {
            std::fprintf(stderr, "[stream] 포트 %d 사용 불가 - 스트림 없이 진행\n", port);
            close(s);
            return;
        }
        while (!g_stop) {
            int c = accept(s, nullptr, nullptr);
            if (c < 0) continue;
            char req[1024];
            recv(c, req, sizeof req, 0);
            const char* hdr =
                "HTTP/1.0 200 OK\r\nCache-Control: no-cache\r\n"
                "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
            client = sendAll(c, hdr, std::strlen(hdr));
            uint64_t seen = 0;
            while (client && !g_stop) {
                std::vector<uchar> f;
                {
                    std::lock_guard<std::mutex> lk(m_);
                    if (seq_ != seen) { f = jpg_; seen = seq_; }
                }
                if (!f.empty()) {
                    char h[128];
                    int n = std::snprintf(h, sizeof h,
                        "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n", f.size());
                    if (!sendAll(c, h, n) || !sendAll(c, f.data(), f.size()) || !sendAll(c, "\r\n", 2))
                        client = false;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
            }
            client = false;
            close(c);
        }
        close(s);
    }
};

// ---------------- 공 검출 ----------------
struct Detection {
    bool found = false;
    cv::Point2f c;
    float r = 0;
};

// 원 맞추기 (최소제곱, Kasa 방식): 점들에 가장 잘 맞는 원의 중심/반지름
static bool fitCircleLS(const std::vector<cv::Point2f>& p, cv::Point2f& c, float& r) {
    if (p.size() < 3) return false;
    double sx = 0, sy = 0;
    for (auto& q : p) { sx += q.x; sy += q.y; }
    double mx = sx / p.size(), my = sy / p.size();
    double suu = 0, svv = 0, suv = 0, suuu = 0, svvv = 0, suvv = 0, svuu = 0;
    for (auto& q : p) {
        double u = q.x - mx, v = q.y - my;
        suu += u * u; svv += v * v; suv += u * v;
        suuu += u * u * u; svvv += v * v * v; suvv += u * v * v; svuu += v * u * u;
    }
    double det = suu * svv - suv * suv;
    if (std::fabs(det) < 1e-9) return false;
    double b1 = 0.5 * (suuu + suvv), b2 = 0.5 * (svvv + svuu);
    double uc = (b1 * svv - b2 * suv) / det, vc = (suu * b2 - suv * b1) / det;
    c = cv::Point2f(static_cast<float>(uc + mx), static_cast<float>(vc + my));
    r = static_cast<float>(std::sqrt(uc * uc + vc * vc + (suu + svv) / p.size()));
    return true;
}

// 중심 보정: 거리 변환은 "마스크 안에 들어가는 원"이라 공 일부가 그늘/반사로 빠지면 중심이 치우침
//  -> 공 외곽선 중 진짜 원호(arc)인 점들만 골라(RANSAC) 원을 다시 맞춤
//  -> 그늘 때문에 생긴 직선 경계, 반사 꼬리는 원에 안 맞으니 자동으로 제외
static void refineCircle(const cv::Mat& mask, Detection& d) {
    const float R0 = d.r;
    int x0 = std::max(0, cvRound(d.c.x - 2.4f * R0)), y0 = std::max(0, cvRound(d.c.y - 2.4f * R0));
    int x1 = std::min(mask.cols, cvRound(d.c.x + 2.4f * R0)), y1 = std::min(mask.rows, cvRound(d.c.y + 2.4f * R0));
    if (x1 - x0 < 8 || y1 - y0 < 8) return;
    cv::Mat roi = mask(cv::Rect(x0, y0, x1 - x0, y1 - y0)).clone();
    std::vector<std::vector<cv::Point>> cs;
    cv::findContours(roi, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    std::vector<cv::Point2f> pts;
    for (auto& c : cs)
        for (auto& q : c) {
            cv::Point2f g(static_cast<float>(q.x + x0), static_cast<float>(q.y + y0));
            if (g.x <= 1 || g.y <= 1 || g.x >= mask.cols - 2 || g.y >= mask.rows - 2) continue;   // 화면 테두리
            if (q.x <= 0 || q.y <= 0 || q.x >= roi.cols - 1 || q.y >= roi.rows - 1) continue;      // ROI 테두리
            float dd = static_cast<float>(cv::norm(g - d.c));
            if (dd > 0.6f * R0 && dd < 2.3f * R0) pts.push_back(g);
        }
    if (pts.size() < 12) return;
    // RANSAC: 점 3개로 원 -> 그 원에 맞는 점 수가 가장 많은 원 선택
    uint32_t seed = 12345;
    auto rnd = [&](size_t n) { seed = seed * 1664525u + 1013904223u; return static_cast<size_t>((seed >> 8) % n); };
    std::vector<cv::Point2f> best;
    for (int it = 0; it < 100; ++it) {
        std::vector<cv::Point2f> s3 = {pts[rnd(pts.size())], pts[rnd(pts.size())], pts[rnd(pts.size())]};
        cv::Point2f c; float r;
        if (!fitCircleLS(s3, c, r)) continue;
        if (r < 0.9f * R0 || r > 2.0f * R0 || cv::norm(c - d.c) > 1.1 * R0 || cv::norm(c - d.c) > r - 0.8 * R0) continue;
        std::vector<cv::Point2f> in;
        for (auto& q : pts) if (std::fabs(cv::norm(q - c) - r) < 1.5) in.push_back(q);
        if (in.size() > best.size()) best.swap(in);
    }
    if (best.size() < std::max<size_t>(12, pts.size() * 35 / 100)) return;   // 원호가 충분치 않으면 원래 값 유지
    cv::Point2f c; float r;
    if (!fitCircleLS(best, c, r)) return;
    if (r < 0.9f * R0 || r > 2.0f * R0 || cv::norm(c - d.c) > 1.1 * R0) return;
    d.c = c;
    d.r = r;
}

// 후보를 최대 3개까지 반환 (큰 원부터)
static std::vector<Detection> detectCandidates(const cv::Mat& bgr, cv::Mat& mask) {
    cv::Mat blur, hsv;
    cv::GaussianBlur(bgr, blur, cv::Size(5, 5), 0);
    cv::cvtColor(blur, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(cfg::H_LO, cfg::S_LO, cfg::V_LO),
                cv::Scalar(cfg::H_HI, cfg::S_HI, cfg::V_HI), mask);
    if (cfg::laserLit) {
        const auto& L = cfg::LASER_LIT;
        cv::Mat lit, pink;
        cv::inRange(hsv, cv::Scalar(L.h_lo, L.s_lo, L.v_lo), cv::Scalar(L.h_hi, L.s_hi, L.v_hi), lit);
        cv::inRange(hsv, cv::Scalar(cfg::LASER_LIT_PINK_H, L.s_lo, L.v_lo), cv::Scalar(179, L.s_hi, L.v_hi), pink);
        mask |= lit | pink;
        std::vector<std::vector<cv::Point>> cs;   // 레이저 점 구멍 채우기
        cv::findContours(mask.clone(), cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::drawContours(mask, cs, -1, 255, cv::FILLED);
    }
    static const cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, k);
    static const cv::Mat kc = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(cfg::CLOSE_K, cfg::CLOSE_K));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kc);
    if (cfg::HULL_FILL) {
        // 테니스공 솔기 대책 (12/15): 솔기가 공을 조각내면(초승달 + 큰 조각) 추적이 작은 조각에 붙어 조준이 틀어짐
        //   1) 두 조각을 합친 볼록 껍질이 원에 가까우면(껍질 넓이 / 외접원 넓이 >= ROUND_MIN) 같은 공으로 보고 합침
        //   2) 원에 가까운 덩어리는 외접원으로 채움 (테두리를 지나는 솔기로 잘린 부분까지 복원)
        //   3) 원이 아니면(손이 붙은 공, 벽 조각 등) 볼록 껍질만 채움
        auto roundness = [](const std::vector<cv::Point>& h, cv::Point2f& c, float& R) {
            cv::minEnclosingCircle(h, c, R);
            return cv::contourArea(h) / (CV_PI * R * R + 1e-9);
        };
        std::vector<std::vector<cv::Point>> cs, hs;
        cv::findContours(mask.clone(), cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (auto& c : cs) {
            if (cv::contourArea(c) < cfg::HULL_MIN_AREA) continue;
            hs.emplace_back();
            cv::convexHull(c, hs.back());
        }
        cv::Point2f c;
        float R;
        for (bool merged = true; merged;) {   // ponytail: O(n^2) 반복, 덩어리 수십 개까지는 무시할 만함
            merged = false;
            for (size_t i = 0; i < hs.size() && !merged; ++i)
                for (size_t j = i + 1; j < hs.size() && !merged; ++j) {
                    std::vector<cv::Point> pts = hs[i], u;
                    pts.insert(pts.end(), hs[j].begin(), hs[j].end());
                    cv::convexHull(pts, u);
                    if (roundness(u, c, R) >= cfg::ROUND_MIN) { hs[i] = u; hs.erase(hs.begin() + j); merged = true; }
                }
        }
        for (auto& h : hs) {
            if (roundness(h, c, R) >= cfg::ROUND_MIN) cv::circle(mask, c, cvRound(R), 255, cv::FILLED);
            else cv::fillConvexPoly(mask, h, 255);
        }
    }

    // 거리 변환: 각 흰 픽셀에서 가장 가까운 검은 픽셀까지 거리
    //  -> 최댓값 위치 = 마스크 안에 들어가는 가장 큰 원의 중심, 값 = 반지름
    //  -> 공에 바닥 반사/그림자/비슷한 색이 붙어 모양이 찌그러져도 공 부분만 정확히 잡음
    cv::Mat dist;
    cv::distanceTransform(mask, dist, cv::DIST_L2, 3);
    std::vector<Detection> out;
    for (int tries = 0; tries < 5 && out.size() < 3; ++tries) {   // 후보를 지워가며 다음 후보
        double maxV;
        cv::Point maxP;
        cv::minMaxLoc(dist, nullptr, &maxV, nullptr, &maxP);
        if (maxV < cfg::MIN_RADIUS) break;
        float r = static_cast<float>(maxV) + 1.0f;   // 경계 픽셀 보정
        // 원 바깥 고리(1.2r~1.5r)에 같은 색이 많으면 공이 아니라 큰 판/벽
        int ringIn = 0, ringAll = 0, ringTotal = 0;
        for (int i = 0; i < 48; ++i) {
            double a = i * CV_PI / 24;
            for (double f : {1.2, 1.35, 1.5}) {
                int x = cvRound(maxP.x + f * r * std::cos(a)), y = cvRound(maxP.y + f * r * std::sin(a));
                ++ringTotal;
                if (x < 0 || y < 0 || x >= mask.cols || y >= mask.rows) continue;
                ++ringAll;
                if (mask.at<uchar>(y, x)) ++ringIn;
            }
        }
        // 화면 가장자리에 걸쳐 고리 대부분이 화면 밖이면 판단 불가 -> 버림 (가장자리 오검출 방지)
        if (ringAll >= 0.6 * ringTotal && ringIn < cfg::MAX_RING_FILL * ringAll) out.push_back({true, cv::Point2f(maxP), r});
        cv::circle(dist, maxP, cvRound(r * 1.5), cv::Scalar(0), -1);   // 이 후보 제외
    }
    for (auto& d : out) refineCircle(mask, d);   // 그늘/반사로 치우친 중심 보정
    return out;
}
static Detection detectBall(const cv::Mat& bgr, cv::Mat& mask) {
    auto c = detectCandidates(bgr, mask);
    return c.empty() ? Detection{} : c.front();
}

// ---------------- 칼만 필터 (등속 모델, 축 하나) ----------------
// 상태: 각도 x[도], 각속도 v[도/s]. 측정: 각도
struct Kalman1D {
    bool init = false;
    int n = 0;   // 연속 측정 횟수
    double t = 0, x = 0, v = 0;
    double P00 = 0, P01 = 0, P11 = 0;
    void reset(double z, double tz) {
        init = true; n = 1; t = tz; x = z; v = 0;
        P00 = cfg::KF_MEAS * cfg::KF_MEAS; P01 = 0; P11 = 100.0 * 100.0;
    }
    void update(double z, double tz) {
        double dt = std::clamp(tz - t, 1e-3, 0.2);
        // 예측
        x += v * dt;
        double q = cfg::KF_ACC * cfg::KF_ACC;
        double dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
        double n00 = P00 + dt * (2 * P01 + dt * P11) + q * dt4 / 4;
        double n01 = P01 + dt * P11 + q * dt3 / 2;
        double n11 = P11 + q * dt2;
        // 보정
        double r = cfg::KF_MEAS * cfg::KF_MEAS;
        double S = n00 + r, K0 = n00 / S, K1 = n01 / S, y = z - x;
        x += K0 * y;
        v += K1 * y;
        v = std::clamp(v, -cfg::KF_VMAX, cfg::KF_VMAX);
        P00 = (1 - K0) * n00;
        P01 = (1 - K0) * n01;
        P11 = n11 - K1 * n01;
        t = tz;
        ++n;
    }
    double at(double tq) const { return x + v * (tq - t); }   // tq 시각의 예상 각도
    // 제어용: 측정이 충분할 때만 속도 사용, 외삽 시간은 maxAhead 로 제한
    double aim(double tq, double maxAhead) const {
        if (n < cfg::nFrames(cfg::KF_MIN_UPDATES)) return x;
        return x + v * std::min(tq - t, maxAhead);
    }
};

// 서보 명령 기록 + 실제 각도 모델 (명령을 1차 지연으로 따라감)
//   -> 촬영 순간 카메라가 실제로 어디를 보고 있었는지 계산
struct AngleHistory {
    struct E { double t, pan, tilt, cmdPan, cmdTilt; };   // pan/tilt = 모델상 실제 각도
    std::vector<E> h;
    void push(double t, double cp, double ct) {
        if (h.empty()) { h.push_back({t, cp, ct, cp, ct}); return; }
        const E& p = h.back();
        double a = 1.0 - std::exp(-std::max(0.0, t - p.t) / cfg::SERVO_TAU);
        h.push_back({t, p.pan + (p.cmdPan - p.pan) * a, p.tilt + (p.cmdTilt - p.tilt) * a, cp, ct});
        if (h.size() > 300) h.erase(h.begin(), h.begin() + 150);
    }
    E at(double t) const {
        if (h.empty()) return {t, cfg::PAN_HOME, cfg::TILT_HOME, cfg::PAN_HOME, cfg::TILT_HOME};
        if (t <= h.front().t) return h.front();
        for (size_t i = h.size() - 1; i > 0; --i) {
            const E& p = h[i - 1];
            if (p.t <= t) {   // p 시점부터 명령 p.cmd 를 따라가는 중
                double a = 1.0 - std::exp(-(t - p.t) / cfg::SERVO_TAU);
                return {t, p.pan + (p.cmdPan - p.pan) * a, p.tilt + (p.cmdTilt - p.tilt) * a, p.cmdPan, p.cmdTilt};
            }
        }
        return h.front();
    }
};

// ---------------- 키보드 (manual 모드) ----------------
class RawKeys {
public:
    RawKeys() {
        tcgetattr(0, &old_);
        termios t = old_;
        t.c_lflag &= ~(ICANON | ECHO);
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 0;
        tcsetattr(0, TCSANOW, &t);
        fl_ = fcntl(0, F_GETFL);
        fcntl(0, F_SETFL, fl_ | O_NONBLOCK);
    }
    ~RawKeys() { fcntl(0, F_SETFL, fl_); tcsetattr(0, TCSANOW, &old_); }
    int get() { unsigned char c; return read(0, &c, 1) == 1 ? c : -1; }
private:
    termios old_;
    int fl_ = 0;
};

static double clampStep(double v) { const double m = cfg::perStep(cfg::MAX_STEP); return std::clamp(v, -m, m); }

// 레이저 오프셋 직선 맞춤: 기록 (r, offX, offY) -> (OFF_X, K_X, OFF_Y, K_Y), off = OFF + K*r
//   공 크기(거리)가 거의 같은 기록뿐이면 K = 0 (고정 오프셋)
static cv::Vec4d fitAim(const std::vector<cv::Vec3d>& s) {
    double n = s.size(), mr = 0, mx = 0, my = 0;
    for (auto& v : s) { mr += v[0]; mx += v[1]; my += v[2]; }
    mr /= n; mx /= n; my /= n;
    double srr = 0, srx = 0, sry = 0;
    for (auto& v : s) {
        srr += (v[0] - mr) * (v[0] - mr);
        srx += (v[0] - mr) * (v[1] - mx);
        sry += (v[0] - mr) * (v[2] - my);
    }
    double kx = 0, ky = 0;
    if (s.size() >= 2 && srr > 4.0) { kx = srx / srr; ky = sry / srr; }
    return {mx - kx * mr, kx, my - ky * mr, ky};
}

int main(int argc, char** argv) {
    bool useLaser = false, useServo = true, sample = false, dirCheck = false, manual = false;
    bool predict = false, smoothOn = false, stepResp = false;
    std::string logPath, target = "tennis";
    int vLoArg = -1;   // --v-lo: 밝기 하한 덮어쓰기 (조명 바뀌면 빌드 없이 조정)
    {
        std::ifstream f(cfg::AIM_FILE);
        double a, b, c, e;
        if (f >> a >> b >> c >> e) {
            cfg::AIM_OFF_X = a; cfg::AIM_K_X = b; cfg::AIM_OFF_Y = c; cfg::AIM_K_Y = e;
        }
    }
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--laser") useLaser = true;
        else if (a == "--no-servo") useServo = false;
        else if (a == "--sample") sample = true;
        else if (a == "--log" && i + 1 < argc) logPath = argv[++i];
        else if (a == "--target" && i + 1 < argc) target = argv[++i];
        else if (a == "--pan-rev") cfg::PAN_DIR = -cfg::PAN_DIR;
        else if (a == "--tilt-rev") cfg::TILT_DIR = -cfg::TILT_DIR;
        else if (a == "--no-rot") cfg::ROTATE180 = false;
        else if (a == "--swap-rb") cfg::SWAP_RB = true;
        else if (a == "--dircheck") dirCheck = true;
        else if (a == "--manual") manual = true;
        else if (a == "--nopredict") predict = false;
        else if (a == "--predict") predict = true;
        else if (a == "--stepresp") stepResp = true;
        else if (a == "--lat" && i + 1 < argc) cfg::CAM_LATENCY = std::atof(argv[++i]);
        else if (a == "--tau" && i + 1 < argc) cfg::SERVO_TAU = std::atof(argv[++i]);
        else if (a == "--kff" && i + 1 < argc) cfg::KFF = std::atof(argv[++i]);
        else if (a == "--ks" && i + 1 < argc) cfg::KS = std::atof(argv[++i]);
        else if (a == "--pmode" && i + 1 < argc) cfg::PRED_MODE = std::atoi(argv[++i]);
        else if (a == "--smooth") smoothOn = true;
        else if (a == "--cam" && i + 1 < argc) cfg::CAM_LOCK = argv[++i];
        else if (a == "--ema" && i + 1 < argc) cfg::EMA_ALPHA = std::atof(argv[++i]);
        else if (a == "--fps" && i + 1 < argc) cfg::CAM_FPS = std::clamp(std::atoi(argv[++i]), 10, 120);
        else if (a == "--v-lo" && i + 1 < argc) vLoArg = std::atoi(argv[++i]);
        else if (a == "--off-x" && i + 1 < argc) { cfg::AIM_OFF_X = std::atof(argv[++i]); cfg::AIM_K_X = 0; }
        else if (a == "--off-y" && i + 1 < argc) { cfg::AIM_OFF_Y = std::atof(argv[++i]); cfg::AIM_K_Y = 0; }
        else { std::fprintf(stderr, "알 수 없는 옵션: %s\n", a.c_str()); return 1; }
    }
    {
        const cfg::HsvRange* t = nullptr;
        for (auto& r : cfg::TARGETS) if (target == r.name) t = &r;
        if (!t) { std::fprintf(stderr, "알 수 없는 target: %s (tennis / pingpong)\n", target.c_str()); return 1; }
        cfg::H_LO = t->h_lo; cfg::H_HI = t->h_hi; cfg::S_LO = t->s_lo;
        cfg::S_HI = t->s_hi; cfg::V_LO = t->v_lo; cfg::V_HI = t->v_hi;
        if (vLoArg >= 0) cfg::V_LO = vLoArg;
        if (target == "tennis") {
            cfg::CLOSE_K = 11; cfg::HULL_FILL = true; cfg::BALL_R_MM = 33.5;
            // 노출·화이트밸런스 고정 (12/15): 자동이면 화면이 벽으로 차면서 벽 색이 공 범위로 들어옴. --cam " " 이면 자동
            if (cfg::CAM_LOCK.empty()) cfg::CAM_LOCK = "--shutter 6800 --gain 1.12 --awbgains 1.79,2.46";
        }
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGPIPE, SIG_IGN);

    try {
        std::unique_ptr<PCA9685> pca;
        const bool simMode = std::getenv("TRACKER_SIM_FILE") != nullptr;   // 테스트용: 서보 하드웨어 없이 제어만
        if (useServo && !simMode) { pca = std::make_unique<PCA9685>(); pca->begin(50); }
        // manual 모드는 범위 측정용이라 -30~210도(약 180~2720us)까지 허용 (기구에 닿으면 바로 되돌릴 것)
        Servo pan(pca.get(), cfg::PAN_CH, cfg::PAN_LO, cfg::PAN_HI);
        Servo tilt(pca.get(), cfg::TILT_CH, cfg::TILT_LO, cfg::TILT_HI);
        pan.angle(cfg::PAN_HOME);
        tilt.angle(cfg::TILT_HOME);

        std::unique_ptr<Laser> laser;
        if (useLaser) laser = std::make_unique<Laser>(cfg::LASER_GPIO);
        else if (manual) {   // manual: l 키로 켜고 끔 (실패해도 계속)
            try { laser = std::make_unique<Laser>(cfg::LASER_GPIO); }
            catch (const std::exception& e) { std::fprintf(stderr, "레이저 사용 불가: %s\n", e.what()); }
        }

        FILE* log = nullptr;
        if (!logPath.empty()) {
            log = std::fopen(logPath.c_str(), "w");
            if (log) std::fputs("t,found,cx,cy,r,ex_px,ey_px,pan,tilt,laser,proc_ms,kf_pan,kf_tilt,v_pan,v_tilt,raw_ex,raw_ey\n", log);
        }

        Camera cam;
        cam.start();
        Streamer web;
        web.start(cfg::HTTP_PORT);

        std::printf("pan_dir=%+d tilt_dir=%+d rot180=%d swap_rb=%d\n", cfg::PAN_DIR, cfg::TILT_DIR,
                    (int)cfg::ROTATE180, (int)cfg::SWAP_RB);
        std::printf("aim offset: x = %.1f %+.3f*r, y = %.1f %+.3f*r  (r = 공 반지름 px)\n",
                    cfg::AIM_OFF_X, cfg::AIM_K_X, cfg::AIM_OFF_Y, cfg::AIM_K_Y);
        std::printf("control=%s%s\n", predict ? "P + kalman velocity feedforward" : "P", smoothOn ? " +smooth" : "");
        if (predict) std::printf("model: cam latency %.3f s, servo tau %.3f s, kff %.2f, ema %.2f, fps %d\n", cfg::CAM_LATENCY, cfg::SERVO_TAU, cfg::KFF, cfg::EMA_ALPHA, cfg::CAM_FPS);
        std::printf("tracker 시작  target=%s  servo=%s laser=%s  |  화면: http://<Pi IP>:%d  |  Ctrl+C 종료\n",
                    target.c_str(), useServo ? "ON" : "OFF", useLaser ? "ON" : "OFF", cfg::HTTP_PORT);

        double aimX = cfg::CAM_W / 2.0 + cfg::AIM_OFF_X;
        double aimY = cfg::CAM_H / 2.0 + cfg::AIM_OFF_Y;
        double smoothR = 0;   // 공 반지름 (부드럽게)
        const double dpx = cfg::HFOV / cfg::CAM_W, dpy = cfg::VFOV / cfg::CAM_H;

        std::vector<uchar> jpg, outJpg;
        uint64_t seen = 0;
        cv::Mat frame, mask;

        // ---------- 방향 자동 판정 ----------
        if (dirCheck) {
            if (!useServo) throw std::runtime_error("--dircheck 는 서보가 켜져 있어야 함");
            // n프레임 동안 공 중심 평균 (절반 이상 검출돼야 성공)
            auto measure = [&](int n, cv::Point2f& out) {
                cv::Point2f sum(0, 0);
                int got = 0;
                for (int i = 0; i < n && !g_stop; ++i) {
                    if (!cam.waitFrame(jpg, seen, 3.0)) continue;
                    cv::Mat f = cv::imdecode(jpg, cv::IMREAD_COLOR), mk;
                    if (f.empty()) continue;
                    Detection d = detectBall(f, mk);
                    if (d.found) { sum += d.c; ++got; }
                }
                if (got < n / 2) return false;
                out = sum * (1.0f / got);
                return true;
            };
            auto settle = [&] {   // 서보 이동 + 카메라 지연 기다리고 묵은 프레임 버림
                std::this_thread::sleep_for(std::chrono::milliseconds(700));
                std::vector<uchar> tmp;
                for (int i = 0; i < 5; ++i) cam.waitFrame(tmp, seen, 1.0);
            };
            const double STEP = 6.0;
            std::puts("[dircheck] 공을 화면 중앙 근처에 '가만히' 들고 있어. 3초 뒤 시작");
            std::this_thread::sleep_for(std::chrono::seconds(3));
            settle();
            cv::Point2f p0, p1;
            if (!measure(15, p0)) throw std::runtime_error("공이 안 보임 - 화면 중앙에 공을 들고 다시");
            pan.angle(cfg::PAN_HOME + STEP);  settle();
            bool okP = measure(15, p1);
            double dxPan = okP ? p1.x - p0.x : 0;
            pan.angle(cfg::PAN_HOME);  settle();
            if (!measure(15, p0)) throw std::runtime_error("공이 안 보임 (팬 복귀 후)");
            tilt.angle(cfg::TILT_HOME + STEP);  settle();
            bool okT = measure(15, p1);
            double dyTilt = okT ? p1.y - p0.y : 0;
            tilt.angle(cfg::TILT_HOME);  settle();

            // 공이 오른쪽(ex>0)이면 공이 왼쪽으로 와야(dx<0) 함.
            // 서보각 +STEP 이 dx<0 을 만들면 DIR=+1, 아니면 -1
            auto report = [](const char* name, bool ok, double moved, double expect) {
                if (!ok || std::fabs(moved) < 0.3 * expect) {
                    std::printf("%s: 판정 실패 (공 이동 %.0f px) - 서보 전원/공 고정 확인\n", name, moved);
                    return;
                }
                std::printf("%s: 서보 +6도 -> 공 %+.0f px 이동  =>  %s_DIR = %+d\n", name, moved, name,
                            moved < 0 ? +1 : -1);
            };
            report("PAN", okP, dxPan, STEP / (cfg::HFOV / cfg::CAM_W));
            report("TILT", okT, dyTilt, STEP / (cfg::VFOV / cfg::CAM_H));
            std::printf("(예상 이동량: 팬 %.0f px, 틸트 %.0f px. 실제가 많이 다르면 FOV/서보 각도 확인)\n",
                        STEP / (cfg::HFOV / cfg::CAM_W), STEP / (cfg::VFOV / cfg::CAM_H));
            pan.release();
            tilt.release();
            g_stop = true;
            cam.stop();
            web.join();
            return 0;
        }
        // ---------- 계단 응답 측정 (개루프, 시스템 식별용) ----------
        if (stepResp) {
            if (!useServo) throw std::runtime_error("--stepresp 는 서보가 켜져 있어야 함");
            std::string path = logPath.empty() ? "step.csv" : logPath;
            FILE* sf = std::fopen(path.c_str(), "w");
            if (!sf) throw std::runtime_error("기록 파일 열기 실패: " + path);
            std::fputs("t,found,cx,cy,r,cmd_pan,cmd_tilt,t_cmd,step\n", sf);
            auto ts0 = Clock::now();
            auto ts = [&](Clock::time_point tp) { return std::chrono::duration<double>(tp - ts0).count(); };
            auto show = [&](const cv::Mat& f, const Detection& dd, const char* msg) {   // 브라우저 화면
                if (!web.client) return;
                cv::Mat vis = f.clone();
                cv::rectangle(vis, cv::Rect(cfg::CAM_W / 2 - 60, cfg::CAM_H / 2 - 50, 120, 100), {255, 255, 255}, 1);
                if (dd.found) cv::circle(vis, dd.c, static_cast<int>(dd.r), {0, 255, 0}, 2);
                cv::putText(vis, msg, {8, cfg::CAM_H - 10}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 255, 0}, 1);
                std::vector<uchar> o;
                cv::imencode(".jpg", vis, o, {cv::IMWRITE_JPEG_QUALITY, 70});
                web.push(o);
            };
            pan.angle(cfg::PAN_HOME);
            tilt.angle(cfg::TILT_HOME);
            std::puts("[stepresp] 공을 화면 중앙 근처에 고정해 (책상 위, 손으로 들지 말 것). 1초 연속 보이면 자동 시작");
            int okFrames = 0;
            auto tw = Clock::now();
            while (!g_stop && okFrames < 30) {
                Clock::time_point ta;
                if (!cam.waitFrame(jpg, seen, 3.0, &ta)) continue;
                cv::Mat f = cv::imdecode(jpg, cv::IMREAD_COLOR), mk;
                if (f.empty()) continue;
                Detection dd = detectBall(f, mk);
                bool nearCenter = dd.found && std::fabs(dd.c.x - cfg::CAM_W / 2.0) < 60 && std::fabs(dd.c.y - cfg::CAM_H / 2.0) < 50;
                okFrames = nearCenter ? okFrames + 1 : 0;
                show(f, dd, "STEPRESP: put ball inside the white box");
                if (secSince(tw) > 30) throw std::runtime_error("30초 동안 화면 중앙에서 공을 못 찾음");
            }
            // 계획: 축마다 +A -> 0 -> -A -> 0, 크기 점점 크게. 각 1초 유지
            struct StepCmd { int axis; double off; };
            std::vector<StepCmd> plan;
            for (double A : {2.0, 5.0, 10.0, 20.0}) for (double o : {A, 0.0, -A, 0.0}) plan.push_back({0, o});
            for (double A : {2.0, 5.0, 10.0, 15.0}) for (double o : {A, 0.0, -A, 0.0}) plan.push_back({1, o});
            const double HOLD = 1.0;
            std::printf("[stepresp] 시작 - 약 %.0f초. 공 건드리지 말 것\n", plan.size() * HOLD + 1);
            size_t idx = 0;
            double nextT = ts(Clock::now()) + 1.0, tCmd = 0;
            while (!g_stop) {
                Clock::time_point ta;
                if (!cam.waitFrame(jpg, seen, 3.0, &ta)) continue;
                double tnow = ts(Clock::now());
                if (tnow >= nextT) {
                    if (idx >= plan.size()) break;
                    const StepCmd& sc = plan[idx];
                    if (sc.axis == 0) pan.angle(cfg::PAN_HOME + sc.off);
                    else              tilt.angle(cfg::TILT_HOME + sc.off);
                    tCmd = ts(Clock::now());
                    if (const char* sim = std::getenv("TRACKER_SIM_FILE"); sim)   // 시뮬레이션 테스트용
                        if (FILE* f = std::fopen(sim, "w")) { std::fprintf(f, "%f %f\n", pan.current(), tilt.current()); std::fclose(f); }
                    ++idx;
                    nextT += HOLD;
                    std::printf("  %2zu/%zu  %s %+5.1f도\n", idx, plan.size(), sc.axis == 0 ? "팬  " : "틸트", sc.off);
                    std::fflush(stdout);
                }
                cv::Mat f = cv::imdecode(jpg, cv::IMREAD_COLOR), mk;
                if (f.empty()) continue;
                Detection dd = detectBall(f, mk);
                show(f, dd, "STEPRESP: running - do not touch");
                std::fprintf(sf, "%.4f,%d,%.2f,%.2f,%.1f,%.2f,%.2f,%.4f,%zu\n", ts(ta), dd.found,
                             dd.found ? dd.c.x : -1.0, dd.found ? dd.c.y : -1.0, dd.r,
                             pan.current(), tilt.current(), tCmd, idx);
            }
            std::fclose(sf);
            pan.angle(cfg::PAN_HOME);
            tilt.angle(cfg::TILT_HOME);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            pan.release();
            tilt.release();
            std::printf("[stepresp] 끝 - %s 저장\n", path.c_str());
            g_stop = true;
            cam.stop();
            web.join();
            return 0;
        }

        Motion motion(pan, tilt);
        if (smoothOn) motion.start();

        auto t0 = Clock::now(), lastSeen = Clock::now(), lastPrint = Clock::now();
        auto lastLaserOn = t0 - std::chrono::seconds(10);
        int laserOnN = 0;
        std::vector<cv::Vec3d> spotSamples;   // 레이저 점 자동 측정 (r, offX, offY)
        FILE* spotLog = laser ? std::fopen("laser_spot.csv", "w") : nullptr;
        if (spotLog) std::fputs("t,r,r_eq,dist_cm,off_x,off_y,px\n", spotLog);
        // 예측 제어 상태
        Kalman1D kfPan, kfTilt;
        AngleHistory hist;
        auto tsec = [&](Clock::time_point tp) { return std::chrono::duration<double>(tp - t0).count(); };
        double lastMeasT = -1e9;
        cv::Point2f predPx(-1, -1);       // 이번 프레임에서 공이 있을 것으로 예측한 화면 위치
        hist.push(0.0, pan.current(), tilt.current());
        int acqCount = 0;
        cv::Point2f acqPos;
        bool locked = false;              // 공을 잡은 상태 (획득 확인 끝)
        cv::Point2f lastPos;              // 마지막으로 본 공 위치
        double lastCtrlT = -1;            // 직전 제어 시각 (피드포워드 dt)
        int rejectCount = 0;              // 연속으로 무시한 후보 수
        int outlierCount = 0;             // 칼만 이상값 연속 횟수
        bool holdPan = false, holdTilt = false;   // 축별 정지 유지 상태
        int outPan = 0, outTilt = 0;              // 정지 범위 밖 연속 프레임
        bool predActive = false;                  // 예측 사용 중 (속도 히스테리시스)

        cv::Point2f smooth;
        bool haveSmooth = false;
        double prevEx = 0, prevEy = 0;
        int aimedFrames = 0, laserOffN = 0;   // 레이저: 연속 조준 프레임 / 연속 벗어난 프레임
        int frames = 0, detFrames = 0;
        double procSum = 0;
        Detection lastDet;

        std::unique_ptr<RawKeys> keys;
        double refPan = 0, refTilt = 0;
        cv::Point2f refBall;
        bool haveRef = false;
        double panLo = -1, panHi = -1, tiltLo = -1, tiltHi = -1;
        bool manAim = false;                 // 화살표로 조준점을 직접 옮겼는지
        double manOffX = 0, manOffY = 0;
        std::vector<cv::Vec3d> aimSamples;   // (r, offX, offY)
        if (manual) {
            keys = std::make_unique<RawKeys>();
            std::puts(
                "[manual] 팬: a(왼)/d(오) 1도, A/D 5도 | 틸트: w(위)/s(아래) 1도, W/S 5도 | h: 정면(HOME)\n"
                "         m: 기준점 저장(공 위치+각도) -> 움직인 뒤 r: 1도당 px/방향 계산\n"
                "         1/2: 팬 LO/HI 기록, 3/4: 틸트 LO/HI 기록, 5: 현재 각도를 HOME으로 출력, l: 레이저 켜기/끄기, q: 종료\n"
                "         [레이저 오프셋] l로 레이저 켜고 -> 화살표키로 빨간 십자를 레이저 점에 맞춤(2px)\n"
                "                        -> c: 기록 (거리 바꿔가며 2~4번) -> f: 계산+적용+aim_offset.txt 저장\n"
                "         ※ 브래킷이 끝에 닿아 서보가 '징~' 소리 나면 즉시 반대로 되돌릴 것");
        }

        while (!g_stop) {
            Clock::time_point tArr;
            if (!cam.waitFrame(jpg, seen, 3.0, &tArr)) {
                if (g_stop) break;
                std::fprintf(stderr, "카메라 프레임 없음 -> cat /tmp/rpicam.log 확인 (카메라 연결/다른 프로그램 사용 중?)\n");
                if (cam.eof()) break;
                continue;
            }
            auto tp = Clock::now();
            const double tCap = tsec(tArr) - cfg::CAM_LATENCY;   // 이 프레임을 찍은 시각(추정)
            const double tNow = tsec(tp);
            frame = cv::imdecode(jpg, cv::IMREAD_COLOR);
            if (frame.empty()) continue;
            if (cfg::SWAP_RB) cv::cvtColor(frame, frame, cv::COLOR_RGB2BGR);

            // 조준점: 공 크기(=거리)에 따라 레이저 점 위치 보정
            auto updateAim = [&](double r) {
                double ox = manAim ? manOffX : cfg::AIM_OFF_X + cfg::AIM_K_X * cfg::rEq(r);
                double oy = manAim ? manOffY : cfg::AIM_OFF_Y + cfg::AIM_K_Y * cfg::rEq(r);
                aimX = cfg::CAM_W / 2.0 + ox;
                aimY = cfg::CAM_H / 2.0 + oy;
            };
            updateAim(smoothR);

            // 촬영 순간 카메라의 실제 각도 (서보 지연 모델)
            const AngleHistory::E camA = hist.at(tCap);

            // 칼만 예측 위치 -> 화면 좌표 (후보 고를 때 기준점)
            const bool kfAlive = predict && kfPan.init && (tCap - lastMeasT) < cfg::LOST_KEEP_S;
            predPx = {-1, -1};
            if (kfAlive) {
                predPx.x = static_cast<float>(aimX + cfg::PAN_DIR * (kfPan.aim(tCap, cfg::LOST_PREDICT_S) - camA.pan) / dpx);
                predPx.y = static_cast<float>(aimY + cfg::TILT_DIR * (kfTilt.aim(tCap, cfg::LOST_PREDICT_S) - camA.tilt) / dpy);
            }
            if (locked && secSince(lastSeen) > cfg::LOST_KEEP_S) locked = false;   // 오래 놓치면 다시 획득부터

            cfg::laserLit = target == "pingpong" && laser && secSince(lastLaserOn) < cfg::LASER_LIT_HOLD_S;
            auto cands = detectCandidates(frame, mask);
            Detection d;
            bool jumped = false;
            if (!cands.empty()) {
                d = cands.front();                       // 기본: 가장 큰 원
                if (locked) {
                    // 잡고 있던 공과 위치·크기가 가장 비슷한 후보
                    cv::Point2f ref = kfAlive ? predPx : lastPos;
                    double bestCost = 1e9, bestD = 1e9;
                    for (auto& c : cands) {
                        double dd = cv::norm(c.c - ref);
                        double cost = dd + (smoothR > 0 ? 2.0 * std::fabs(c.r - smoothR) : 0.0);
                        if (cost < bestCost) { bestCost = cost; bestD = dd; d = c; }
                    }
                    bool far = bestD > cfg::GATE_PX + d.r;
                    bool sizeOff = smoothR > 0 && (d.r < 0.6 * smoothR || d.r > 1.6 * smoothR);
                    // 크기 급변(2배 이상)은 끝까지 거부: 공은 한 프레임에 2배로 커질 수 없음 (12/15 벽 덩어리 r 18->77 을 따라감)
                    bool sizeJump = smoothR > 0 && (d.r > cfg::SIZE_JUMP * smoothR || d.r * cfg::SIZE_JUMP < smoothR);
                    if (sizeJump) {
                        d = Detection{};
                    } else if ((far || sizeOff) && rejectCount < cfg::nFrames(cfg::REJECT_MAX)) {
                        // 갑자기 멀리 튀거나 크기가 확 바뀐 후보 = 오검출/일시적 찌그러짐일 가능성 -> 몇 프레임은 무시
                        ++rejectCount;
                        d = Detection{};
                    } else {
                        jumped = far || sizeOff;            // 계속 거기 있으면 진짜로 옮겨간 것 -> 필터 재시작
                        rejectCount = 0;
                    }
                }
            }
            // 처음 잡을 때: 같은 자리에서 ACQUIRE_FRAMES 연속 보여야 인정
            if (!locked) {
                if (d.found) {
                    if (acqCount > 0 && cv::norm(d.c - acqPos) < 30.0) ++acqCount; else acqCount = 1;
                    acqPos = d.c;
                    if (acqCount >= cfg::nFrames(cfg::ACQUIRE_FRAMES)) locked = true; else d = Detection{};
                } else {
                    acqCount = 0;
                }
            }
            lastDet = d;
            if (d.found) {
                lastPos = d.c;
                updateAim(smoothR <= 0 ? d.r : (1 - cfg::perFrame(0.3)) * smoothR + cfg::perFrame(0.3) * d.r);
                ++detFrames;
            }
            double ex = 0, ey = 0;
            const double ctrlDt = lastCtrlT < 0 ? 1.0 / cfg::CAM_FPS : std::clamp(tNow - lastCtrlT, 0.01, 0.1);
            lastCtrlT = tNow;

            if (d.found) {
                if (!haveSmooth || jumped) { smooth = d.c; haveSmooth = true; }
                { const float a = static_cast<float>(cfg::perFrame(cfg::EMA_ALPHA)); smooth = a * d.c + (1 - a) * smooth; }
                lastSeen = Clock::now();
                smoothR = smoothR <= 0 ? d.r : (1 - cfg::perFrame(0.3)) * smoothR + cfg::perFrame(0.3) * d.r;
                ex = smooth.x - aimX;
                ey = smooth.y - aimY;

                if (predict) {
                    // 공의 절대 방향[도] = 촬영 순간 카메라 각도(모델) + 화면 오차
                    double zp = camA.pan + cfg::PAN_DIR * (d.c.x - aimX) * dpx;
                    double zt = camA.tilt + cfg::TILT_DIR * (d.c.y - aimY) * dpy;
                    if (!kfAlive || jumped) {
                        kfPan.reset(zp, tCap); kfTilt.reset(zt, tCap); outlierCount = 0;
                        lastMeasT = tCap;
                    } else {
                        // 이상값 검사: 예측과 너무 다르면 이번 측정은 필터에 안 넣음
                        double ip = zp - kfPan.at(tCap), it = zt - kfTilt.at(tCap);
                        if (std::hypot(ip, it) > cfg::INNOV_GATE && outlierCount < cfg::nFrames(2)) {
                            ++outlierCount;
                        } else {
                            if (outlierCount >= cfg::nFrames(2)) { kfPan.reset(zp, tCap); kfTilt.reset(zt, tCap); }
                            else { kfPan.update(zp, tCap); kfTilt.update(zt, tCap); }
                            outlierCount = 0;
                            lastMeasT = tCap;
                        }
                    }
                }
                if (useServo && !manual) {
                    // P항 (기존과 동일)
                    // 정지 유지: 작은 오차는 무시 (축별 히스테리시스)
                    auto hold = [](double e, bool& held, int& outN) {
                        double a = std::fabs(e);
                        if (held) {
                            outN = a > cfg::HOLD_OUT_PX ? outN + 1 : 0;
                            if (outN >= cfg::nFrames(cfg::HOLD_FRAMES)) { held = false; outN = 0; }
                        } else if (a < cfg::HOLD_IN_PX) {
                            held = true; outN = 0;
                        }
                        return held;
                    };
                    bool hp = hold(ex, holdPan, outPan), ht = hold(ey, holdTilt, outTilt);
                    double exd = (hp ? 0 : ex) * dpx;
                    double eyd = (ht ? 0 : ey) * dpy;
                    double sp = clampStep(cfg::perFrame(cfg::KP) * exd + cfg::KD * (exd - prevEx));
                    double st = clampStep(cfg::perFrame(cfg::KP) * eyd + cfg::KD * (eyd - prevEy));
                    prevEx = exd;
                    prevEy = eyd;
                    // 피드포워드: 공이 움직이는 속도만큼 미리 따라감 (칼만이 충분히 측정한 뒤에만)
                    double fp = 0, ft = 0;
                    double spd = std::hypot(kfPan.v, kfTilt.v);
                    if (kfPan.n < cfg::nFrames(cfg::KF_MIN_UPDATES)) predActive = false;
                    else if (!predActive && spd > cfg::PRED_ON_SPEED) predActive = true;
                    else if (predActive && spd < cfg::PRED_OFF_SPEED) predActive = false;
                    if (predActive) { holdPan = holdTilt = false; }   // 움직이는 공 추적 중엔 정지 유지 해제
                    if (predict && cfg::PRED_MODE == 1 && predActive) {
                        // 스미스 예측: 지연된 화면 오차 대신 "예측한 공 절대각 - 현재 명령각"으로 제어
                        double tT = tNow + cfg::SERVO_TAU;
                        double gp = kfPan.aim(tT, 0.5), gt = kfTilt.aim(tT, 0.5);
                        sp = clampStep(cfg::perFrame(cfg::KS) * (gp - pan.current())) * cfg::PAN_DIR;    // 아래에서 DIR 곱하므로 상쇄
                        st = clampStep(cfg::perFrame(cfg::KS) * (gt - tilt.current())) * cfg::TILT_DIR;
                        // + 속도 피드포워드: 일정 속도로 움직이는 공의 뒤처짐 제거
                        fp = std::clamp(cfg::KFF * kfPan.v * ctrlDt, -cfg::perStep(cfg::FF_MAX_STEP), cfg::perStep(cfg::FF_MAX_STEP));
                        ft = std::clamp(cfg::KFF * kfTilt.v * ctrlDt, -cfg::perStep(cfg::FF_MAX_STEP), cfg::perStep(cfg::FF_MAX_STEP));
                    } else if (predict && cfg::PRED_MODE == 2 && predActive) {
                        fp = std::clamp(cfg::KFF * kfPan.v * ctrlDt, -cfg::perStep(cfg::FF_MAX_STEP), cfg::perStep(cfg::FF_MAX_STEP));
                        ft = std::clamp(cfg::KFF * kfTilt.v * ctrlDt, -cfg::perStep(cfg::FF_MAX_STEP), cfg::perStep(cfg::FF_MAX_STEP));
                    }
                    // 한 프레임 총 이동 제한 (예측이 틀려도 크게 튀지 않게)
                    double mp = std::clamp(cfg::PAN_DIR * sp + fp, -cfg::perStep(cfg::MAX_STEP), cfg::perStep(cfg::MAX_STEP));
                    double mt = std::clamp(cfg::TILT_DIR * st + ft, -cfg::perStep(cfg::MAX_STEP), cfg::perStep(cfg::MAX_STEP));
                    pan.angle(pan.current() + mp);
                    tilt.angle(tilt.current() + mt);
                }
                double e = std::hypot(ex, ey);
                const double onPx = std::max(cfg::LASER_ON_R * smoothR, cfg::HOLD_OUT_PX);
                const double offPx = std::max(cfg::LASER_OFF_R * smoothR, onPx + cfg::LASER_GAP_PX);
                if (e < onPx) { ++aimedFrames; laserOffN = 0; }
                else if (!(laser && laser->on())) { aimedFrames = 0; laserOffN = 0; }
                else if (e > offPx) {   // 끄기도 연속 프레임 확인: 검출 흔들림(가끔 5px)으로 깜빡이지 않게
                    if (++laserOffN >= cfg::nFrames(cfg::LASER_OFF_FRAMES)) { aimedFrames = 0; laserOffN = 0; }
                } else laserOffN = 0;
            } else {
                haveSmooth = false;
                if (secSince(lastSeen) > cfg::LASER_LOST_S) aimedFrames = 0;
                prevEx = prevEy = 0;
                // 잠깐 놓쳤을 때: 짧은 시간만 속도대로 계속 따라감
                if (useServo && !manual && predict && kfPan.init && kfPan.n >= cfg::nFrames(cfg::KF_MIN_UPDATES) &&
                    secSince(lastSeen) < cfg::LOST_PREDICT_S) {
                    pan.angle(pan.current() + std::clamp(cfg::KFF * kfPan.v * ctrlDt, -cfg::perStep(cfg::FF_MAX_STEP), cfg::perStep(cfg::FF_MAX_STEP)));
                    tilt.angle(tilt.current() + std::clamp(cfg::KFF * kfTilt.v * ctrlDt, -cfg::perStep(cfg::FF_MAX_STEP), cfg::perStep(cfg::FF_MAX_STEP)));
                }
                if (useServo && !manual && secSince(lastSeen) > cfg::LOST_HOLD_S) {
                    auto toward = [](double cur, double home) {
                        double d = home - cur;
                        return cur + std::clamp(d, -cfg::perStep(cfg::RETURN_STEP), cfg::perStep(cfg::RETURN_STEP));
                    };
                    pan.angle(toward(pan.current(), cfg::PAN_HOME));
                    tilt.angle(toward(tilt.current(), cfg::TILT_HOME));
                }
            }
            if (predict && kfPan.init && tCap - lastMeasT > cfg::LOST_KEEP_S) kfPan.init = kfTilt.init = false;
            hist.push(tNow, pan.current(), tilt.current());
            if (static const char* sim = std::getenv("TRACKER_SIM_FILE"); sim) {   // 시뮬레이션 테스트용
                if (FILE* f = std::fopen(sim, "w")) { std::fprintf(f, "%f %f\n", pan.current(), tilt.current()); std::fclose(f); }
            }
            if (laser && !manual) laser->set(aimedFrames >= cfg::nFrames(cfg::LASER_ON_FRAMES));
            if (laser && laser->on()) lastLaserOn = Clock::now();
            static int dbgN = 0, dbgK = 0;
            if (static const bool snap = std::getenv("DEBUG_SNAP"); snap && ++dbgK % cfg::CAM_FPS == 0 && dbgN < 45) {   // DEBUG_SNAP=1 이면 1초마다 프레임+마스크 저장 (최대 45장, 오검출 확인용)
                std::string b = "dbg_" + std::to_string(dbgN++) + "_" + (d.found ? "F" : "N") + "_" +
                                std::to_string(cvRound(d.c.x)) + "_" + std::to_string(cvRound(d.c.y)) + "_" + std::to_string(cvRound(d.r));
                cv::imwrite(b + ".png", frame);
                cv::imwrite(b + "_mask.png", mask);
            }
            // 레이저 오프셋 자동 측정: 레이저가 충분히 켜져 있고 공이 보이면, 공 안의 가장 밝은 부분 중심 = 레이저 점
            laserOnN = laser && laser->on() ? laserOnN + 1 : 0;
            if (laserOnN >= cfg::nFrames(cfg::SPOT_AFTER_FRAMES) && d.found && spotLog) {
                cv::Rect roi = cv::Rect(cvRound(d.c.x - d.r), cvRound(d.c.y - d.r), cvRound(2 * d.r), cvRound(2 * d.r)) &
                               cv::Rect(0, 0, frame.cols, frame.rows);
                cv::Mat gray, bright, circ = cv::Mat::zeros(roi.size(), CV_8U);
                cv::cvtColor(frame(roi), gray, cv::COLOR_BGR2GRAY);
                cv::circle(circ, cv::Point2f(d.c.x - roi.x, d.c.y - roi.y), cvRound(d.r), 255, -1);
                cv::threshold(gray, bright, cfg::SPOT_MIN_V - 1, 255, cv::THRESH_BINARY);
                bright &= circ;
                cv::Moments mo = cv::moments(bright, true);
                if (mo.m00 >= 5) {
                    double ox = roi.x + mo.m10 / mo.m00 - cfg::CAM_W / 2.0, oy = roi.y + mo.m01 / mo.m00 - cfg::CAM_H / 2.0;
                    spotSamples.push_back({cfg::rEq(d.r), ox, oy});
                    std::fprintf(spotLog, "%.3f,%.1f,%.1f,%.0f,%.1f,%.1f,%.0f\n", secSince(t0), d.r, cfg::rEq(d.r), cfg::distCm(d.r), ox, oy, mo.m00);
                }
            }

            if (keys) {
                for (int k; (k = keys->get()) != -1;) {
                    double dp = 0, dt = 0;
                    if (k == 27) {   // 화살표: ESC [ A/B/C/D
                        int k1 = keys->get(), k2 = keys->get();
                        if (k1 == '[' && k2 >= 'A' && k2 <= 'D') {
                            if (!manAim) { manOffX = aimX - cfg::CAM_W / 2.0; manOffY = aimY - cfg::CAM_H / 2.0; manAim = true; }
                            if (k2 == 'A') manOffY -= 2;
                            if (k2 == 'B') manOffY += 2;
                            if (k2 == 'C') manOffX += 2;
                            if (k2 == 'D') manOffX -= 2;
                            std::printf("   조준점 오프셋 (%+.0f, %+.0f) px   | 공 반지름 %.1f px\n", manOffX, manOffY,
                                        d.found ? d.r : -1.0);
                        }
                        std::fflush(stdout);
                        continue;
                    }
                    switch (k) {
                        // 키 방향 = 실제 움직임 방향 (a 왼쪽, d 오른쪽, w 위, s 아래). 이 장치는 각도와 반대
                        case 'a': dp = +1; break;  case 'd': dp = -1; break;
                        case 'A': dp = +5; break;  case 'D': dp = -5; break;
                        case 's': dt = +1; break;  case 'w': dt = -1; break;
                        case 'S': dt = +5; break;  case 'W': dt = -5; break;
                        case 'h': pan.angle(cfg::PAN_HOME); tilt.angle(cfg::TILT_HOME); break;
                        case 'q': g_stop = true; break;
                        case 'c':
                            if (!d.found) { std::puts(">> 공이 안 보여서 기록 실패"); break; }
                            if (!manAim) { std::puts(">> 먼저 화살표로 십자를 레이저 점에 맞출 것"); break; }
                            aimSamples.push_back({cfg::rEq(smoothR > 0 ? smoothR : d.r), manOffX, manOffY});
                            std::printf(">> 기록 %zu: 반지름 %.1f px -> 오프셋 (%+.0f, %+.0f)\n", aimSamples.size(),
                                        aimSamples.back()[0], manOffX, manOffY);
                            break;
                        case 'f': {
                            if (aimSamples.empty()) { std::puts(">> 기록 없음 (c로 기록)"); break; }
                            cv::Vec4d fit = fitAim(aimSamples);
                            if (fit[1] == 0 && fit[3] == 0)
                                std::puts(">> 거리(공 크기)가 다른 기록이 2개 이상 필요 -> 지금은 고정 오프셋만 적용");
                            cfg::AIM_OFF_X = fit[0]; cfg::AIM_K_X = fit[1]; cfg::AIM_OFF_Y = fit[2]; cfg::AIM_K_Y = fit[3];
                            manAim = false;
                            std::ofstream of(cfg::AIM_FILE);
                            of << cfg::AIM_OFF_X << ' ' << cfg::AIM_K_X << ' ' << cfg::AIM_OFF_Y << ' ' << cfg::AIM_K_Y << '\n';
                            std::printf(">> 적용+저장(%s): x = %.1f %+.3f*r, y = %.1f %+.3f*r\n", cfg::AIM_FILE,
                                        cfg::AIM_OFF_X, cfg::AIM_K_X, cfg::AIM_OFF_Y, cfg::AIM_K_Y);
                            break;
                        }
                        case 'l':
                            if (!laser) { std::puts(">> 레이저 없음"); break; }
                            laser->set(!laser->on());
                            std::printf(">> 레이저 %s\n", laser->on() ? "ON  (사람 쪽 금지)" : "OFF");
                            break;
                        case '1': panLo = pan.current();  break;
                        case '2': panHi = pan.current();  break;
                        case '3': tiltLo = tilt.current(); break;
                        case '4': tiltHi = tilt.current(); break;
                        case '5':
                            std::printf(">> HOME 후보: PAN_HOME = %.0f, TILT_HOME = %.0f\n", pan.current(), tilt.current());
                            break;
                        case 'm':
                            if (d.found) {
                                refPan = pan.current(); refTilt = tilt.current(); refBall = d.c; haveRef = true;
                                std::printf(">> 기준 저장: pan %.0f tilt %.0f ball (%.0f, %.0f)\n",
                                            refPan, refTilt, d.c.x, d.c.y);
                            } else std::puts(">> 공이 안 보여서 기준 저장 실패");
                            break;
                        case 'r':
                            if (!haveRef || !d.found) { std::puts(">> 먼저 m (공이 보이는 상태)"); break; }
                            {
                                double dPan = pan.current() - refPan, dTilt = tilt.current() - refTilt;
                                double dx = d.c.x - refBall.x, dy = d.c.y - refBall.y;
                                if (std::fabs(dPan) >= 2 && std::fabs(dx) < 0.3 * std::fabs(dPan) * cfg::CAM_W / cfg::HFOV)
                                    std::printf(">> 팬 %+.0f도인데 공이 %+.0f px만 이동 -> 서보/브래킷이 실제로 안 돌았을 가능성\n", dPan, dx);
                                else if (std::fabs(dPan) >= 2) {
                                    double k2 = dx / dPan;
                                    std::printf(">> 팬 %+.0f도 -> 공 x %+.0f px (%.1f px/도, 예상 %.1f) => PAN_DIR = %+d\n",
                                                dPan, dx, std::fabs(k2), cfg::CAM_W / cfg::HFOV, k2 < 0 ? +1 : -1);
                                }
                                if (std::fabs(dTilt) >= 2 && std::fabs(dy) < 0.3 * std::fabs(dTilt) * cfg::CAM_H / cfg::VFOV)
                                    std::printf(">> 틸트 %+.0f도인데 공이 %+.0f px만 이동 -> 서보/브래킷이 실제로 안 돌았을 가능성\n", dTilt, dy);
                                else if (std::fabs(dTilt) >= 2) {
                                    double k2 = dy / dTilt;
                                    std::printf(">> 틸트 %+.0f도 -> 공 y %+.0f px (%.1f px/도, 예상 %.1f) => TILT_DIR = %+d\n",
                                                dTilt, dy, std::fabs(k2), cfg::CAM_H / cfg::VFOV, k2 < 0 ? +1 : -1);
                                }
                                if (std::fabs(dPan) < 2 && std::fabs(dTilt) < 2)
                                    std::puts(">> 기준에서 2도 이상 움직인 뒤 r");
                            }
                            break;
                        default: break;
                    }
                    if (dp != 0) pan.angle(pan.current() + dp);
                    if (dt != 0) tilt.angle(tilt.current() + dt);
                    if (dp != 0 || dt != 0 || k == 'h')
                        std::printf("   pan %5.1f (%4.0fus)  tilt %5.1f (%4.0fus)  | ball %s (%.0f, %.0f)\n",
                                    pan.current(), 500 + 1900 * pan.current() / 180.0,
                                    tilt.current(), 500 + 1900 * tilt.current() / 180.0,
                                    d.found ? "O" : "X", d.found ? d.c.x : -1.0, d.found ? d.c.y : -1.0);
                    if (k >= '1' && k <= '4')
                        std::printf(">> 기록: PAN_LO=%.0f PAN_HI=%.0f TILT_LO=%.0f TILT_HI=%.0f (-1 = 미기록)\n",
                                    panLo, panHi, tiltLo, tiltHi);
                    std::fflush(stdout);
                }
            }

            double procMs = secSince(tp) * 1000.0;
            procSum += procMs;
            ++frames;

            // 중앙 HSV (튜닝용)
            cv::Mat hsv;
            cv::Rect patch(cfg::CAM_W / 2 - 10, cfg::CAM_H / 2 - 10, 20, 20);
            cv::cvtColor(frame(patch), hsv, cv::COLOR_BGR2HSV);
            cv::Scalar m = cv::mean(hsv);

            if (log)
                std::fprintf(log, "%.3f,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f\n",
                             secSince(t0), d.found, d.found ? smooth.x : -1.0, d.found ? smooth.y : -1.0,
                             d.r, ex, ey, pan.current(), tilt.current(), laser && laser->on(), procMs,
                             kfPan.x, kfTilt.x, kfPan.v, kfTilt.v, d.found ? d.c.x - aimX : 0.0, d.found ? d.c.y - aimY : 0.0);

            // 브라우저 화면 (보는 사람 있을 때만 그림)
            if (web.client) {
                cv::Mat vis = frame.clone();
                cv::drawMarker(vis, cv::Point(aimX, aimY), {0, 0, 255}, cv::MARKER_CROSS, 20, 2);
                cv::rectangle(vis, patch, {255, 255, 255}, 1);
                if (predPx.x >= 0) {   // 예측 위치 + 탐색 영역 (파랑)
                    cv::circle(vis, predPx, 3, {255, 128, 0}, -1);
                    cv::circle(vis, predPx, static_cast<int>(cfg::GATE_PX + smoothR), {255, 128, 0}, 1);
                }
                if (d.found) {
                    cv::circle(vis, smooth, static_cast<int>(d.r), {0, 255, 0}, 2);
                    cv::line(vis, cv::Point(aimX, aimY), smooth, {0, 255, 255}, 1);
                }
                cv::Mat small, small3;
                cv::resize(mask, small, cv::Size(cfg::CAM_W / 4, cfg::CAM_H / 4));
                cv::cvtColor(small, small3, cv::COLOR_GRAY2BGR);
                small3.copyTo(vis(cv::Rect(cfg::CAM_W - small3.cols, 0, small3.cols, small3.rows)));
                char txt[160];
                std::snprintf(txt, sizeof txt, "%s err(%+.0f,%+.0f)px pan %.1f tilt %.1f %s",
                              d.found ? "BALL" : "----", ex, ey, pan.current(), tilt.current(),
                              (laser && laser->on()) ? "LASER" : "");
                cv::putText(vis, txt, {8, cfg::CAM_H - 28}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 255, 0}, 1);
                std::snprintf(txt, sizeof txt, "center HSV %.0f %.0f %.0f", m[0], m[1], m[2]);
                cv::putText(vis, txt, {8, cfg::CAM_H - 8}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {255, 255, 255}, 1);
                cv::imencode(".jpg", vis, outJpg, {cv::IMWRITE_JPEG_QUALITY, 70});
                web.push(outJpg);
            }

            if (!manual && secSince(lastPrint) >= 1.0) {
                double el = secSince(lastPrint);
                std::printf("fps %4.1f | det %2d | %s | err %+5.0f %+5.0f px | pan %5.1f tilt %5.1f | v %+6.1f %+6.1f deg/s | proc %4.1f ms | laser %s\n",
                            frames / el, detFrames, lastDet.found ? "BALL" : "----", ex, ey, pan.current(), tilt.current(),
                            kfPan.init ? kfPan.v : 0.0, kfTilt.init ? kfTilt.v : 0.0,
                            procSum / std::max(frames, 1), (laser && laser->on()) ? "ON " : "off");
                if (sample) std::printf("       center HSV = %.0f %.0f %.0f\n", m[0], m[1], m[2]);
                std::fflush(stdout);
                frames = 0;
                detFrames = 0;
                procSum = 0;
                lastPrint = Clock::now();
            }
        }

        if (manual)
            std::printf("\n[manual 결과] PAN_LO=%.0f PAN_HI=%.0f TILT_LO=%.0f TILT_HI=%.0f (-1 = 미기록)\n",
                        panLo, panHi, tiltLo, tiltHi);
        keys.reset();
        if (laser) laser->set(false);
        if (useServo) {
            pan.angle(cfg::PAN_HOME);
            tilt.angle(cfg::TILT_HOME);
            std::this_thread::sleep_for(std::chrono::milliseconds(800));
            motion.stop();
            pan.release();
            tilt.release();
        }
        g_stop = true;
        cam.stop();
        web.join();
        if (log) std::fclose(log);
        if (spotLog) std::fclose(spotLog);
        if (spotSamples.size() >= 10) {
            cv::Vec4d fit = fitAim(spotSamples);
            std::printf("\n레이저 점 측정 %zu개 (laser_spot.csv): x = %.1f %+.3f*r, y = %.1f %+.3f*r  (지금: x = %.1f %+.3f*r, y = %.1f %+.3f*r)\n",
                        spotSamples.size(), fit[0], fit[1], fit[2], fit[3],
                        cfg::AIM_OFF_X, cfg::AIM_K_X, cfg::AIM_OFF_Y, cfg::AIM_K_Y);
        }
        std::puts("\n종료 - 레이저 OFF, 서보 해제");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    return 0;
}
