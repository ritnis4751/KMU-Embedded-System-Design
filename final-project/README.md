# 기말 프로젝트 — 원타워 공 추적 + 레이저 조준

2026년 2학기 임베디드 시스템 설계 (20223094 손한동)

**원타워 공 추적 + 레이저 조준 시스템**: 카메라로 탁구공·테니스공을 찾아 팬·틸트 서보로 따라가고, 조준이 맞으면 레이저로 공을 비춰요. 처리는 모두 Raspberry Pi 4 안의 C++ 프로그램 하나(OpenCV)가 해요.

## 구조

```
final-project/
├── tracker.cpp          최종 추적 프로그램 (칼만 필터 + 스미스 예측 + 속도 피드포워드, 레이저 제어)
├── analyze.py           추적 로그(csv) 분석 — 속도 구간별 오차, 튐, 검출률 비교
├── laser_check.py       레이저 조준 오차 분석 (*_spot.csv)
├── pi_test.ps1          노트북에서 Pi로 빌드 · 실행 · 로그 회수
├── CLAUDE.md            장치 구성, 빌드 방법, 실행 옵션, 실측 · 튜닝 결과 기록
├── REPORT_SUMMARY.md    최종 기술 요약 (보고서용)
├── docs/
│   └── 임베설 칼만필터 튜닝 요약.pdf
├── logs/                튜닝 실험 로그 CSV (계단 응답, 예측 on/off 비교, 거리별 레이저 보정 등)
└── images/
    ├── snaps/           실행 중 1초 간격 스냅샷 (DEBUG_SNAP=1)
    ├── lost/            공을 놓친 프레임과 마스크
    └── tennis_dbg/      테니스공 검출 디버그 프레임과 마스크
```

## 하드웨어
- Raspberry Pi 4 (Pi OS trixie, arm64), Camera Module 3 (imx708)
- PCA9685 (I2C 0x40) + MG90S 서보: ch0 팬, ch4 틸트 / 레이저 GPIO17

## 빌드 · 실행 (Pi에서)
```
g++ -O2 -std=c++17 -I/usr/include/opencv4 -o balltrack tracker.cpp \
    -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -lpthread
./balltrack --target tennis --predict --laser --log run.csv
```
화면 스트림: `http://<Pi IP>:8080` (MJPEG). 다른 옵션은 `CLAUDE.md` 참고.

## 로그 분석 (PC에서)
```
py -3 analyze.py before.csv after.csv
```
