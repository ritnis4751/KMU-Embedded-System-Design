# analyze.py - 추적 로그 비교 (공 속도 구간별 오차 / 튐 / 정지 구간 서보 움직임)
#   사용: py -3 analyze.py run.csv [p2.csv ...]
import csv, sys
import numpy as np

PAN_DIR, TILT_DIR = -1, +1
PX_PER_DEG_PAN, PX_PER_DEG_TILT = 11.66, 9.5
PAN_LIM, TILT_LIM = (0, 205), (15, 135)
BINS = [(0, 10), (10, 25), (25, 50), (50, 100), (100, 1e9)]
JUMP_DEG = 4.0      # 30fps 한 프레임 기준 -> fps 가 달라도 같은 각속도(120°/s)로 환산
SEEN_LAG = 0.07
STILL_SPEED, STILL_MIN_S = 3.0, 1.0   # 공 속도 3°/s 미만이 1초 이상 = 정지 구간


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    c = {k: np.array([float(r[k]) for r in rows]) for k in ("t", "found", "ex_px", "ey_px", "pan", "tilt")}
    if "raw_ex" in rows[0]:   # 12/15~: EMA 안 거친 오차 (EMA 설정이 달라도 같은 기준으로 비교)
        c["ex_px"] = np.array([float(r["raw_ex"]) for r in rows])
        c["ey_px"] = np.array([float(r["raw_ey"]) for r in rows])
    return c


def speed(t, a, half=3):
    # 앞뒤 half 프레임 차분 (검출 노이즈 완화). half 는 30fps 기준 -> 실제 fps 에 맞게 늘림
    if len(t) > 1:
        half = max(1, round(half * (len(t) - 1) / (t[-1] - t[0]) / 30))
    v = np.full(len(t), np.nan)
    for i in range(half, len(t) - half):
        dt = t[i + half] - t[i - half]
        if dt > 0:
            v[i] = (a[i + half] - a[i - half]) / dt
    return v


def analyze(path):
    c = load(path)
    t, pan, tilt = c["t"], c["pan"], c["tilt"]
    found = c["found"] > 0
    at_lim = (pan <= PAN_LIM[0] + 0.5) | (pan >= PAN_LIM[1] - 0.5) | (tilt <= TILT_LIM[0] + 0.5) | (tilt >= TILT_LIM[1] - 0.5)

    # 공 절대각 (검출된 프레임만)
    f = np.where(found)[0]
    tf = t[f]
    # 화면에 보이는 서보 위치 = 명령값보다 SEEN_LAG 늦음 (계단 응답: 무반응 60ms + 시간상수 20ms)
    bp = np.interp(tf - SEEN_LAG, t, pan) + PAN_DIR * c["ex_px"][f] / PX_PER_DEG_PAN
    bt = np.interp(tf - SEEN_LAG, t, tilt) + TILT_DIR * c["ey_px"][f] / PX_PER_DEG_TILT
    v = np.hypot(speed(tf, bp), speed(tf, bt))
    err = np.hypot(c["ex_px"][f], c["ey_px"][f])
    lim_f = at_lim[f]

    out = {"name": path, "dur": t[-1] - t[0], "found%": 100 * found.mean()}
    for lo, hi in BINS:
        m = (v >= lo) & (v < hi) & ~lim_f
        out[(lo, hi)] = (np.median(err[m]) if m.any() else np.nan, int(m.sum()))
    out["lim_frames"] = int(at_lim.sum())

    out["fps"] = (len(t) - 1) / (t[-1] - t[0])
    k = max(1, round(out["fps"] / 30))   # 30fps 한 프레임(33ms)에 해당하는 행 수 -> 60fps 면 2행 사이 이동
    d = np.maximum(np.abs(pan[k:] - pan[:-k]), np.abs(tilt[k:] - tilt[:-k]))
    out["jumps"] = int((d > JUMP_DEG).sum())
    out["jumps_nolim"] = int(((d > JUMP_DEG) & ~at_lim[k:] & ~at_lim[:-k]).sum())

    # 정지 구간: 공 속도 < STILL_SPEED 가 STILL_MIN_S 이상 연속 (검출 프레임 기준)
    still = (v < STILL_SPEED) & ~lim_f
    segs, i = [], 0
    while i < len(still):
        if still[i]:
            j = i
            while j + 1 < len(still) and still[j + 1] and tf[j + 1] - tf[j] < 0.2:
                j += 1
            if tf[j] - tf[i] >= STILL_MIN_S:
                segs.append((tf[i], tf[j]))
            i = j + 1
        else:
            i += 1
    tot_s = tot_move = 0.0
    for a, b in segs:
        m = (t >= a) & (t <= b)
        tot_move += np.abs(np.diff(pan[m])).sum() + np.abs(np.diff(tilt[m])).sum()
        tot_s += b - a
    out["still_s"] = tot_s
    out["still_degps"] = tot_move / tot_s if tot_s else np.nan
    out["still_err"] = np.median(err[still]) if still.any() else np.nan
    return out


def table(rs):
    hdr = ["항목"] + [r["name"] for r in rs]
    lines = ["| " + " | ".join(hdr) + " |", "|" + "---|" * len(hdr)]
    def row(label, fn):
        lines.append("| " + label + " | " + " | ".join(fn(r) for r in rs) + " |")
    row("길이 s / fps / 검출 %", lambda r: f"{r['dur']:.0f} / {r['fps']:.0f} / {r['found%']:.0f}")
    for b in BINS:
        lab = f"{b[0]}~{b[1]}°/s" if b[1] < 1e9 else f"{b[0]}+°/s"
        row(f"오차 중앙값 px {lab}", lambda r, b=b: f"{r[b][0]:.1f} (n={r[b][1]})")
    row("튐 (33ms 동안 >4°) 전체/끝 제외", lambda r: f"{r['jumps']} / {r['jumps_nolim']}")
    row("정지 구간 s", lambda r: f"{r['still_s']:.1f}")
    row("정지 서보 움직임 °/s", lambda r: f"{r['still_degps']:.2f}")
    row("정지 오차 중앙값 px", lambda r: f"{r['still_err']:.1f}")
    row("끝 붙은 프레임 (제외)", lambda r: str(r["lim_frames"]))
    print("\n".join(lines))


if __name__ == "__main__":
    table([analyze(p) for p in sys.argv[1:]])
