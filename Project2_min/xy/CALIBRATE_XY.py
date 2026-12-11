# CALIBRATE_XY : 두 축 모터 특성 측정 → gains.txt의 피드포워드·데드존 값과 초기 게인 추천
#   축마다 (XY_CONTROL duty 모드, 개루프)
#   1. 방향 확인   : duty +30 → 위치가 +로 가는지
#   2. 데드존 DZ   : 이분 탐색(1~20 duty) + 경계 재확인 → 처음 3카운트 넘게 움직이는 duty (+, − 따로)
#                    20%에서도 안 움직이면 값을 지어내지 않고 "측정 실패"로 그 축을 건너뜀
#   3. 스텝 응답   : duty 30, 60, 100 → 정상상태 속도, K_m = v / (duty − DZ), 시정수 τ, 지연 td (곡선 맞춤)
#                    duty −60 → 역방향 K_m (방향 비대칭 확인)
#   4. 추천        : KFF = 1/K_m, DZP/DZM, TAU, VLIM, 위상여유 55° P(모델 상한)와 그 절반(튜닝 시작값)
#
# 실행: python3 CALIBRATE_XY.py            → 측정 + 추천 출력 + CALIBRATION_*.csv
#       python3 CALIBRATE_XY.py --write    → gains.txt의 KFF, DZP, DZM, TAU, VLIM_X/Y를 측정값으로 바꿈
# 같은 폴더에 XY_CONTROL(컴파일된 것), gains.txt 필요. 축당 약 30초 (데드존 크기와 상관없이 거의 일정).

import csv
import re
import subprocess
import sys
import time
from pathlib import Path
import numpy as np

ENC = 216
DZ_MAX = 20                 # 데드존 탐색 상한 [duty]
DZ_MOVE = 3 / ENC           # 이만큼 움직이면 "움직였다" [mm]
STEP_DUTIES = [30, 60, 100]
STEP_TIME = 2.5             # 스텝 유지 시간 [s] (모드상 0.5 s 뒤 시작)
PM_TARGET = 55.0            # 추천 P 게인의 위상여유 [deg]


def run(*args):
    cmd = ["sudo", "./XY_CONTROL", *map(str, args)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    m = re.search(r"CSV file created: (\S+)", r.stdout)
    if not m:
        print(r.stdout, r.stderr)
        sys.exit("XY_CONTROL 실행 실패")
    time.sleep(0.3)
    d = np.genfromtxt(m.group(1), delimiter=",", names=True, skip_header=1)
    Path(m.group(1)).unlink()               # 측정용 CSV는 지움 (결과는 CALIBRATION_*.csv에)
    return d


def pos(d, axis):
    return d["x"] if axis == 1 else d["y"]


def fit_step(t, x):
    """t ≥ 0.5 s 스텝 응답에 1차 모델 맞추기: x = v[(t' − td) − τ(1 − e^{−(t'−td)/τ})]"""
    t1 = t - 0.5
    m = t1 > 0
    t1, x1 = t1[m], x[m] - x[m][0]
    tail = t1 > t1[-1] - 0.7
    v = np.polyfit(t1[tail], x1[tail], 1)[0]           # 정상상태 속도
    best = (1e18, 0.05, 0.0)
    for td in np.arange(0, 0.041, 0.0025):
        for tau in np.arange(0.005, 0.5, 0.0025):
            tt = np.clip(t1 - td, 0, None)
            model = v * (tt - tau * (1 - np.exp(-tt / tau)))
            e = np.sum((model - x1) ** 2)
            if e < best[0]:
                best = (e, tau, td)
    return v, best[1], best[2]


def phase_margin(kp, km, tau, td):
    w = np.logspace(-2, 3, 20000)
    L = kp * km * np.exp(-1j * w * td) / (1j * w * (1j * w * tau + 1))
    i = np.argmin(np.abs(np.abs(L) - 1))
    ph = np.degrees(np.unwrap(np.angle(L)))
    return 180 + ph[i], w[i]


def suggest_kp(km, tau, td):
    for kp in np.arange(5, 2000, 5):
        pm, wc = phase_margin(kp, km, tau, td)
        if pm < PM_TARGET:
            return max(kp - 5, 5), wc
    return 2000, None


def main():
    if not Path("XY_CONTROL").exists():
        sys.exit("XY_CONTROL이 없습니다. 먼저 make")
    rows, res = [], {}
    for axis, name in ((1, "X"), (2, "Y")):
        print(f"\n===== {name}축 (모터 {axis}) =====")
        d = run("duty", axis, 30, 1.5)
        moved = pos(d, axis)[-1]
        ok = moved > 0.1
        print(f"[1] 방향: duty +30 → {moved:+.3f} mm  {'OK' if ok else '!! 반대/안 움직임: 배선 또는 encoder_fix c 확인'}")
        rows.append([name, "direction_mm", moved])
        if not ok:
            continue

        dz = {}
        for sgn in (+1, -1):                    # 이분 탐색: 움직이는 최소 duty
            moves = lambda duty: abs(pos(run("duty", axis, sgn * duty, 1.3), axis)[-1]) > DZ_MOVE
            if not moves(DZ_MAX):
                dz[sgn] = None                  # 범위 밖: 숫자를 지어내지 않고 실패로 처리
                continue
            lo, hi = 0, DZ_MAX                  # lo: 안 움직임, hi: 움직임
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if moves(mid):
                    hi = mid
                else:
                    lo = mid
            # 경계 재확인 (이분 탐색은 '움직임'이 duty에 대해 단조라고 가정하므로 한 번 더 확인)
            if hi > 1 and moves(hi - 1):
                print(f"  ! {'+' if sgn > 0 else '−'} 방향 경계가 흔들림 ({hi - 1}%에서도 움직임) → 낮은 값 사용")
                hi -= 1
            if not moves(hi):
                print(f"  ! {'+' if sgn > 0 else '−'} 방향 경계가 흔들림 ({hi}%에서 다시 안 움직임) → 높은 값 사용")
                hi += 1
            dz[sgn] = hi
        if dz[1] is None or dz[-1] is None:
            print(f"[2] !! 데드존 측정 실패: duty {DZ_MAX}%에서도 움직이지 않음 (+: {dz[1]}, −: {dz[-1]})."
                  f" 배선·펌웨어를 확인하거나 DZ_MAX를 키워 다시 측정하세요. 이 축은 건너뜁니다.")
            continue
        dzp = dz[1] - 1                         # 움직이기 시작한 duty 바로 아래 = 안 움직이는 최대 duty
        dzm = dz[-1] - 1
        print(f"[2] 데드존: + 방향 {dz[1]}%에서 시작, − 방향 {dz[-1]}%에서 시작 → DZP {dzp}, DZM {dzm}")
        rows += [[name, "dz_plus_start", dz[1]], [name, "dz_minus_start", dz[-1]]]

        kms, taus, tds, vmax = [], [], [], 0
        for duty in STEP_DUTIES:
            d = run("duty", axis, duty, 0.5 + STEP_TIME)
            v, tau, td = fit_step(d["t"], pos(d, axis))
            km = v / (duty - dzp)
            kms.append(km); taus.append(tau); tds.append(td)
            if duty == 100:
                vmax = v
            print(f"[3] duty {duty:3d}% → 속도 {v:.3f} mm/s, K_m {km:.4f}, τ {tau*1000:.1f} ms, 지연 {td*1000:.1f} ms")
            rows.append([name, f"step{duty}", f"v={v:.4f} km={km:.5f} tau={tau:.4f} td={td:.4f}"])
        km, tau, td = float(np.mean(kms)), float(np.median(taus)), float(np.median(tds))
        d = run("duty", axis, -60, 0.5 + STEP_TIME)          # 역방향
        vneg, _, _ = fit_step(d["t"], -pos(d, axis))
        km_neg = vneg / (60 - dzm)
        asym = abs(km_neg - km) / km * 100
        print(f"[3] duty −60% → 속도 {vneg:.3f} mm/s, K_m {km_neg:.4f} (정방향과 {asym:.1f}% 차이"
              f"{', !! 비대칭: KFF는 평균을 씀' if asym > 10 else ''})")
        km = (km + km_neg) / 2 if asym > 10 else km
        td_ctrl = td + 0.005                     # 제어 주기 ZOH 지연(T/2) 추가
        kp, wc = suggest_kp(km, tau, td_ctrl)
        res[name] = dict(km=km, tau=tau, td=td, vmax=vmax, dzp=dzp, dzm=dzm, kff=1 / km, kp=kp, wc=wc,
                         kp0=round(kp / 2), vlim=0.7 * vmax)

    if not res:
        return
    print("\n===== 측정 결과와 추천 =====")
    print(f"{'축':<4}{'K_m[mm/s/%]':>13}{'τ[ms]':>8}{'지연[ms]':>9}{'v_max[mm/s]':>13}{'DZ+/−':>8}{'KFF':>8}{'P 상한':>8}{'P 시작':>8}")
    for n, r in res.items():
        print(f"{n:<4}{r['km']:>13.4f}{r['tau']*1000:>8.1f}{r['td']*1000:>9.1f}{r['vmax']:>13.3f}"
              f"{str(r['dzp']) + '/' + str(r['dzm']):>8}{r['kff']:>8.2f}{r['kp']:>8}{r['kp0']:>8}")
    vmin = min(r["vmax"] for r in res.values())
    wcs = [r["wc"] for r in res.values() if r["wc"]]
    print(f"\n- 경로 최고속도 V ≤ 0.7 × v_max ≈ {0.7 * vmin:.2f} mm/s (두 축 중 느린 축 기준, 대각선은 축 속도가 V/√2)")
    if wcs:
        print(f"- 가속시간 ts ≥ 4 / ω_c ≈ {4 / min(wcs):.2f} s (ω_c = 추천 P의 교차주파수 {min(wcs):.1f} rad/s)")
    print(f"- 자동 튜닝 시작값: P = 'P 시작'(모델 상한의 절반), I = 0, D = 0."
          f" 'P 상한'은 선형 모델에서 위상여유 {PM_TARGET:.0f}°인 값 — 실제 softPwm·지터가 있으니 넘기지 말고 확인하며 올릴 것")
    print("- 두 축 τ가 다르면 윤곽오차가 생깁니다 → README 4단계(두 축 맞추기)")

    stamp = time.strftime("%Y%m%d_%H%M%S")
    with open(f"CALIBRATION_{stamp}.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["axis", "item", "value"]); w.writerows(rows)
        for n, r in res.items():
            for k, v in r.items():
                w.writerow([n, k, v])
    print(f"CALIBRATION_{stamp}.csv 저장")

    if "--write" in sys.argv:
        g = Path("gains.txt").read_text()
        for n, r in res.items():
            g = re.sub(rf"^{n}_KFF\s+\S+", f"{n}_KFF {r['kff']:.2f}", g, flags=re.M)
            g = re.sub(rf"^{n}_DZP\s+\S+", f"{n}_DZP {r['dzp']}", g, flags=re.M)
            g = re.sub(rf"^{n}_DZM\s+\S+", f"{n}_DZM {r['dzm']}", g, flags=re.M)
            g = re.sub(rf"^{n}_TAU\s+\S+", f"{n}_TAU {r['tau']:.4f}", g, flags=re.M)
            g = re.sub(rf"^VLIM_{n}\s+\S+", f"VLIM_{n}  {r['vlim']:.2f}", g, flags=re.M)
        Path("gains.txt").write_text(g)
        print("gains.txt의 KFF, DZP, DZM, TAU, VLIM을 측정값으로 바꿨습니다. (KP는 튜닝 결과로 직접 입력)")


if __name__ == "__main__":
    main()
