# REPORT_FIGS : 1단계 답안지에 바로 넣을 PNG 그림과 숫자 요약 만들기
#   RUN_STAGE1.sh 가 만든 results/*.csv 를 읽어 답안지 문제 번호별로 그림을 만든다.
#     P2_position.png  : 모터 1, 2 위치 응답 + 차이            (문제 2)
#     P3_velocity.png  : 모터 1, 2 속도 응답 + 차이            (문제 3)
#     P4_xy_step.png   : 보간 없는 (50,50) 스텝 XY 궤적         (문제 4)
#     P5_position.png  : X축 사다리꼴 위치-시간 (목표/실제)      (문제 5)
#     P5_velocity.png  : X축 속도-시간 (목표 사다리꼴/실제)       (문제 5)
#     P6_xy_line.png   : 직선 보간 XY 궤적                       (문제 6)
#     P7_contour.png   : 윤곽오차-시간                           (문제 7)
#     SUMMARY.txt      : 답안지 비교 문장에 쓸 숫자
# 실행: python3 REPORT_FIGS.py [results 폴더=results] [-ff P5·P6에 쓸 접미사=FF]
# 필요: numpy, matplotlib (Pi: sudo apt install python3-matplotlib)
# 그림 글자는 영어 (Pi에 한글 글꼴이 없어도 깨지지 않게)

import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.size": 11, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 130})


def read(fn):
    return np.genfromtxt(fn, delimiter=",", names=True, skip_header=1)


def save(fig, out, name):
    fig.tight_layout()
    fig.savefig(out / name)
    plt.close(fig)
    print(f"  {name}")


def main():
    args = sys.argv[1:]
    tag = "FF"
    if "-ff" in args:
        i = args.index("-ff"); tag = args[i + 1]; del args[i:i + 2]
    R = Path(args[0] if args else "results")
    S = []

    # 문제 2
    f = R / "P2_pos_step10.csv"
    if f.exists():
        d = read(f); r = d["xr"][-1]
        fig, ax = plt.subplots(2, 1, figsize=(7, 6), sharex=True)
        ax[0].plot(d["t"], d["xr"], "k--", lw=1, label="reference")
        ax[0].plot(d["t"], d["x"], label="Motor 1 (X)"); ax[0].plot(d["t"], d["y"], label="Motor 2 (Y)")
        ax[0].set_ylabel("Position [mm]"); ax[0].legend(); ax[0].set_title(f"Position step response ({r:g} mm)")
        ax[1].plot(d["t"], d["x"] - d["y"], color="C3"); ax[1].set_ylabel("Motor1 - Motor2 [mm]"); ax[1].set_xlabel("Time [s]")
        save(fig, R, "P2_position.png")
        for nm, c in (("Motor 1", "x"), ("Motor 2", "y")):
            os_ = max(0, (d[c].max() - r) / r * 100)
            out = np.where(np.abs(d[c] - r) > 0.02 * r)[0]
            ts = d["t"][out[-1] + 1] if len(out) and out[-1] + 1 < len(d) else float("nan")
            k10 = np.argmax(d[c] >= 0.1 * r); k90 = np.argmax(d[c] >= 0.9 * r)
            S.append(f"[문제2] {nm}: 상승시간(10→90%) {d['t'][k90] - d['t'][k10]:.3f} s, 오버슈트 {os_:.2f} %, "
                     f"2% 정착시간 {ts:.3f} s, 정상상태 오차 {abs(r - d[c][-50:].mean()):.4f} mm")
        S.append(f"[문제2] 두 축 위치 차이 최대 {np.max(np.abs(d['x'] - d['y'])):.3f} mm")

    # 문제 3
    f = R / "P3_vel_3mms.csv"
    if f.exists():
        d = read(f); v = d["vxr"][-1]
        fig, ax = plt.subplots(2, 1, figsize=(7, 6), sharex=True)
        ax[0].plot(d["t"], d["vxr"], "k--", lw=1, label="reference")
        ax[0].plot(d["t"], d["vx"], label="Motor 1 (X)"); ax[0].plot(d["t"], d["vy"], label="Motor 2 (Y)")
        ax[0].set_ylabel("Velocity [mm/s]"); ax[0].legend(); ax[0].set_title(f"Velocity step response ({v:g} mm/s)")
        ax[1].plot(d["t"], d["vx"] - d["vy"], color="C3"); ax[1].set_ylabel("Motor1 - Motor2 [mm/s]"); ax[1].set_xlabel("Time [s]")
        save(fig, R, "P3_velocity.png")
        for nm, c in (("Motor 1", "vx"), ("Motor 2", "vy")):
            k = np.argmax(d[c] >= 0.9 * v)
            ss = d[c][d["t"] > d["t"][-1] - 1]
            S.append(f"[문제3] {nm}: 90% 도달 {d['t'][k] - 0.5:.3f} s, 정상상태 평균 {ss.mean():.3f} mm/s, 리플(표준편차) {ss.std():.3f} mm/s")

    # 문제 4
    f = R / "P4_xy_step50.csv"
    if f.exists():
        d = read(f)
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.plot([0, 50], [0, 50], "k--", lw=1, label="ideal straight line")
        ax.plot(d["x"], d["y"], color="C3", label="actual (step, no interpolation)")
        ax.set_aspect("equal"); ax.set_xlabel("X [mm]"); ax.set_ylabel("Y [mm]"); ax.legend(); ax.set_title("XY trajectory: step to (50, 50)")
        save(fig, R, "P4_xy_step.png")
        dev = np.abs(d["x"] - d["y"]) / np.sqrt(2)
        tx = d["t"][np.argmax(d["x"] >= 49.5)]; ty = d["t"][np.argmax(d["y"] >= 49.5)]
        S.append(f"[문제4] 대각선에서 최대 이탈 {dev.max():.3f} mm, 49.5 mm 도달 시각 X {tx:.2f} s / Y {ty:.2f} s")

    # 문제 5
    f = R / f"P5_trap_{tag}.csv"
    if f.exists():
        d = read(f)
        fig, ax = plt.subplots(figsize=(7, 4))
        ax.plot(d["t"], d["xr"], "k--", lw=1, label="reference (trapezoidal)"); ax.plot(d["t"], d["x"], label="actual X")
        ax.set_xlabel("Time [s]"); ax.set_ylabel("Position [mm]"); ax.legend(); ax.set_title("X axis 0 → 50 mm: position")
        save(fig, R, "P5_position.png")
        fig, ax = plt.subplots(figsize=(7, 4))
        ax.plot(d["t"], d["vxr"], "k--", lw=1, label="reference (trapezoidal)"); ax.plot(d["t"], d["vx"], label="actual X (estimated)")
        ax.set_xlabel("Time [s]"); ax.set_ylabel("Velocity [mm/s]"); ax.legend(); ax.set_title("X axis 0 → 50 mm: velocity")
        save(fig, R, "P5_velocity.png")
        mv = np.abs(d["vxr"]) > 0
        e = d["xr"] - d["x"]
        S.append(f"[문제5] 최고속도 {d['vxr'].max():.2f} mm/s, 이동시간 {d['t'][mv][-1] - d['t'][mv][0]:.2f} s, "
                 f"최대 추종오차 {np.max(np.abs(e[mv])):.4f} mm, 끝점 오차 {abs(e[-1]):.4f} mm")

    # 문제 6, 7
    f = R / f"P6_line_{tag}.csv"
    if f.exists():
        d = read(f)
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.plot(d["xr"], d["yr"], "k--", lw=1, label="reference path")
        ax.plot(d["x"], d["y"], color="C0", label="actual")
        ax.set_aspect("equal"); ax.set_xlabel("X [mm]"); ax.set_ylabel("Y [mm]"); ax.legend(); ax.set_title("XY trajectory: linear interpolation to (50, 50)")
        save(fig, R, "P6_xy_line.png")
        fig, ax = plt.subplots(figsize=(7, 4))
        ax.plot(d["t"], d["eps"] * 1000, color="C2")
        ax.set_xlabel("Time [s]"); ax.set_ylabel("Contour error [µm]"); ax.set_title("Contour error (shortest distance to path) every 10 ms")
        save(fig, R, "P7_contour.png")
        mv = (np.abs(d["vxr"]) + np.abs(d["vyr"])) > 0
        S.append(f"[문제6·7] 최대 윤곽오차 {d['eps'].max() * 1000:.1f} µm, RMS {np.sqrt(np.mean(d['eps'][mv] ** 2)) * 1000:.1f} µm, "
                 f"끝점 오차 {np.hypot(d['xr'][-1] - d['x'][-1], d['yr'][-1] - d['y'][-1]) * 1000:.1f} µm "
                 f"(엔코더 1칸 = {1000 / 216:.1f} µm)")

    (R / "SUMMARY.txt").write_text("\n".join(S) + "\n", encoding="utf-8")
    print("\n".join(S))
    print(f"\n그림과 SUMMARY.txt 저장: {R}/")


if __name__ == "__main__":
    main()
