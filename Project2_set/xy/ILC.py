# ILC : 반복 학습 제어 (Iterative Learning Control)
#   같은 경로를 여러 번 돌리면서, 지난 실행의 오차로 다음 실행의 보정 입력 표를 고친다.
#     u_{j+1}[k] = Q( u_j[k] + L · e_j[k + δ] )      (축마다, k = 샘플 번호)
#     e = 목표 위치 − 실제 위치 [mm],  L = ILC_GAIN × Kp [duty/mm],
#     δ = 앞당김 샘플 수 (모터 지연 보상), Q = 양방향 이동평균 (고주파 잡음이 쌓이지 않게)
#   보정 표는 XY_CONTROL -l 로 넣는다 (원래 제어기 출력에 더해짐).
#   같은 경로·같은 시작 조건에서만 의미가 있다 → 1단계 반복 실험용. 2단계 새 경로에는 바로 못 씀.
#   샘플 번호(10 ms 간격)로 정렬하므로, Pi에서 루프 지터가 크면(CSV dt 열) 회차 사이 정렬이 흐트러진다.
#   RMS는 이동 구간만으로 계산 (COMPARE.py와 같은 기준).
#
# 실행: python3 ILC.py <경로파일> [반복 횟수=6] [-g gains.txt]
# 결과: ILC_<경로>_iterN.csv (각 실행), ILC_<경로>_table.csv (마지막 보정 표), 반복별 지표

import re
import subprocess
import sys
import time
from pathlib import Path
import numpy as np

ILC_GAIN = 0.3      # L = ILC_GAIN × Kp
LEAD = 3            # δ [샘플] (≈ 지연 + 시정수 / 10 ms)
Q_WIN = 7           # Q 필터 이동평균 폭 [샘플]


def read_gains(fn):
    g = {}
    for line in Path(fn).read_text().splitlines():
        line = line.split("#")[0].split()
        if len(line) >= 2:
            try:
                g[line[0]] = float(line[1])
            except ValueError:
                pass
    return g


def run(path, gfile, out, table=None):
    cmd = ["sudo", "./XY_CONTROL", "path", path, "1", "-g", gfile, "-o", out]
    if table:
        cmd += ["-l", table]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if "CSV file created" not in r.stdout:
        sys.exit(r.stdout + r.stderr)
    time.sleep(0.5)
    return np.genfromtxt(out + ".csv", delimiter=",", names=True, skip_header=1)


def qfilter(x):
    k = np.ones(Q_WIN) / Q_WIN
    y = np.convolve(x, k, mode="same")
    return np.convolve(y[::-1], k, mode="same")[::-1]      # 앞뒤로 한 번씩 → 위상 지연 없음


def main():
    args = sys.argv[1:]
    gfile = "gains.txt"
    if "-g" in args:
        i = args.index("-g"); gfile = args[i + 1]; del args[i:i + 2]
    if not args:
        sys.exit("Usage: python3 ILC.py <path file> [iterations] [-g gains]")
    path = args[0]
    iters = int(args[1]) if len(args) > 1 else 6
    g = read_gains(gfile)
    L = [ILC_GAIN * g.get("X_KP", 100), ILC_GAIN * g.get("Y_KP", 100)]
    name = Path(path).stem
    table = None
    U = None
    print(f"ILC: {path}, {iters}회, L = {L[0]:.1f} / {L[1]:.1f} duty/mm, δ = {LEAD}, Q = {Q_WIN}")
    print(f"{'반복':>4}{'최대 ε[mm]':>12}{'RMS ε[mm]':>12}{'RMS 추종[mm]':>14}{'보정 최대[duty]':>16}")
    for j in range(iters):
        d = run(path, gfile, f"ILC_{name}_iter{j}", table)
        n = len(d)
        ex, ey = d["xr"] - d["x"], d["yr"] - d["y"]
        if U is None:
            U = np.zeros((2, n))
        U = U[:, :n] if U.shape[1] >= n else np.pad(U, ((0, 0), (0, n - U.shape[1])))
        mv = (np.abs(d["vxr"]) + np.abs(d["vyr"])) > 0          # 이동 구간만 (COMPARE.py와 같은 기준)
        print(f"{j:>4}{np.max(d['eps']):>12.4f}{np.sqrt(np.mean(d['eps'][mv]**2)):>12.4f}"
              f"{np.sqrt(np.mean(ex[mv]**2 + ey[mv]**2)):>14.4f}{np.max(np.abs(U)):>16.2f}")
        for k, e in enumerate((ex, ey)):
            shifted = np.concatenate((e[LEAD:], np.zeros(LEAD)))   # e[k + δ]
            U[k] = qfilter(U[k] + L[k] * shifted)
            U[k] = np.clip(U[k], -50, 50)
        table = f"ILC_{name}_table.csv"
        np.savetxt(table, U.T, delimiter=",", fmt="%.3f")
    print(f"마지막 보정 표: {table}")
    print(f"그래프: python3 PLOT_XY.py ILC_{name}_iter0.csv ILC_{name}_iter{iters - 1}.csv")


if __name__ == "__main__":
    main()
