# MONTE_CARLO (시뮬레이터 전용) : 모터 파라미터를 정해진 범위에서 무작위로 뽑아 제어기 설정끼리 비교
#   "평가 당일 펌웨어가 이 범위 어딘가로 바뀐다"고 가정했을 때 각 설정의 윤곽오차 분포를 본다.
#   게인·FF는 gains.txt(원래 모터 기준) 그대로 두고, 시뮬레이터 모터만 바꾼다 (재측정 안 한 최악의 경우).
#   표본마다 모든 설정을 같은 모터로 돌리므로 짝지어 비교(paired)할 수 있다.
#
# 실행 (sim 빌드, PATH에 sim/bin): python3 MONTE_CARLO.py <경로> <설정> [<설정> ...] [-n 표본수] [-s 시드]
#   예) python3 MONTE_CARLO.py paths/ex2_circle.txt base "DOB=1" -n 8 -s 1
#       python3 MONTE_CARLO.py paths/ex2_circle.txt base "DOB=1" -n 10 -s 2 --range fw   (배포 펌웨어 범위)
# 결과: MC_<경로>_<시각>.csv (표본별 파라미터와 지표), 화면에 중앙값·사분위·짝 비교

import os
import subprocess
import sys
import time
from pathlib import Path
import numpy as np
from COMPARE import make_gains, metrics

# 범위 세트 (--range 로 선택)
#   basic : 실습 11 근처. kt=ke·J·데드존을 균등분포로 (처음 실험)
#   fw    : 배포 펌웨어 4종(Practice1~3, Project)을 덮는 범위. 펌웨어 간에 바뀐 것은 b와 J뿐이고
#           kt=ke=0.28, R=6은 같았으므로 b·J만 로그균등분포로 뽑고, 데드존은 0~3% (펌웨어에는 없지만 여유로)
RANGE_SETS = {
    "basic": {"KT": ("u", 0.22, 0.34), "J": ("u", 2.5e-4, 7.0e-4), "DZ": ("u", 0.0, 6.0)},
    "fw":    {"B": ("log", 7.5e-4, 8.0e-3), "J": ("log", 3.0e-4, 2.2e-3), "DZ": ("u", 0.0, 3.0)},
}
DELAY = (3.0, 10.0)         # 입력 지연 [ms] (두 축 공통)


def main():
    args = sys.argv[1:]
    n, seed = 8, 1
    rset = "basic"
    if "--range" in args:
        i = args.index("--range"); rset = args[i + 1]; del args[i:i + 2]
    RANGES = RANGE_SETS[rset]
    for flag in ("-n", "-s"):
        if flag in args:
            i = args.index(flag); v = int(args[i + 1]); del args[i:i + 2]
            n, seed = (v, seed) if flag == "-n" else (n, v)
    path, specs = args[0], args[1:]
    rng = np.random.default_rng(seed)
    gfiles = [make_gains(sp, f"mc{i}") for i, sp in enumerate(specs)]
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out = open(f"MC_{Path(path).stem}_{stamp}.csv", "w")
    keys = [f"{k}{a}" for a in (1, 2) for k in RANGES]
    out.write("sample," + ",".join(keys) + ",delay_ms,spec,max_eps,rms_eps,max_track,sat_pct\n")
    res = {sp: [] for sp in specs}
    for s in range(n):
        def draw(spec):
            kind, lo, hi = spec
            return float(np.exp(rng.uniform(np.log(lo), np.log(hi)))) if kind == "log" else float(rng.uniform(lo, hi))
        p = {f"{k}{a}": draw(RANGES[k]) for a in (1, 2) for k in RANGES}
        dl = rng.uniform(*DELAY)
        env = dict(os.environ, SIM_DELAY_MS=f"{dl:.2f}")
        for a in (1, 2):
            if f"KT{a}" in p: env[f"SIM_KT{a}"] = env[f"SIM_KE{a}"] = f"{p[f'KT{a}']:.4f}"
            if f"B{a}" in p: env[f"SIM_B{a}"] = f"{p[f'B{a}']:.6g}"
            env[f"SIM_J{a}"] = f"{p[f'J{a}']:.6g}"
            env[f"SIM_DZ{a}"] = f"{p[f'DZ{a}']:.2f}"
        for sp, gf in zip(specs, gfiles):
            o = f"MCRUN_{s}_{specs.index(sp)}"
            r = subprocess.run(["sudo", "./XY_CONTROL", "path", path, "1", "-g", gf, "-o", o],
                               capture_output=True, text=True, env=env)
            if "CSV file created" not in r.stdout:
                print(r.stdout); continue
            time.sleep(0.3)
            d = np.genfromtxt(o + ".csv", delimiter=",", names=True, skip_header=1)
            m = metrics(d); res[sp].append(m["rms_eps"])
            Path(o + ".csv").unlink()
            out.write(f"{s}," + ",".join(f"{p[k]:.6g}" for k in keys) +
                      f",{dl:.2f},\"{sp}\",{m['max_eps']:.5f},{m['rms_eps']:.5f},{m['max_track']:.5f},{m['sat_pct']:.2f}\n")
            out.flush()
            print(f"  표본 {s} {sp:<16} RMS ε {m['rms_eps'] * 1000:7.2f} µm")
    out.close()
    print(f"\n{path}, 범위 '{rset}', 표본 {n}개 (시드 {seed}), RMS 윤곽오차 [µm]")
    print(f"{'설정':<18}{'중앙값':>9}{'25%':>9}{'75%':>9}{'최대':>9}")
    for sp in specs:
        v = np.array(res[sp]) * 1000
        print(f"{sp:<18}{np.median(v):>9.2f}{np.percentile(v, 25):>9.2f}{np.percentile(v, 75):>9.2f}{v.max():>9.2f}")
    if len(specs) >= 2 and len(res[specs[0]]) == len(res[specs[1]]):
        a, b = np.array(res[specs[0]]), np.array(res[specs[1]])
        print(f"짝 비교: '{specs[1]}'이 '{specs[0]}'보다 작은 표본 {np.sum(b < a)}/{len(a)}개, "
              f"비율 중앙값 {np.median(b / a):.3f}")
    print(f"MC_{Path(path).stem}_{stamp}.csv 저장")


if __name__ == "__main__":
    main()
