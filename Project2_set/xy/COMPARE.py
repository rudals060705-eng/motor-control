# COMPARE : 여러 제어기 설정을 같은 경로에서 반복 실행하고 평균 ± 표준편차로 비교
#   설정은 gains.txt를 바탕으로 "키=값,키=값" 덮어쓰기로 준다. base = gains.txt 그대로.
#   실행마다 결과가 조금씩 다르므로(엔코더 양자화, 타이밍) 여러 번 돌려 분포로 비교한다.
#
# 실행 예:
#   python3 COMPARE.py paths/p6_xy50.txt base "CTRL=1" "DOB=1" "ADAPT=1" "CTRL=1,DOB=1" -n 3
#   python3 COMPARE.py paths/ex2_circle.txt base "USE_FF=0" "KC=40" -n 2
# 결과: COMPARE_<경로>_<시각>.csv (실행별 지표), 화면에 평균 ± 표준편차 표, 첫 실행끼리 겹친 HTML

import re
import subprocess
import sys
import time
from pathlib import Path
import numpy as np


def make_gains(spec, tag):
    g = Path("gains.txt").read_text()
    if spec != "base":
        for kv in spec.split(","):
            k, v = kv.split("=")
            k = k.strip()
            if re.search(rf"^{k}\s", g, flags=re.M):
                g = re.sub(rf"^{k}\s+\S+", f"{k} {v.strip()}", g, flags=re.M)
            else:
                g += f"\n{k} {v.strip()}\n"
    fn = f"/tmp/gains_cmp_{tag}.txt"
    Path(fn).write_text(g)
    return fn


def metrics(d):
    moving = (np.abs(d["vxr"]) + np.abs(d["vyr"])) > 0
    track = np.hypot(d["xr"] - d["x"], d["yr"] - d["y"])
    sat = np.mean((np.abs(d["ux"]) >= 99) | (np.abs(d["uy"]) >= 99)) * 100
    return dict(max_eps=np.max(d["eps"]), rms_eps=np.sqrt(np.mean(d["eps"][moving] ** 2)),
                max_track=np.max(track[moving]), end_err=track[-1], sat_pct=sat,
                late=int(np.sum(d["dt"] > 0.015)))


def main():
    args = sys.argv[1:]
    n = 3
    if "-n" in args:
        i = args.index("-n"); n = int(args[i + 1]); del args[i:i + 2]
    if len(args) < 2:
        sys.exit(__doc__ if __doc__ else "Usage: python3 COMPARE.py <path> <spec> [<spec> ...] [-n repeats]")
    path, specs = args[0], args[1:]
    stamp = time.strftime("%Y%m%d_%H%M%S")
    rows, firsts = [], []
    for si, spec in enumerate(specs):
        gfile = make_gains(spec, si)
        for r in range(n):
            out = f"CMP_{Path(path).stem}_{si}_{r}"
            res = subprocess.run(["sudo", "./XY_CONTROL", "path", path, "1", "-g", gfile, "-o", out],
                                 capture_output=True, text=True)
            if "CSV file created" not in res.stdout:
                print(res.stdout, res.stderr); continue
            time.sleep(0.5)
            d = np.genfromtxt(out + ".csv", delimiter=",", names=True, skip_header=1)
            m = metrics(d); m.update(spec=spec, run=r); rows.append(m)
            if r == 0:
                firsts.append(out + ".csv")
            print(f"  {spec:<22} #{r}: 최대 ε {m['max_eps']:.4f}, RMS ε {m['rms_eps']:.4f}, 최대 추종 {m['max_track']:.4f}")

    keys = ["max_eps", "rms_eps", "max_track", "end_err", "sat_pct"]
    names = ["최대 ε[mm]", "RMS ε[mm]", "최대 추종[mm]", "끝점[mm]", "포화[%]"]
    print(f"\n경로 {path}, 설정마다 {n}회 (평균 ± 표준편차)")
    print(f"{'설정':<22}" + "".join(f"{h:>20}" for h in names))
    for spec in specs:
        rs = [r for r in rows if r["spec"] == spec]
        line = f"{spec:<22}"
        for k in keys:
            v = np.array([r[k] for r in rs])
            line += f"{v.mean():>12.4f} ± {v.std():<6.4f}"
        print(line)
    with open(f"COMPARE_{Path(path).stem}_{stamp}.csv", "w") as f:
        f.write("spec,run," + ",".join(keys) + ",late\n")
        for r in rows:
            f.write(f"\"{r['spec']}\",{r['run']}," + ",".join(f"{r[k]:.5f}" for k in keys) + f",{r['late']}\n")
    subprocess.run(["python3", "PLOT_XY.py", *firsts, "-o", f"COMPARE_{Path(path).stem}_{stamp}_traj"],
                   capture_output=True, text=True)
    try:                                    # 평균 ± 표준편차 막대그래프
        import plotly.graph_objects as go
        fig = go.Figure()
        for k, nm in (("rms_eps", "RMS 윤곽오차"), ("max_eps", "최대 윤곽오차")):
            mu = [np.mean([r[k] for r in rows if r["spec"] == sp]) * 1000 for sp in specs]
            sd = [np.std([r[k] for r in rows if r["spec"] == sp]) * 1000 for sp in specs]
            fig.add_bar(x=specs, y=mu, error_y=dict(type="data", array=sd), name=nm)
        fig.update_layout(barmode="group", yaxis_title="µm", title=f"{path}: 설정별 평균 ± 표준편차 ({n}회)")
        fig.write_html(f"COMPARE_{Path(path).stem}_{stamp}_bar.html")
    except ImportError:
        pass
    print(f"COMPARE_{Path(path).stem}_{stamp}.csv, _bar.html(평균±표준편차), _traj.html(설정별 첫 실행 궤적) 저장")
    print("주의: 반복 간 차이는 그 실행 환경의 타이밍·양자화 변동이다. 모터 특성 변화에 대한 일반화는 MONTE_CARLO.py(시뮬레이터)로.")


if __name__ == "__main__":
    main()
