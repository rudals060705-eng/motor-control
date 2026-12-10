# PLOT_XY : XY_CONTROL CSV를 그래프(HTML)와 지표로 정리
#   pos / sine 모드 : ① X·Y 위치-시간(목표 점선)  ② 위치 차이 X − Y          (문제 2)
#   vel 모드        : ① X·Y 속도-시간(목표 점선)  ② 속도 차이 vX − vY        (문제 3)
#   path 모드       : ① XY 궤적(목표 경로 점선, 가로세로 같은 비율)          (문제 4~7, 2단계)
#                     ② X·Y 위치-시간  ③ 윤곽오차-시간  + 지표 표
#   pos 모드로 50,50 스텝(문제 4)도 XY 궤적을 함께 그린다.
#   여러 CSV를 주면 같은 그래프에 겹쳐 비교 (예: FF 없음 vs 있음 vs CCC)
#
# 실행: python3 PLOT_XY.py a.csv [b.csv ...] [-o 이름]    → 이름.html 생성 + 지표 출력
# 필요: numpy, plotly  (Pi: sudo apt install python3-plotly)

import sys
from pathlib import Path
import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from plotly.colors import qualitative

COLORS = qualitative.Plotly


def read(fn):
    with open(fn) as f:
        head = f.readline().lstrip("# ").strip()
    d = np.genfromtxt(fn, delimiter=",", names=True, skip_header=1)
    mode = head.split()[0].split("=")[1] if head.startswith("mode=") else "?"
    return mode, head, d


def metrics(d, mode):
    """지표 사전 (단위 mm, s)"""
    m = {}
    t = d["t"]
    if mode == "path":
        moving = (np.abs(d["vxr"]) + np.abs(d["vyr"])) > 0
        m["이동 시간 [s]"] = float(t[moving][-1] - t[moving][0]) if moving.any() else 0.0
        m["최대 윤곽오차 [mm]"] = float(np.max(d["eps"]))
        m["RMS 윤곽오차 [mm]"] = float(np.sqrt(np.mean(d["eps"] ** 2)))
        m["최대 추종오차 [mm]"] = float(np.max(np.hypot(d["xr"] - d["x"], d["yr"] - d["y"])))
        m["끝점 오차 [mm]"] = float(np.hypot(d["xr"][-1] - d["x"][-1], d["yr"][-1] - d["y"][-1]))
    elif mode in ("pos", "sine"):
        for ax, c in (("X", "x"), ("Y", "y")):
            r = d[c + "r"][-1]
            if r != 0:
                os_ = (np.max(d[c] * np.sign(r)) - abs(r)) / abs(r) * 100
                m[f"{ax} 오버슈트 [%]"] = float(max(os_, 0))
                inside = np.abs(d[c] - r) <= 0.02 * abs(r)
                out = np.where(~inside)[0]
                m[f"{ax} 2% 정착시간 [s]"] = float(t[out[-1] + 1]) if len(out) and out[-1] + 1 < len(t) else (0.0 if not len(out) else float("nan"))
                m[f"{ax} 정상상태 오차 [mm]"] = float(np.mean(np.abs(r - d[c][t > t[-1] - 0.5])))
        m["최대 |X − Y| [mm]"] = float(np.max(np.abs(d["x"] - d["y"])))
        if abs(d["xr"][-1] - d["yr"][-1]) < 1e-9 and d["xr"][-1] != 0:     # 같은 목표 스텝: 대각선 이탈
            m["대각선에서 최대 이탈 [mm]"] = float(np.max(np.abs(d["x"] - d["y"])) / np.sqrt(2))
    elif mode == "vel":
        for ax, c in (("X", "vx"), ("Y", "vy")):
            ref = d[c + "r"][-1]
            ss = d[c][t > t[-1] - 1.0]
            m[f"{ax} 정상상태 속도 [mm/s]"] = float(np.mean(ss))
            m[f"{ax} 속도 리플(표준편차) [mm/s]"] = float(np.std(ss))
            if ref != 0:
                k = np.where(d[c] * np.sign(ref) >= 0.9 * abs(ref))[0]
                m[f"{ax} 90% 도달 시간 [s]"] = float(t[k[0]] - 0.5) if len(k) else float("nan")
        m["최대 |vX − vY| [mm/s]"] = float(np.max(np.abs(d["vx"] - d["vy"])))
    return m


def main():
    args = sys.argv[1:]
    out = None
    if "-o" in args:
        i = args.index("-o"); out = args[i + 1]; del args[i:i + 2]
    if not args:
        print("Usage: python3 PLOT_XY.py a.csv [b.csv ...] [-o name]")
        return
    runs = [(Path(f).stem, *read(f)) for f in args]
    mode = runs[0][1]
    xy = mode == "path" or any(abs(d["xr"][-1]) > 0 and abs(d["yr"][-1]) > 0 for _, md, _, d in runs if md == "pos")

    if mode == "vel":
        fig = make_subplots(rows=2, cols=1, subplot_titles=("속도 응답 (점선: 목표)", "속도 차이 vX − vY"), vertical_spacing=0.12)
    elif xy:
        fig = make_subplots(rows=2, cols=2, specs=[[{"rowspan": 2}, {}], [None, {}]],
                            subplot_titles=("XY 궤적 (점선: 목표 경로)", "위치-시간", "윤곽오차-시간" if mode == "path" else "위치 차이 X − Y"),
                            column_widths=[0.5, 0.5], horizontal_spacing=0.08)
    else:
        fig = make_subplots(rows=2, cols=1, subplot_titles=("위치 응답 (점선: 목표)", "위치 차이 X − Y"), vertical_spacing=0.12)

    print()
    for i, (name, md, head, d) in enumerate(runs):
        c = COLORS[i % len(COLORS)]
        t = d["t"]
        lab = name if len(runs) > 1 else ""
        if md == "vel":
            fig.add_scatter(x=t, y=d["vx"], name=f"{lab} vX", line=dict(color=c), row=1, col=1)
            fig.add_scatter(x=t, y=d["vy"], name=f"{lab} vY", line=dict(color=c, dash="dot"), row=1, col=1)
            fig.add_scatter(x=t, y=d["vxr"], name="목표", line=dict(color="gray", dash="dash"), showlegend=(i == 0), row=1, col=1)
            fig.add_scatter(x=t, y=d["vx"] - d["vy"], name=f"{lab} vX−vY", line=dict(color=c), row=2, col=1)
        elif xy:
            fig.add_scatter(x=d["xr"], y=d["yr"], name="목표 경로" if i == 0 else None, showlegend=(i == 0),
                            line=dict(color="gray", dash="dash"), row=1, col=1)
            fig.add_scatter(x=d["x"], y=d["y"], name=f"{lab} 실제 궤적", line=dict(color=c), row=1, col=1)
            fig.add_scatter(x=t, y=d["x"], name=f"{lab} X", line=dict(color=c), row=1, col=2)
            fig.add_scatter(x=t, y=d["y"], name=f"{lab} Y", line=dict(color=c, dash="dot"), row=1, col=2)
            if i == 0:
                fig.add_scatter(x=t, y=d["xr"], name="X 목표", line=dict(color="gray", dash="dash"), row=1, col=2)
                fig.add_scatter(x=t, y=d["yr"], name="Y 목표", line=dict(color="silver", dash="dash"), row=1, col=2)
            if md == "path":
                fig.add_scatter(x=t, y=d["eps"], name=f"{lab} 윤곽오차", line=dict(color=c), row=2, col=2)
            else:
                fig.add_scatter(x=t, y=d["x"] - d["y"], name=f"{lab} X−Y", line=dict(color=c), row=2, col=2)
        else:
            fig.add_scatter(x=t, y=d["x"], name=f"{lab} X", line=dict(color=c), row=1, col=1)
            fig.add_scatter(x=t, y=d["y"], name=f"{lab} Y", line=dict(color=c, dash="dot"), row=1, col=1)
            fig.add_scatter(x=t, y=d["xr"], name="목표", line=dict(color="gray", dash="dash"), showlegend=(i == 0), row=1, col=1)
            fig.add_scatter(x=t, y=d["x"] - d["y"], name=f"{lab} X−Y", line=dict(color=c), row=2, col=1)

        print(f"[{name}]  {head[:120]}")
        if "skx" in d.dtype.names:
            for ax, c, v in (("X", "skx", "vx"), ("Y", "sky", "vy")):
                jump = np.where(np.diff(d[c]) > 0)[0] + 1
                if len(jump):
                    lowv = np.sum(np.abs(d[v][jump]) < 1.0)
                    print(f"    !! {ax} 엔코더 누락 의심 {int(d[c][-1])}회 (그중 속도 < 1 mm/s, 즉 방향 전환 근처 {lowv}회: 보정 방향이 틀렸을 수 있음)")
        for k, v in metrics(d, md).items():
            print(f"    {k:<24} {v:.4f}")

    if xy:
        fig.update_yaxes(scaleanchor="x", scaleratio=1, row=1, col=1)
        fig.update_xaxes(title_text="X [mm]", row=1, col=1); fig.update_yaxes(title_text="Y [mm]", row=1, col=1)
        fig.update_xaxes(title_text="시간 [s]", row=2, col=2)
        fig.update_yaxes(title_text="mm", row=1, col=2); fig.update_yaxes(title_text="mm", row=2, col=2)
    else:
        fig.update_xaxes(title_text="시간 [s]", row=2, col=1)
        unit = "mm/s" if mode == "vel" else "mm"
        fig.update_yaxes(title_text=unit, row=1, col=1); fig.update_yaxes(title_text=unit, row=2, col=1)
    fig.update_layout(height=750, font=dict(size=13), hovermode="x unified" if not xy else "closest",
                      legend=dict(orientation="h", y=1.08))
    name = out or runs[0][0]
    if not name.endswith(".html"):
        name += ".html"
    fig.write_html(name)
    print(f"\nHTML file created: {name}")


if __name__ == "__main__":
    main()
