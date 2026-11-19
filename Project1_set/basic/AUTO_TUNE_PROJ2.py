# AUTO_TUNE_PROJ2
# 기본형 PID C 코드(positionControl: 처음부터 적분, 오차 미분, 필터 없음, ±100 제한)에 맞춘 자동 튜너
#   - 기본 실행: 15분 장시간 탐색 (여러 시작점 + 마지막 검증)
#   - --eval    : 평가용 1분 튜닝
#   - --explore N : N분 탐색
# AUTO_TUNE_PROJ.py(개선형 C 코드용)와의 차이
#   - 기본형 C는 출발부터 적분이 쌓여(windup) I가 overshoot의 주원인 → I를 작게 시작, overshoot면 I부터 줄임
#   - 기본형 C의 D는 필터 없는 오차 미분 → 엔코더 노이즈에 민감하므로, 실제 모터에서 떨림이 보이면 D 상한(LIMITS)을 낮출 것
# Auto tuner: try gains on the real motor and find the best ones
#   1. Run AUTO_CONTROL_PROJ (C program) with gains, as root (sudo)
#   2. Read the step response from the CSV file and compute features
#      (overshoot, steady-state error, oscillation, rise time) and the project score A_k
#   3. Decide the next gains in tune() from these features (rule-based search) and repeat
#   4. Log every run (gains, features, decision) to a tuning-log CSV, print the final gains
#   5. Draw all runs in one HTML graph with PLOT_GRAPH_PROJ.py (legend: PID gains)
# Keep AUTO_CONTROL_PROJ, EVALUATOR.py, PROJECT_SCORE, PLOT_GRAPH_PROJ.py and this file in the same folder.
# Run: python3 AUTO_TUNE_PROJ2.py <P0> <I0> <D0>              (15분 탐색, 평가용 아님)
#      python3 AUTO_TUNE_PROJ2.py <P0> <I0> <D0> --explore 30   (30분 탐색)
#      python3 AUTO_TUNE_PROJ2.py <P0> <I0> <D0> --eval         (평가용 1분 튜닝)
#
# 튜닝 방식 요약
#   - 성능지표(비용): 평가 기준과 같은 A_k = ∫_{T-4}^{T} t·|e(t)| dt  (작을수록 좋음)
#   - 응답 진단: 안 움직임 / 불안정(진동·큰 overshoot) / overshoot / 정상상태 오차 / 느림 / 양호
#   - 진단별로 "어떤 게인을 어느 방향으로 바꿀지" 우선순위 목록을 만들고 하나씩 시도
#   - 비용이 좋아지면 채택(새 기준점), 나빠지면 기준점으로 돌아가 다음 후보 시도
#   - 모든 후보가 실패하면 변경 폭(step_scale)을 절반으로 줄임 → 폭이 충분히 작아지면 종료
#   - 다음 게인은 항상 "직전 응답의 측정값 + 현재 게인의 배율"로만 정해짐 (미리 정한 목표값 없음)

import csv
import os
import subprocess                   # Run a terminal command from Python
import sys
import time
from pathlib import Path
import numpy as np
import EVALUATOR as ev              # Evaluation program (EVALUATOR.py)
import PROJECT_SCORE as ps          # Project score program (PROJECT_SCORE module)

os.chdir(Path(__file__).parent)     # Work in this file's folder (AUTO_CONTROL_PROJ, CSV files)

if not Path("AUTO_CONTROL_PROJ").exists():     # Program not built yet
    print("Error: AUTO_CONTROL_PROJ not found. Build it first:")
    print("  gcc -o AUTO_CONTROL_PROJ AUTO_CONTROL_PROJ.c -lwiringPi")
    exit()

# ===== Settings for running the motor =====
ENC_PER_REV = 216   # Encoder counts per 1 rev

csv_files = []      # CSV files of all runs (for the graph)

def run_motor(reference, gains, max_time):
    """Run AUTO_CONTROL_PROJ once and return the CSV file name.
    reference: target position [rev], gains: [P, I, D], max_time: run time [s]"""
    command = ["sudo", "./AUTO_CONTROL_PROJ", str(reference), str(max_time), str(ENC_PER_REV)]
    for gain in gains:                      # Add 3 gains at the end (P, I, D)
        command.append(str(gain))
    print("Run:", " ".join(command))        # Same as typing it in the terminal

    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:              # AUTO_CONTROL_PROJ failed
        print(result.stdout)
        exit()

    time.sleep(1)                           # Wait until the motor stops
    return result.stdout.split()[-1]        # Last word: "20261101_204818_P10_I0_D0.csv"


# ===== Tuning settings (조정 가능) =====
DEFAULT_GAINS = [10, 0, 0]  # 인자가 없을 때 쓰는 초기 게인
REFERENCE = 10              # 튜닝용 목표 위치 [rev]
                            # 최고 속도로 1초 안팎에 도착하는 거리가 좋음: 이동 시간이 길면
                            # A_k가 게인으로 못 바꾸는 이동 구간에 좌우되어 튜닝 신호가 약해짐
MAX_TIME = 5                # 1회 실행 시간 [s] (A_k 계산에 5~10 필요, 짧을수록 시도 횟수 증가)
TIME_LIMIT = 60.0           # 자동 튜닝 전체 제한 시간 [s]
TIME_MARGIN = 1.0           # 제한 시간 여유 [s]
MAX_RUNS = 15               # 최대 실행 횟수 (안전장치)

# 응답 진단 기준
SS_TOL = 0.02       # 정상상태 오차 허용치 [rev] (약 4 카운트)
OS_TOL = 2.0        # overshoot 허용치 [%]
OS_BAD = 25.0       # 이 이상이면 불안정으로 판단 [%]
OSC_BAD = 4         # 정착 구간에서 오차 부호가 이만큼 바뀌면 진동으로 판단
OSC_BAND = 0.01     # 이보다 작은 오차의 부호 변화는 엔코더 떨림으로 보고 무시 [rev]
MOVE_MIN = 0.3      # 목표의 30%도 못 가면 "안 움직임"으로 판단
SLOW_RISE = 1.5     # 90% 도달 시간이 이보다 길면 "느림" [s] (MAX_SPEED가 없을 때)
MAX_SPEED = None    # 실제로 측정한 출력축 최고 속도 [rev/s]. 넣으면 "느림" 기준을 자동 계산
                    # (출력 100%로 달려도 걸리는 시간은 게인으로 못 줄이므로, 그 시간 + 여유를 기준으로 삼음)
SS_WINDOW = 0.5     # 정상상태 오차를 보는 마지막 구간 [s]
I_WINDUP = 0.05     # 불안정할 때 I > P × 이 값이면 I부터 줄임 (기본형 C는 windup이 커서 낮게)

# 게인 변경 배율 (step_scale = 1일 때). step_scale이 줄면 배율도 1에 가까워짐
UP = {"P": 1.6, "I": 2.0, "D": 2.5}      # 기본형 C: D 효과가 약해 크게 키움
DOWN = {"P": 0.65, "I": 0.3, "D": 0.55}  # 기본형 C: windup이 커서 I는 크게 줄임
STUCK_UP = 2.5      # 안 움직일 때 P 배율
I_RATIO = 0.03      # I가 0일 때 처음 켜는 값 = P × I_RATIO (기본형 C: 출발부터 적분되므로 작게)
                    # (C 코드가 목표 1 rev 안쪽에서만 적분하므로, 데드존을 빨리 넘으려면 I가 커야 함)
D_RATIO = 0.03      # D가 0일 때 처음 켜는 값 = P × D_RATIO
P_FLOOR = 1.0       # P가 0 이하로 주어졌을 때 시작할 값 (P=0이면 배율로는 못 키우므로)
MIN_STEP_SCALE = 0.15   # 변경 폭이 이보다 작아지면 수렴으로 보고 종료
IMPROVE = 0.99      # 비용이 기준의 99% 미만이어야 개선으로 인정 (노이즈 대비)

# 게인 범위 (C 코드의 PID 구현 단위에 맞게 조정)
LIMITS = {"P": (0.1, 500.0), "I": (0.0, 100.0), "D": (0.0, 20.0)}   # 기본형 C 기준으로 I 상한을 낮춤


def analyze(csv_file):
    """CSV에서 step 응답 특징과 비용(A_k)을 계산한다."""
    t, position, target = ev.read_csv(csv_file)
    r = target[0]
    sgn = np.sign(r) if r != 0 else 1.0
    y = position * sgn          # 목표 방향을 +로 맞춘 위치
    R = abs(r)
    err = R - y                 # +: 아직 못 감, -: 지나침

    reached = np.where(y >= 0.9 * R)[0]
    rise_time = float(t[reached[0]]) if len(reached) else None
    overshoot = max(0.0, (np.max(y) - R) / R * 100)
    moved = np.max(y) / R
    ss_err = float(np.mean(np.abs(err[t >= t[-1] - SS_WINDOW])))
    ss_signed = float(np.mean(err[t >= t[-1] - SS_WINDOW]))

    # 진동: 목표에 처음 도달한 뒤 오차 부호가 바뀐 횟수 (작은 떨림 제외)
    osc = 0
    if rise_time is not None:
        e = err[t >= rise_time]
        e = e[np.abs(e) > OSC_BAND]
        osc = int(np.sum(np.diff(np.sign(e)) != 0))

    a_k = ps.evaluate(t, position, target)
    if np.isnan(a_k):           # 실행 시간이 5~10 s가 아닐 때 대비
        f_t = t * np.abs(err)    # np.trapz는 numpy 2.x에서 없어져서 직접 사다리꼴 적분
        a_k = float(np.sum((f_t[1:] + f_t[:-1]) / 2 * np.diff(t)))

    return {"cost": float(a_k), "mean_err": float(ev.evaluate(t, position, target)),
            "overshoot": float(overshoot), "ss_err": ss_err, "ss_signed": ss_signed,
            "osc": osc, "rise_time": rise_time, "moved": float(moved)}


def slow_limit():
    """이 시간보다 늦게 90%에 도달하면 '느림'. 최고 속도를 알면 물리적 최소 시간 기준으로 계산."""
    if MAX_SPEED:
        return abs(REFERENCE) * 0.9 / MAX_SPEED * 1.3 + 0.3
    return SLOW_RISE


def diagnose(f, gains):
    """응답 상태를 판단하고, 시도할 게인 변경 후보를 우선순위대로 반환한다."""
    if f["moved"] < MOVE_MIN:
        return "stuck", ["P_stuck"]
    if f["osc"] >= OSC_BAD or f["overshoot"] > OS_BAD:
        if gains[1] > I_WINDUP * gains[0]:     # I가 P에 비해 크면 적분 누적이 원인일 가능성
            return "unstable", ["I_down", "P_down", "D_up"]
        return "unstable", ["P_down", "D_up", "I_down"]
    if f["rise_time"] is None or f["rise_time"] > slow_limit():  # 목표 근처까지도 못 감
        return "slow", ["P_up", "D_down", "I_up"]
    if f["overshoot"] > OS_TOL:
        if gains[1] > 0:            # 기본형 C: 이동 중 쌓인 적분이 overshoot의 주원인
            return "overshoot", ["I_down", "D_up", "P_down"]
        return "overshoot", ["D_up", "P_down"]
    if f["ss_err"] > SS_TOL:
        if f["ss_signed"] < 0:      # 목표를 지나친 채 멈춤 → 제동 강화가 먼저
            return "ss_over", ["D_up", "P_down", "I_up"]
        return "ss_error", ["I_up", "P_up", "D_down"]   # 못 미친 채 멈춤(데드존) → I
    return "good", ["P_up", "I_up", "D_up", "D_down"]


def apply_action(gains, action, step_scale, boost=1.0):
    """현재 게인에 변경 후보 하나를 적용한 새 게인을 반환한다 (배율 기반).
    boost: 같은 변경이 연속으로 성공하면 커지는 가속 계수"""
    g = {"P": gains[0], "I": gains[1], "D": gains[2]}
    if action == "P_stuck":
        g["P"] *= 1 + (STUCK_UP - 1) * max(step_scale, 0.5) * boost
    else:
        name, way = action.split("_")
        if way == "up":
            if g[name] <= 0:    # 0인 게인은 P에 비례한 값으로 처음 켬
                g[name] = g["P"] * (I_RATIO if name == "I" else D_RATIO) * step_scale
            else:
                g[name] *= 1 + (UP[name] - 1) * step_scale * boost
        else:
            g[name] *= 1 - (1 - DOWN[name]) * step_scale
            if name != "P" and g[name] < 1e-4:
                g[name] = 0.0
    for k in g:
        lo, hi = LIMITS[k]
        g[k] = min(max(g[k], lo), hi)
    return [round(g["P"], 4), round(g["I"], 4), round(g["D"], 4)]


def tune(initial_gains, deadline=None, max_runs=MAX_RUNS, tag="", history=None):
    """초기 게인에서 시작해 제한 시간 안에 응답 기반 규칙으로 게인을 개선한다.
    deadline: 끝나야 하는 시각(time.time() 기준). 없으면 지금부터 TIME_LIMIT
    history : 리스트를 주면 모든 실행의 (게인, 특징)을 추가 (탐색 모드용)"""
    t_start = time.time()
    if deadline is None:
        deadline = t_start + TIME_LIMIT
    log_name = time.strftime("TUNE2_LOG_%Y%m%d_%H%M%S") + tag + ".csv"
    log_file = open(log_name, "w", newline="")
    log = csv.writer(log_file)
    log.writerow(["run", "elapsed_s", "P", "I", "D", "A_k(cost)", "mean_err", "overshoot_%",
                  "ss_err_rev", "osc", "rise_time_s", "state", "result",
                  "best_P", "best_I", "best_D", "best_A_k", "next_action", "step_scale", "csv_file"])

    def run(gains):
        csv_file = run_motor(REFERENCE, gains, MAX_TIME)
        csv_files.append(csv_file)
        f = analyze(csv_file)
        if history is not None:
            history.append((list(gains), f))
        rt = "-" if f["rise_time"] is None else f"{f['rise_time']:.2f}s"
        print(f"-> A_k = {f['cost']:.4f}, OS = {f['overshoot']:.1f}%, "
              f"ss = {f['ss_err']:.4f} rev, osc = {f['osc']}, rise = {rt}")
        return csv_file, f

    def write_log(n, gains, f, state, result, best, action, scale, csv_file):
        log.writerow([n, f"{time.time() - t_start:.1f}", *gains, f"{f['cost']:.5f}",
                      f"{f['mean_err']:.5f}", f"{f['overshoot']:.2f}", f"{f['ss_err']:.5f}",
                      f["osc"], "" if f["rise_time"] is None else f"{f['rise_time']:.3f}",
                      state, result, *best["gains"], f"{best['f']['cost']:.5f}",
                      action, f"{scale:.3f}", csv_file])
        log_file.flush()        # 중간에 멈춰도 기록이 남도록 매번 저장

    # 1회차: 평가자가 준 초기 게인 그대로 실행
    gains = list(initial_gains)
    csv_file, f = run(gains)
    best = {"gains": gains, "f": f}
    state, candidates = diagnose(f, best["gains"])
    tried = set()               # 현재 기준점에서 이미 실패한 후보
    tested = {tuple(gains)}     # 이미 실행한 게인 (같은 게인 반복 실행 방지)
    step_scale = 1.0
    boost, last_accepted = 1.0, None
    run_times = []
    n = 1

    while True:
        # 다음 후보 선택 (실패한 후보는 건너뜀)
        next_gains, action = None, None
        for _ in range(8):      # 변경 폭을 줄여 가며 아직 안 해 본 게인을 찾음
            for a in candidates:
                if a in tried:
                    continue
                base = list(best["gains"])
                if base[0] <= 0:    # P = 0이면 배율로는 키울 수 없음
                    base[0] = P_FLOOR
                b = boost if a == last_accepted else 1.0
                g = apply_action(base, a, step_scale, b)
                if tuple(g) in tested:      # 변화 없음(예: D=0에서 D_down) 또는 이미 실행함
                    tried.add(a)
                    continue
                next_gains, action = g, a
                break
            if action:
                break
            step_scale *= 0.5   # 이 기준점에서 후보가 다 실패 → 변경 폭을 줄여 다시
            tried.clear()

        stop = None
        if action is None or (step_scale < MIN_STEP_SCALE and state == "good"):
            stop = "converged"
        elapsed = time.time() - t_start
        est = max(run_times) if run_times else MAX_TIME + 1.5
        if time.time() + est > deadline - TIME_MARGIN:
            stop = "time limit"
        if n >= max_runs:
            stop = "max runs"

        write_log(n, gains, f, state, "base" if n == 1 else last_result,
                  best, "stop: " + stop if stop else action, step_scale, csv_file)
        if stop:
            print(f"Stop: {stop} ({elapsed:.1f} s, {n} runs)")
            break

        print(f"[{state}] {action} (scale {step_scale:.2f}) -> next gains {next_gains}")
        t_run = time.time()
        gains = next_gains
        tested.add(tuple(gains))
        csv_file, f = run(gains)
        run_times.append(time.time() - t_run)
        n += 1

        if f["cost"] < best["f"]["cost"] * IMPROVE:     # 개선 → 새 기준점
            best = {"gains": gains, "f": f}
            state, candidates = diagnose(f, best["gains"])
            tried.clear()
            # 같은 변경이 연속 성공하면 더 크게 (예: P가 한참 작을 때 빨리 키움)
            boost = min(boost * 1.6, 3.0) if action == last_accepted else 1.0
            last_accepted = action
            last_result = "accepted"
        else:                                           # 악화 → 기준점 유지, 다음 후보
            tried.add(action)
            boost, last_accepted = 1.0, None
            last_result = "rejected"

    log_file.close()
    print(f"Tuning log: {log_name}")
    return best["gains"], best["f"]["cost"]


# ===== 장시간 탐색 모드 (--explore 분) =====
# 평가용이 아님: 수동 튜닝 전에 이 모터에서 어떤 게인 범위가 좋은지 파악하는 참고·검증용
#   1. 주어진 초기값에서 tune() 실행
#   2. 수렴하거나 SEG_MAX_RUNS에 도달하면 무작위 시작점에서 다시 tune() (국소 탐색의 한계 보완)
#   3. 마지막에 상위 게인을 여러 목표 거리로 다시 실행해 검증 (한 번 운 좋게 나온 값 걸러냄)
#   4. 모든 실행과 검증 결과를 EXPLORE_SUMMARY_*.csv로 저장
EXPLORE_MINUTES = 15                    # 기본 탐색 시간 [분]
SEG_MAX_RUNS = 20                       # 한 번의 tune()에서 최대 실행 횟수
VALIDATE_TOP = 3                        # 검증할 상위 게인 수
VALIDATE_REFS = [1.0, 0.5, -1.0]        # 검증 목표 = REFERENCE × 이 값들 (반대 방향 포함)
RAND_RANGE = {"P": (1.0, 200.0), "I": (0.02, 20.0), "D": (0.01, 3.0)}   # 무작위 시작점 범위 (기본형 C 기준)


val_files = []      # 검증 실행 CSV (탐색 모드 그래프용)


def random_gains(rng):
    """무작위 시작점 (로그 균등 분포, I와 D는 1/3 확률로 0)"""
    g = []
    for k in "PID":
        lo, hi = RAND_RANGE[k]
        if k != "P" and rng.random() < 1 / 3:
            g.append(0.0)
        else:
            g.append(round(float(np.exp(rng.uniform(np.log(lo), np.log(hi)))), 3))
    return g


def explore(initial_gains, minutes):
    import random
    rng = random.Random()
    t0 = time.time()
    run_cost = MAX_TIME + 1.5
    n_val = VALIDATE_TOP * len(VALIDATE_REFS)
    search_deadline = t0 + minutes * 60 - n_val * run_cost       # 검증 시간을 남겨 둠
    history = []
    seg = 0
    start = list(initial_gains)
    while time.time() + 2 * run_cost < search_deadline:
        seg += 1
        print(f"\n===== 탐색 구간 {seg}: 시작 게인 {start} "
              f"(남은 시간 {(search_deadline - time.time()) / 60:.1f}분) =====")
        tune(start, deadline=search_deadline, max_runs=SEG_MAX_RUNS,
             tag=f"_explore{seg}", history=history)
        start = random_gains(rng)

    # 같은 게인 중복 제거 후 비용 순 정렬
    best_by_gain = {}
    for g, f in history:
        k = tuple(g)
        if k not in best_by_gain or f["cost"] < best_by_gain[k]["cost"]:
            best_by_gain[k] = f
    ranked = sorted(best_by_gain.items(), key=lambda kv: kv[1]["cost"])

    # 검증: 상위 게인을 여러 목표 거리로 실행, |목표|로 나눈 비용의 평균으로 다시 순위
    print("\n===== 검증: 상위 게인을 여러 목표로 다시 실행 =====")
    # 서로 비슷한 게인만 검증하지 않도록, 이미 고른 것과 P·I·D가 모두 20% 이내면 건너뜀
    def similar(a, b):
        return all(abs(x - y) <= 0.2 * max(abs(x), abs(y), 1e-9) for x, y in zip(a, b))
    picks = []
    for g, f0 in ranked:
        if not any(similar(g, p) for p, _ in picks):
            picks.append((g, f0))
        if len(picks) >= VALIDATE_TOP:
            break
    validated = []
    val_files.clear()
    for g, f0 in picks:
        costs = []
        for m in VALIDATE_REFS:
            ref = round(REFERENCE * m, 3)
            csv_file = run_motor(ref, list(g), MAX_TIME)
            csv_files.append(csv_file)
            val_files.append(csv_file)
            f = analyze(csv_file)
            costs.append(f["cost"] / abs(ref))
            print(f"-> gains {list(g)}, ref {ref}: A_k/|r| = {costs[-1]:.5f}")
        validated.append((list(g), f0["cost"], costs, float(np.mean(costs))))
    validated.sort(key=lambda v: v[3])

    # 저장
    name = time.strftime("EXPLORE2_SUMMARY_%Y%m%d_%H%M%S.csv")
    with open(name, "w", newline="") as fp:
        wr = csv.writer(fp)
        wr.writerow(["# validation (sorted by mean A_k/|r|)"])
        wr.writerow(["P", "I", "D", "search_A_k"] + [f"A_k/|r| ref={REFERENCE * m:g}" for m in VALIDATE_REFS]
                    + ["mean_A_k/|r|"])
        for g, c0, costs, mean in validated:
            wr.writerow([*g, f"{c0:.5f}", *[f"{c:.5f}" for c in costs], f"{mean:.5f}"])
        wr.writerow([])
        wr.writerow(["# all tested gains (sorted by A_k at REFERENCE)"])
        wr.writerow(["P", "I", "D", "A_k", "overshoot_%", "ss_err_rev", "osc", "rise_time_s"])
        for g, f in ranked:
            wr.writerow([*g, f"{f['cost']:.5f}", f"{f['overshoot']:.2f}", f"{f['ss_err']:.5f}",
                         f["osc"], "" if f["rise_time"] is None else f"{f['rise_time']:.3f}"])

    print(f"\n===== 탐색 결과 ({(time.time() - t0) / 60:.1f}분, {len(history)}회 실행, "
          f"서로 다른 게인 {len(ranked)}개) =====")
    print("상위 10개 (목표 {} rev 기준 A_k):".format(REFERENCE))
    for g, f in ranked[:10]:
        print(f"  P {g[0]:g}, I {g[1]:g}, D {g[2]:g}  ->  A_k {f['cost']:.5f}, "
              f"OS {f['overshoot']:.1f}%, ss {f['ss_err']:.4f} rev")
    top = [g for g, f in ranked[:max(3, len(ranked) // 10)]]       # 상위 10% (최소 3개)
    for i, k in enumerate("PID"):
        vals = [g[i] for g in top]
        print(f"  상위권 {k} 범위: {min(vals):g} ~ {max(vals):g} (중앙값 {float(np.median(vals)):g})")
    print("검증 결과 (여러 목표에서 A_k/|r| 평균, 작을수록 좋음):")
    for g, c0, costs, mean in validated:
        print(f"  P {g[0]:g}, I {g[1]:g}, D {g[2]:g}  ->  {mean:.5f}")
    print(f"요약 저장: {name}")
    return (validated[0][0], validated[0][3]) if validated else (list(initial_gains), float("nan"))


# ===== Run tuning and show the result =====
if __name__ == "__main__":
    args = sys.argv[1:]
    minutes = EXPLORE_MINUTES               # 기본: 15분 탐색
    if "--eval" in args:                    # 평가용 1분 튜닝
        minutes = None
        args.remove("--eval")
    if "--explore" in args:                 # 예: python3 AUTO_TUNE_PROJ2.py 10 0 0 --explore 30
        i = args.index("--explore")
        minutes = float(args[i + 1]) if i + 1 < len(args) else EXPLORE_MINUTES
        args = args[:i] + args[i + 2:]
    if len(args) == 3:
        init = [float(x) for x in args]
    else:
        init = DEFAULT_GAINS
    print(f"Initial gains: {init}")

    if minutes:
        print(f"*** 장시간 탐색 모드: {minutes:g}분 (평가용 아님) ***")
        best_gains, best_score = explore(init, minutes)
    else:
        best_gains, best_score = tune(init)

    print("===== Result =====")
    print(f"Best gains  : P {best_gains[0]:g}, I {best_gains[1]:g}, D {best_gains[2]:g}")
    print(f"Best {'mean A_k/|r|' if minutes else 'A_k'}: {best_score:.5f}")
    print(f"Motor runs  : {len(csv_files)}")

    # Graph of all runs: run PLOT_GRAPH_PROJ.py with the CSV files
    html_name = time.strftime("TUNE_%Y%m%d_%H%M%S")     # Answer to "Enter the HTML file name"
    plot_files = val_files if minutes else csv_files     # 탐색 모드: 실행이 많으므로 검증 실행만 그림
    subprocess.run(["python3", "PLOT_GRAPH_PROJ.py"] + plot_files, input=html_name, text=True)
