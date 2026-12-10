# AUTO_TUNE_PROJ: 실제 모터 step 응답으로 PID 게인을 자동 튜닝 (규칙 기반)
#   1. AUTO_CONTROL_PROJ(C)를 게인으로 실행 → 2. CSV에서 응답 특징과 A_k 계산
#   3. 응답을 진단해 다음 게인 결정 → 반복 (1분 이내) → 4. 튜닝 로그 CSV, 최종 게인 출력, 그래프
# 실행: python3 AUTO_TUNE_PROJ.py P I D [목표rev [실행시간s]]     예) python3 AUTO_TUNE_PROJ.py 100 100 100 10 5
# AUTO_CONTROL_PROJ, EVALUATOR.py, PROJECT_SCORE, PLOT_GRAPH_PROJ.py와 같은 폴더에 둘 것
#
# 방식: 점수 = A_k × (1 + 진동·넘침 벌점). 응답을 진단(stuck, unstable, slow, late, overshoot, ss_over 등)해
#   진단별 '게인 변경 후보'를 우선순위대로 시도. 기준보다 6% 넘게 좋아지면 채택, 아니면 다음 후보.
#   후보가 다 실패하면 변경 폭을 절반으로 → 충분히 작아지면 종료.
#   다음 게인은 항상 '직전 응답의 진단 + 현재 게인 × 배율'(또는 이번 튜닝에서 잰 값)로만 정해짐.
# 안전: run_motor()는 원본 그대로, safe_run()이 시간 제한·오류 처리. 실패 시 게인 0 실행으로 모터 정지.

import csv
import math
import os
import signal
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


# ===== 안전한 실행 =====
RUN_TIMEOUT = 10.0      # 1회 실행이 (실행 시간 + 이 값) [s]을 넘으면 중단
MIN_ROWS = 50           # CSV 행이 이보다 적으면 불완전한 측정
STOP_TIMEOUT = 2.0      # 정지 명령 하나를 기다리는 최대 시간 [s] (정상이면 1 s 미만)


class RunFailed(Exception):
    """실행 자체가 실패 (시간 초과, 오류 종료, CSV 없음) → 튜닝 중단"""


class BadData(Exception):
    """CSV는 있지만 측정이 불완전 → 그 실행만 제외"""


def stop_motor():
    """남은 제어 프로그램을 끝내고, 게인 0으로 0.2 s 실행해 PWM을 0으로 (소프트웨어 정지일 뿐이니 전원 스위치를 가까이)"""
    for cmd in (["sudo", "pkill", "-f", r"^\./AUTO_CONTROL_PROJ "],
                ["sudo", "./AUTO_CONTROL_PROJ", "1", "0.2", str(ENC_PER_REV), "0", "0", "0"]):
        try:
            subprocess.run(cmd, capture_output=True, text=True, timeout=STOP_TIMEOUT)
        except Exception:
            pass


def _on_alarm(signum, frame):
    raise TimeoutError


def safe_run(reference, gains, max_time, remaining=None):
    """run_motor()를 시간 제한·오류 처리와 함께 실행. 어떤 실패든 모터를 멈추고 RunFailed
    기다리는 최대 시간: max_time + RUN_TIMEOUT, 단 튜닝 제한 시간까지 남은 시간(remaining)을 넘지 않음"""
    limit = max_time + RUN_TIMEOUT
    if remaining is not None:
        limit = max(min(limit, remaining), 0.5)
    old = signal.signal(signal.SIGALRM, _on_alarm)
    signal.setitimer(signal.ITIMER_REAL, limit)
    try:
        csv_file = run_motor(reference, gains, max_time)
    except TimeoutError:
        stop_motor()
        raise RunFailed(f"시간 초과 ({limit:.1f} s 동안 끝나지 않음)")
    except SystemExit:                  # run_motor()는 오류 시 exit() 호출
        stop_motor()
        raise RunFailed("AUTO_CONTROL_PROJ가 오류로 종료됨 (위 출력 참고)")
    except Exception as e:
        stop_motor()
        raise RunFailed(f"실행 결과를 읽지 못함: {e!r}")
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, old)
    if not (csv_file.endswith(".csv") and Path(csv_file).is_file()):
        stop_motor()
        raise RunFailed(f"CSV 파일이 없음: {csv_file!r}")
    return csv_file


# ===== 튜닝 설정 =====
REFERENCE = 10              # 튜닝용 목표 위치 [rev]
MAX_TIME = 5                # 1회 실행 시간 [s] (A_k에 5~10 필요)
TIME_LIMIT = 60.0           # 전체 제한 시간 [s]
TIME_MARGIN = 1.0           # 제한 시간 여유 [s]
MAX_RUNS = 15               # 최대 실행 횟수 (안전장치)

# 응답 진단 기준
SS_TOL = 0.02       # 남은 오차 허용치 [rev] (약 4카운트)
OS_TOL = 2.0        # 넘침 허용치 [%]
OS_BAD = 25.0       # 넘침이 이 이상이면 불안정 [%]
OSC_BAD = 4         # 목표 도달 뒤 오차 부호가 이만큼 바뀌면 불안정
OSC_BAND = 0.01     # 이보다 작은 오차의 부호 변화는 엔코더 떨림으로 무시 [rev]
MOVE_MIN = 0.3      # 목표의 30%도 못 가면 '안 움직임'
MAX_SPEED = 6.39    # 최고 속도 [rev/s] 초깃값 (우리 모터 측정). 출력 포화로 달린 응답이 나오면 그 측정값을 씀(speed())
SS_WINDOW = 0.5     # 남은 오차를 보는 마지막 구간 [s]
HUNT_AMP = 0.02     # 불안정인데 마지막 2 s 오차 폭이 이 이하면 '목표 근처 헌팅'(I 원인) [rev]
WINDOW = 4.0        # A_k 적분 구간 길이 [s] (PROJECT_SCORE와 같음)

# 게인 변경 배율 (step_scale = 1일 때, 폭이 줄면 1에 가까워짐)
UP = {"P": 1.6, "I": 2.0, "D": 1.8}
DOWN = {"P": 0.65, "I": 0.5, "D": 0.55}
STUCK_UP = 2.5      # 안 움직일 때 P 배율
I_RATIO = 0.5       # I가 0일 때 처음 켜는 값 = P × I_RATIO
D_RATIO = 0.02      # D가 0일 때 처음 켜는 값 = P × D_RATIO
OUT_MAX = 100.0     # 출력 한계 (PWM ±100). P = 0이면 처음 오차에서 출력이 포화되는 P = OUT_MAX / 목표 거리로 켬
BRAKE_FRAC = 0.3    # 제동 시작 거리 (D/P)×최고속도의 목표: 목표 거리의 30%,
BRAKE_DIST = 0.5    #   단 이 거리 [rev] 이하 (실제 모터 15 rev: 2.65 rev → A_k 11.1, 0.5 rev 이하 → 8.5)
EARLY_BRAKE = 2.0   # 안 넘치는데 제동 시작 거리가 목표의 이 배수를 넘으면 '일찍 제동' → D↓
P_SPEED_CAP = 4.0   # P 속도 배율 상한
D_ZERO_DIST = 2.0 / 216     # 줄인 D의 제동 시작 거리가 2카운트보다 작으면 D = 0
BRACKET_GAP = 1.3   # '넘친 D/P'와 '안 넘친 D/P'의 비가 이보다 크면 다음 D/P는 두 값의 기하평균
SPEED_FLAT = 0.03   # 최고 속도 인정: 최고값의 3% 안에
SPEED_HOLD = 0.3    #   이 시간 [s] 이상 머묾 (= 출력 포화로 달림)
SPEED_WIN = 0.1     # 속도 계산 구간 [s]
FLAT_TOL = 0.03     # 점수 차이 ±3%는 '응답이 안 바뀜'(노이즈)
ESC_CAP = 8.0       # 보폭 가속 상한
RELIEF_TOL = 1.25   # 범위 밖 게인을 줄이는 변경은 최저 점수의 이 배수까지 채택
LATE_RATIO = 1.15   # 도달 시간이 최고 속도 최소 시간의 이 배수를 넘으면 '늦음'
IWIND_RATIO = 8.0   # I ≥ 이 배수 × P이고 크게 넘치면 windup
WRONG_FRAC = 0.3    # 1 s 뒤 목표 반대쪽으로 목표 거리의 이만큼 가 있으면 배선 반대로 보고 중단
CHATTER_AMP = 0.1   # '목표 근처 떨림' 진동 폭 상한 [rev] (실제 모터 P=1000에서 0.06 rev)
CHATTER_GAIN = 0.5  # 안정 → 떨림 응답으로 옮기려면 A_k가 기준의 이 배수 이하
RANGE_TOL = 1.25    # 범위 안으로 들어오는 변경은 점수가 기준의 이 배수 이하일 때만 채택
ESC_CAP_RELIEF = 4.0    # 범위 밖 게인을 줄일 때의 가속 상한
MOVED_TOL = 0.02    # 평평한 구간 채택 시 이동 비율 감소 허용
MIN_STEP_SCALE = 0.15   # 변경 폭이 이보다 작아지면 수렴
IMPROVE = 0.94      # 기준의 94% 미만이어야 개선 (같은 게인 반복 시 A_k가 5~10% 흔들림)
PEN_OSC = 0.05      # 벌점: 진동 1회 초과분마다 +5%
PEN_OS = 0.02       # 벌점: 넘침이 OS_TOL을 넘는 1%p마다 +2%
# 게인 범위: '이 밖으로 더 나가지 않음'만 뜻함 (P = 150이면 0.67 rev 안쪽에서만 비례 동작)
LIMITS = {"P": (0.1, 150.0), "I": (0.0, 500.0), "D": (0.0, 50.0)}

SEEN = []       # 이번 튜닝에서 측정된 (게인, 특징)
BASE_F = None   # 현재 기준점 응답의 특징


# ===== 응답 분석 =====
def analyze(csv_file):
    """CSV에서 step 응답 특징과 점수를 계산. 측정이 불완전하면 BadData"""
    try:
        t, position, target = ev.read_csv(csv_file)
    except Exception as e:
        raise BadData(f"CSV를 읽지 못함: {e}")
    if t.ndim != 1 or len(t) < MIN_ROWS:
        raise BadData(f"데이터 행이 {len(np.atleast_1d(t))}개뿐 (최소 {MIN_ROWS})")
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(position)) and np.all(np.isfinite(target))):
        raise BadData("NaN 또는 무한대 값이 있음")
    if np.any(np.diff(t) <= 0):
        raise BadData("시간이 증가하지 않는 구간이 있음")
    if target[0] == 0 or np.any(target != target[0]):
        raise BadData("목표값이 0이거나 실행 중 바뀜")
    if t[-1] < 0.9 * MAX_TIME:
        raise BadData(f"실행 시간이 {t[-1]:.2f} s로 짧음 (설정 {MAX_TIME} s)")
    R = abs(target[0])
    y = position * np.sign(target[0])   # 목표 방향을 +로
    err = R - y                         # +: 못 감, -: 지나침
    T = float(t[-1])
    dt = np.median(np.diff(t))

    reached = np.where(y >= 0.9 * R)[0]
    rise_time = float(t[reached[0]]) if len(reached) else None
    overshoot = max(0.0, (np.max(y) - R) / R * 100)
    tail = err[t >= T - SS_WINDOW]
    ss_err, ss_signed = float(np.mean(np.abs(tail))), float(np.mean(tail))

    osc = 0                             # 목표 도달 뒤 오차 부호가 바뀐 횟수 (작은 떨림 제외)
    if rise_time is not None:
        e = err[t >= rise_time]
        e = e[np.abs(e) > OSC_BAND]
        osc = int(np.sum(np.diff(np.sign(e)) != 0))

    a_k = ps.evaluate(t, position, target)
    if np.isnan(a_k):
        raise BadData("공식 A_k를 계산하지 못함 (실행 시간이 5~10 s가 아님)")
    a_k = float(a_k)
    # A_k = 정상상태 몫(남은 오차 × ∫t dt) + 과도 몫(도착 과정)
    a_ss = min(abs(ss_signed) * (T ** 2 - max(T - WINDOW, 0.0) ** 2) / 2, a_k)

    late = y[t >= 1.0]                  # 1 s 뒤 반대쪽으로 멀리 가 있으면 배선 반대
    wrong_dir = bool(len(late) and late[0] < -WRONG_FRAC * R)

    # 최고 속도: 0.1 s 구간 속도의 최고값. 그 근처에 0.3 s 이상 머물렀으면 '출력 포화 속도'(v_top)로 인정
    v_top, v_peak = None, 0.0
    k = max(1, int(round(SPEED_WIN / dt)))
    if len(t) > k:
        vel = (y[k:] - y[:-k]) / (t[k:] - t[:-k])
        vmax = float(np.max(vel))
        v_peak = max(vmax, 0.0)
        if vmax > 0:
            run_len = longest = 0
            for on in vel >= vmax * (1 - SPEED_FLAT):
                run_len = run_len + 1 if on else 0
                longest = max(longest, run_len)
            if longest * dt >= SPEED_HOLD:
                v_top = vmax

    penalty = PEN_OSC * max(0, osc - 1) + PEN_OS * max(0.0, overshoot - OS_TOL)
    return {"wrong_dir": wrong_dir, "v_top": v_top, "v_peak": v_peak,
            "cost": a_k * (1 + penalty), "a_k": a_k, "unstable": bool(osc >= OSC_BAD or overshoot > OS_BAD),
            "mean_err": float(ev.evaluate(t, position, target)),
            "overshoot": float(overshoot), "ss_err": ss_err, "ss_signed": ss_signed,
            "osc": osc, "rise_time": rise_time, "moved": float(np.max(y) / R),
            "target": float(R), "a_ss": a_ss, "a_tr": a_k - a_ss,
            "amp": float(np.max(np.abs(err[t >= T - 2.0])))}   # 마지막 2 s 오차 폭


def speed():
    """최고 속도: 출력 포화로 달린 최근 응답 3개의 중앙값, 없으면 MAX_SPEED"""
    vs = [f["v_top"] for _, f in SEEN if f["v_top"]]
    return float(np.median(vs[-3:])) if vs else MAX_SPEED


def brake_goal():
    return min(BRAKE_DIST, BRAKE_FRAC * abs(REFERENCE))


def slow_limit(target):
    """90% 도달이 이보다 늦으면 '느림': 최고 속도 최소 시간 × 1.2 + 0.2 s"""
    return abs(target) * 0.9 / speed() * 1.2 + 0.2


def int_dominated(state, gains):
    """적분 주도 넘침: P > 0, I ≥ IWIND_RATIO × P, 상태가 넘침 또는 지나친 채 멈춤"""
    return state in ("overshoot", "ss_over") and gains[0] > 0 and gains[1] >= IWIND_RATIO * gains[0]


def too_big(f):
    """'게인 과다' 증상: 불안정, 도달 뒤 진동 2회 이상, 넘침. 범위 밖 게인은 이 증상이 있을 때만 끌어내림"""
    return bool(f["unstable"] or f["osc"] >= 2 or f["overshoot"] > OS_TOL)


# ===== 진단 =====
def diagnose(f, gains):
    """응답 상태와 시도할 게인 변경 후보(우선순위순)를 반환"""
    global BASE_F
    BASE_F = f
    state, cands = _diagnose(f, gains)
    if gains[0] <= 0:           # P = 0: 먼저 P를 켬
        return state, ["P_zero"] + cands
    # 일찍 제동: 안 넘치고 도착 과정이 A_k 대부분인데 제동 시작 거리가 목표의 2배 넘음 → D_unbrake 먼저
    if (state in ("good", "late", "ss_over", "ss_error") and gains[2] > 0
            and f["overshoot"] <= OS_TOL and f["a_tr"] > f["a_ss"]
            and gains[2] / gains[0] * speed() > EARLY_BRAKE * brake_goal()):
        cands = to_front(cands, "D_unbrake")
    # 적분 주도 넘침: I ≥ 8P인데 넘치거나 지나친 채 멈춤(불안정 25%에는 못 미침) = 적분이 밀어 지나쳤고 P×오차로는 못 되돌림
    #   → P↑를 먼저, 그다음 I↓를 따로 시도 (I만 줄이면 미는 힘이 사라져 못 미친 채 멈춤)
    if int_dominated(state, gains):
        cands = to_front(to_front(cands, "I_down"), "Ponly_up")
    # I가 범위를 넘게 큰데 안 움직이거나 느림 → 첫 후보에 I↓를 묶음
    if state in ("stuck", "stuck_brake", "slow", "slow_brake") and gains[1] > LIMITS["I"][1]:
        cands = [cands[0] + "+I_down"] + cands
    # 범위 밖 게인 + 게인 과다 증상 → 그 게인을 줄이는 변경 먼저
    for i, k in enumerate("PID"):
        if gains[i] > LIMITS[k][1] and too_big(f):
            cands = to_front(cands, f"{k}_down")
    return state, cands


def to_front(cands, action):
    """action을 맨 앞으로. 맨 앞 묶음이 이미 action(또는 같은 게인의 _unbrake)을 포함하면 그대로"""
    if cands and "+" in cands[0]:
        parts = cands[0].split("+")
        if action in parts or (action.endswith("_down") and action.split("_")[0] + "_unbrake" in parts):
            return cands
    return [action] + [c for c in cands if c != action]


def _diagnose(f, gains):
    """위에서부터 먼저 해당하는 상태. '+' 후보는 같은 목적의 두 변경을 한 번에 시도"""
    if f["moved"] < MOVE_MIN:                           # 안 움직임
        if gains[2] > 0 and gains[0] > 0 and gains[2] / gains[0] * speed() >= f["target"]:
            # (D/P)×최고속도 ≥ 목표 거리 = 출발하자마자 제동
            return "stuck_brake", ["Ponly_up+D_unbrake", "D_unbrake", "Ponly_up+D_down", "D_down", "P_stuck"]
        return "stuck", ["P_stuck", "D_down"] if gains[2] > 0 else ["P_stuck"]
    if f["osc"] >= OSC_BAD or f["overshoot"] > OS_BAD:  # 불안정
        if f["amp"] <= HUNT_AMP and gains[1] > 0:
            return "hunting", ["I_down", "P_down", "D_up"]      # 목표 근처 몇 카운트 왕복 = 적분 원인
        if gains[0] > 0 and gains[1] >= IWIND_RATIO * gains[0]:
            return "windup", ["I_down+Ponly_up", "I_down", "Ponly_down+D_up", "P_down", "D_up"]
        return "unstable", ["Ponly_down+D_up", "P_down", "D_up", "I_down"]
    if f["rise_time"] is None or f["rise_time"] > slow_limit(f["target"]):   # 느림
        if gains[2] > 0 and f["overshoot"] == 0:
            return "slow_brake", ["Ponly_up+D_unbrake", "Ponly_up+D_down", "D_down", "Ponly_up", "I_up"]
        return "slow", ["Ponly_up", "D_down", "I_up"]
    if (f["overshoot"] <= OS_TOL and f["rise_time"] is not None     # 늦음: 최고 속도 최소 시간보다 15% 넘게 걸림
            and f["rise_time"] > LATE_RATIO * abs(f["target"]) * 0.9 / speed()):
        if gains[2] > 0 and f["a_tr"] > 2 * f["a_ss"]:
            return "late", ["Ponly_up+D_down", "D_down", "Ponly_up", "I_up"]     # 제동 과다
        if gains[2] <= 0 and f["a_tr"] >= f["a_ss"]:
            return "late_p", ["Ponly_up", "I_up"]                               # P 부족
    has_os, has_ss = f["overshoot"] > OS_TOL, f["ss_err"] > SS_TOL
    if has_os and has_ss:       # 둘 다면 A_k를 더 깎는 쪽이 원인
        cause = "ss" if f["a_ss"] >= f["a_tr"] else "os"
    else:
        cause = "os" if has_os else ("ss" if has_ss else None)
    if cause == "os":
        return "overshoot", ["D_up", "I_down", "P_down"]
    if cause == "ss":
        if f["ss_signed"] < 0:
            return "ss_over", ["D_up", "I_down", "P_down", "I_up"]      # 지나친 채 멈춤
        return "ss_error", ["I_up", "P_up", "D_down"]                   # 못 미친 채 멈춤 (데드존)
    if f["osc"] >= 2 or f["overshoot"] > OS_TOL / 2:
        return "good", ["P_down", "D_up", "I_up", "P_up"]
    return "good", ["P_up", "I_up", "D_up", "D_down"]


# ===== 게인 변경 =====
def apply_action(gains, action, step_scale, boost=1.0, esc=None):
    """변경 후보를 적용한 새 게인 (현재 값 × 배율). 범위 밖으로 더 나가거나 해당 없으면 원래 게인 그대로 반환"""
    if "+" in action:           # 묶음: 차례로 적용, 하나라도 막히면 전체 건너뜀
        g = list(gains)
        for part in action.split("+"):
            nxt = apply_action(g, part, step_scale, boost, esc)
            if nxt == g:
                return list(gains)
            g = nxt
        return g
    g = {"P": gains[0], "I": gains[1], "D": gains[2]}
    if action == "P_zero":
        return list(gains) if g["P"] > 0 else [round(OUT_MAX / abs(REFERENCE), 4), g["I"], g["D"]]
    if action == "D_unbrake":   # 제동 시작 거리가 brake_goal()이 되도록 D × (목표 ÷ 현재 제동 시작 거리)
        if g["P"] <= 0 or g["D"] <= 0:
            return list(gains)
        brake_err = g["D"] / g["P"] * speed()
        if brake_err <= brake_goal():
            return list(gains)
        g["D"] = refine_d(gains, g["P"], g["D"], g["D"] * brake_goal() / brake_err, "down")
        return [round(g["P"], 4), round(g["I"], 4), round(g["D"], 4)]
    name, way = ("P", "up") if action == "P_stuck" else action.split("_")
    couple = name == "P" and action != "P_stuck"   # P_up/P_down은 D도 같은 배율 (D/P 유지), Ponly는 P만
    if name == "Ponly":
        name = "P"
    old = g[name]
    if action == "P_stuck":
        new = old * (1 + (STUCK_UP - 1) * max(step_scale, 0.5) * boost)
    elif way == "up":
        if old <= 0:            # 0인 게인은 P에 비례한 값으로 켬
            new = g["P"] * (I_RATIO if name == "I" else D_RATIO) * step_scale
        else:
            new = old * (1 + (UP[name] - 1) * step_scale * boost)
            if name == "P":
                new = max(new, old * p_speed_factor(old))
    else:                       # 연속 성공 시 폭이 커짐 (최소 0.2배, 가속 구간은 더 작게)
        b = max(boost, esc[name]) if esc and old > LIMITS[name][1] else boost
        factor = max(0.2, 1 - (1 - DOWN[name]) * step_scale * min(b, 3.0))
        if b > 3.0:
            factor = 0.2 ** (b / 3.0)
        new = old * factor
        if name != "P" and new < 1e-4:
            new = 0.0
    if name == "D" and action in ("D_up", "D_down") and g["P"] > 0:
        new = refine_d(gains, g["P"], old, new, way)
    g[name] = new
    if couple and old > 0 and g["D"] > 0:
        g["D"] *= new / old
    before = dict(zip("PID", gains))
    if any((g[k] > LIMITS[k][1] and g[k] > before[k]) or (g[k] < LIMITS[k][0] and g[k] < before[k]) for k in g):
        return list(gains)
    return [round(g["P"], 4), round(g["I"], 4), round(g["D"], 4)]


def p_speed_factor(P):
    """기준 응답이 최고 속도의 일부로만 달렸으면 P를 (최고 속도 ÷ 이번 최고 속도)배까지 (상한 4배).
    P < 출력 포화 규모, 넘침 허용 안, 30% 이상 움직였을 때만. 아니면 1"""
    f = BASE_F
    if not f or P <= 0 or P >= OUT_MAX / abs(REFERENCE):
        return 1.0
    if f["overshoot"] > OS_TOL or f["moved"] < MOVE_MIN or f["v_peak"] <= 0:
        return 1.0
    return min(max(speed() / f["v_peak"], 1.0), P_SPEED_CAP)


def d_bracket(gains):
    """같은 P·I(±1%)에서 잰 응답으로 (넘친 D/P 최대, 안 넘친 D/P 최소). lo < hi일 때만"""
    P, I = gains[0], gains[1]
    if P <= 0:
        return None
    lo = hi = None
    for g, f in SEEN:
        if abs(g[0] - P) > 0.01 * P or abs(g[1] - I) > 0.01 * max(I, 1e-9):
            continue
        r = g[2] / g[0]
        if f["overshoot"] > OS_TOL or f["ss_signed"] < -SS_TOL:
            lo = r if lo is None else max(lo, r)
        elif not f["unstable"]:
            hi = r if hi is None else min(hi, r)
    return (lo, hi) if lo is not None and hi is not None and lo < hi else None


def refine_d(gains, P, old, new, way):
    """새 D 다듬기: (1) 넘친·안 넘친 D/P 사이가 넓으면 그 중간(기하평균, lo = 0이면 hi/2), 변경 방향과 맞을 때만
    (2) 줄인 D의 제동 시작 거리가 2카운트 미만이면 0"""
    br = d_bracket(gains) if gains[0] == P else None
    if br:
        lo, hi = br
        if hi > BRACKET_GAP * lo:
            cand = ((lo * hi) ** 0.5 if lo > 0 else hi * 0.5) * P
            if (way == "down" and cand < old) or (way == "up" and cand > old):
                new = cand
    if way == "down" and new / P * speed() < D_ZERO_DIST:
        new = 0.0
    return new


# ===== 채택 판단 =====
def in_limits(gains):
    return all(LIMITS[k][0] <= v <= LIMITS[k][1] for k, v in zip("PID", gains))


def is_relief(action, best_gains):
    """범위를 넘은 게인을 줄이는 변경인가"""
    for part in action.split("+"):
        name, way = part.split("_")
        name = "P" if name == "Ponly" else name
        if name in "PID" and way == "down" and best_gains["PID".index(name)] > LIMITS[name][1]:
            return True
    return False


def better(new_gains, f_new, best_gains, f_best, action=None, state=None, lowest=None):
    """새 응답이 기준보다 나은가 (안정 > 불안정, 같은 부류면 점수 6% 넘게 개선)"""
    if f_new["unstable"] != f_best["unstable"]:
        if f_best["unstable"]:
            return True
        # 안정 → 불안정은 '목표 근처 떨림'뿐이고 A_k가 절반 이하일 때만
        return f_new["overshoot"] <= OS_TOL and f_new["amp"] <= CHATTER_AMP and f_new["a_k"] <= CHATTER_GAIN * f_best["cost"]
    if in_limits(new_gains) != in_limits(best_gains) and too_big(f_best):
        return in_limits(new_gains) and f_new["cost"] <= f_best["cost"] * RANGE_TOL
    if f_new["cost"] < f_best["cost"] * IMPROVE:
        return True
    # 평평한 구간에서는 '나빠지지 않으면' 채택하는 경우 (최저 점수 기준이라 누적되지 않음)
    ref = lowest if lowest is not None else f_best["cost"]
    moved_ok = f_new["moved"] >= f_best["moved"] - MOVED_TOL
    not_worse = f_new["cost"] <= ref / IMPROVE and moved_ok
    if action and not f_new["unstable"] or (action and f_best["unstable"]):
        parts = action.split("+")
        if is_relief(action, best_gains) and too_big(f_best) and f_new["cost"] <= ref * RELIEF_TOL and moved_ok:
            return True
        if action == "P_zero" and f_new["cost"] <= ref * RANGE_TOL:
            return True
        # P가 출력 포화 규모보다 작으면 P를 조금 키워도 응답이 거의 안 바뀜 → 나빠지지 않으면 채택
        if ((state in ("slow", "slow_brake", "stuck", "stuck_brake") or int_dominated(state, best_gains))
                and best_gains[0] < OUT_MAX / abs(REFERENCE)
                and all(p in ("Ponly_up", "P_up", "P_stuck") for p in parts) and not_worse):
            return True
        if (state in ("stuck", "stuck_brake") and not_worse
                and all(p in ("P_stuck", "D_down", "D_unbrake", "Ponly_up", "I_down") for p in parts)):
            return True
    return False


# ===== 튜닝 =====
LOG_HEADER = ["run", "elapsed_s", "P", "I", "D", "A_k", "score", "A_k_transient", "A_k_steady", "amp_rev", "mean_err",
              "overshoot_%", "ss_err_rev", "osc", "rise_time_s", "state", "result",
              "best_P", "best_I", "best_D", "best_score", "next_action", "step_scale", "csv_file",
              "v_top_rev_s", "speed_used_rev_s"]


def tune(initial_gains, deadline=None, max_runs=MAX_RUNS):
    """초기 게인에서 시작해 제한 시간 안에 게인을 개선하고 (최종 게인, A_k) 반환"""
    t_start = time.time()
    if deadline is None:
        deadline = t_start + TIME_LIMIT
    log_name = time.strftime("TUNE_LOG_%Y%m%d_%H%M%S") + ".csv"
    log_file = open(log_name, "w", newline="")
    log = csv.writer(log_file)
    log.writerow(LOG_HEADER)
    SEEN.clear()

    def run(gains):
        """1회 실행. 측정이 불완전하면 f = None"""
        # 기다리는 시간은 제한 시각까지 남은 시간 - TIME_MARGIN(정지 명령용 여유)까지
        # (다음 실행 전에 '가장 오래 걸린 실행 + TIME_MARGIN'이 남았는지 확인하므로 정상 실행은 잘리지 않음)
        csv_file = safe_run(REFERENCE, gains, MAX_TIME, deadline - time.time() - TIME_MARGIN)
        csv_files.append(csv_file)
        try:
            f = analyze(csv_file)
        except BadData as e:
            print(f"-> 측정 불완전, 이 실행은 제외: {e}")
            return csv_file, None
        if f["wrong_dir"]:
            stop_motor()
            raise RunFailed("모터가 목표 반대 방향으로 이탈함 → 모터 두 선 또는 엔코더 A/B 연결을 확인하세요")
        SEEN.append((list(gains), f))
        rt = "-" if f["rise_time"] is None else f"{f['rise_time']:.2f}s"
        print(f"-> A_k = {f['a_k']:.4f}, score = {f['cost']:.4f}{' (unstable)' if f['unstable'] else ''} "
              f"[과도 {f['a_tr']:.3f} / 정상 {f['a_ss']:.3f}], OS = {f['overshoot']:.1f}%, "
              f"ss = {f['ss_err']:.4f} rev, osc = {f['osc']}, rise = {rt}")
        return csv_file, f

    def write_log(n, gains, f, state, result, best, action, scale, csv_file):
        feats = [""] * 10 if f is None else [
            f"{f['a_k']:.5f}", f"{f['cost']:.5f}", f"{f['a_tr']:.5f}", f"{f['a_ss']:.5f}", f"{f['amp']:.4f}",
            f"{f['mean_err']:.5f}", f"{f['overshoot']:.2f}", f"{f['ss_err']:.5f}", f["osc"],
            "" if f["rise_time"] is None else f"{f['rise_time']:.3f}"]
        log.writerow([n, f"{time.time() - t_start:.1f}", *gains, *feats, state, result, *best["gains"],
                      f"{best['f']['cost']:.5f}", action, f"{scale:.3f}", csv_file,
                      "" if f is None or f["v_top"] is None else f"{f['v_top']:.3f}", f"{speed():.3f}"])
        log_file.flush()        # 중간에 멈춰도 기록이 남도록

    best = None
    try:
        gains = list(initial_gains)             # 1회차: 평가자가 준 초기 게인
        csv_file, f = run(gains)
        if f is None:
            print("첫 실행 측정이 불완전 → 같은 게인으로 한 번 더 실행")
            csv_file, f = run(gains)
            if f is None:
                raise RunFailed("초기 게인의 응답을 측정하지 못함")
        best = {"gains": gains, "f": f}
        lowest = f["cost"]                      # 지금까지 본 최저 점수
        state, candidates = diagnose(f, best["gains"])
        tried, tested = set(), {tuple(gains)}   # 이 기준점에서 실패한 후보, 이미 실행한 게인
        step_scale, boost, last_accepted = 1.0, 1.0, None
        # 범위를 넘은 게인을 줄일 때의 가속 계수: 범위를 넘은 자릿수만큼 크게 시작
        esc = {k: min(1.0 + math.log10(gains[i] / LIMITS[k][1]), ESC_CAP_RELIEF) if gains[i] > LIMITS[k][1] else 1.0
               for i, k in enumerate("PID")}
        run_times, n = [], 1

        while True:
            next_gains, action = None, None
            for _ in range(8):                  # 후보가 다 실패하면 변경 폭을 줄여 다시
                for a in candidates:
                    if a in tried:
                        continue
                    g = apply_action(list(best["gains"]), a, step_scale, boost if a == last_accepted else 1.0, esc)
                    if tuple(g) in tested:      # 변화 없음 또는 이미 실행함
                        tried.add(a)
                        continue
                    next_gains, action = g, a
                    break
                if action:
                    break
                step_scale *= 0.5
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

            if f is None:                       # 측정 불완전 → 제외
                tried.add(action)
                boost, last_accepted = 1.0, None
                last_result = "excluded (bad data)"
                continue
            lowest = min(lowest, f["cost"])
            if not better(gains, f, best["gains"], best["f"], action, state, lowest):
                tried.add(action)               # 악화 → 기준점 유지, 다음 후보
                boost, last_accepted = 1.0, None
                last_result = "rejected"
                continue

            flat = abs(f["cost"] - best["f"]["cost"]) <= FLAT_TOL * best["f"]["cost"]
            prev_gains, prev_cost = best["gains"], best["f"]["cost"]
            best = {"gains": gains, "f": f}
            for part in action.split("+"):      # 범위 밖 게인 줄이기가 채택됐는데 개선이 작으면 다음 보폭 2배
                nm = part.split("_")[0]
                nm = "P" if nm == "Ponly" else nm
                if (part.endswith("_down") and nm in esc and prev_gains["PID".index(nm)] > LIMITS[nm][1]
                        and f["cost"] > 0.5 * prev_cost):
                    esc[nm] = min(esc[nm] * 2.0, ESC_CAP_RELIEF)
            for i, k in enumerate("PID"):
                if gains[i] <= LIMITS[k][1]:
                    esc[k] = 1.0
            state, candidates = diagnose(f, best["gains"])
            # 방금 성공한 변경을 먼저 다시 시도 (late/late_p는 진단 순서 그대로)
            if action in candidates and state not in ("late", "late_p"):
                candidates = to_front(candidates, action)
            tried.clear()
            # 같은 변경 연속 성공 → 더 크게, 응답이 거의 안 바뀐 채 채택 → 보폭 2배씩
            if flat:
                boost = min(max(boost, 1.0) * 2.0, ESC_CAP) if action == last_accepted else 2.0
            else:
                boost = min(boost * 1.6, 3.0) if action == last_accepted else 1.0
            last_accepted = action
            last_result = "accepted"

    except RunFailed as e:
        print(f"Stop: run failed - {e} → 결과는 실패 전까지 평가한 실행 중 최고 점수 게인")
        if best is None:
            raise
        log.writerow(["", f"{time.time() - t_start:.1f}", "", "", "", *[""] * 10,
                      "", "stop: run failed", *best["gains"], f"{best['f']['cost']:.5f}", str(e), "", "", "", ""])
    finally:
        log_file.close()

    # 최종 게인: 점수가 최저의 3% 안인 안정 응답 중 남은 오차가 가장 작은 것 (3% 안은 노이즈, 남은 오차는 재현됨)
    stable = [(f["cost"], g, f) for g, f in SEEN if not f["unstable"]]
    if stable:
        c_min = min(x[0] for x in stable)
        c, g, f = min([x for x in stable if x[0] <= c_min * (1 + FLAT_TOL)], key=lambda x: (x[2]["ss_err"], x[0]))
        if g != best["gains"]:
            print(f"최종 선택: 마지막 기준점(점수 {best['f']['cost']:.4f}) 대신 점수가 최저의 {FLAT_TOL * 100:.0f}% 안인 "
                  f"안정 응답 중 남은 오차가 가장 작은 응답(점수 {c:.4f}, 남은 오차 {f['ss_err']:.3f} rev, 게인 {g})을 사용")
            best = {"gains": g, "f": f}
    print(f"Tuning log: {log_name}")
    print(f"Best score  : {best['f']['cost']:.5f}{' (unstable: no stable response found)' if best['f']['unstable'] else ''}")
    return best["gains"], best["f"]["a_k"]


# ===== Run tuning and show the result =====
def parse_arg(text, name, check, msg):
    """숫자 입력 검사 (정수처럼 쓰면 정수로)"""
    try:
        v = float(text)
    except ValueError:
        raise ValueError(f"{name}가 숫자가 아님 ({text})")
    if not math.isfinite(v) or not check(v):
        raise ValueError(f"{name} {msg} ({text})")
    return int(v) if v == int(v) else v


if __name__ == "__main__":
    usage = "사용법: python3 AUTO_TUNE_PROJ.py P I D [목표rev [실행시간s]]   (예: python3 AUTO_TUNE_PROJ.py 100 100 100 10 5)"
    args = sys.argv[1:]
    try:
        if len(args) not in (3, 4, 5):
            raise ValueError(f"인자 개수가 {len(args)}개 (P I D 세 값, 뒤에 목표·실행시간은 선택)")
        init = [float(parse_arg(x, k, lambda v: v >= 0, "는 0 이상이어야 함 (음수면 방향이 반대인 제어)"))
                for k, x in zip("PID", args[:3])]
        if len(args) >= 4:
            REFERENCE = parse_arg(args[3], "목표 위치", lambda v: v != 0, "는 0이 아니어야 함")
        if len(args) == 5:
            MAX_TIME = parse_arg(args[4], "실행 시간", lambda v: 5 <= v <= 10, "은 5~10 s (A_k가 T-4 ~ T를 씀)")
    except ValueError as e:
        print(f"입력 오류: {e}\n{usage}")
        sys.exit(1)
    print(f"Initial gains: {init}")
    print(f"Tuning target: {REFERENCE} rev, run time T = {MAX_TIME} s")

    t_all = time.time()
    try:
        best_gains, best_score = tune(init)
    except KeyboardInterrupt:
        print("\n사용자 중단 → 모터 정지")
        stop_motor()
        sys.exit(1)
    except RunFailed as e:
        print(f"실행 실패: {e} → 모터 정지 후 종료")
        stop_motor()
        sys.exit(1)

    total = time.time() - t_all
    print("===== Result =====")
    print(f"Total time  : {total:.1f} s " + ("(제한 안)" if total <= TIME_LIMIT else f"*** 제한 {TIME_LIMIT:g} s 초과 ***"))
    print(f"Best gains  : P {best_gains[0]:g}, I {best_gains[1]:g}, D {best_gains[2]:g}")
    print(f"Best A_k    : {best_score:.5f}")
    print(f"Motor runs  : {len(csv_files)}")

    # Graph of all runs: run PLOT_GRAPH_PROJ.py with the CSV files
    html_name = time.strftime("TUNE_%Y%m%d_%H%M%S")     # Answer to "Enter the HTML file name"
    subprocess.run(["python3", "PLOT_GRAPH_PROJ.py"] + csv_files, input=html_name, text=True)
