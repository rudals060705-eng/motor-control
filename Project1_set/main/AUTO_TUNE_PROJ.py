# AUTO_TUNE_PROJ
# Auto tuner: try gains on the real motor and find the best ones
#   1. Run AUTO_CONTROL_PROJ (C program) with gains, as root (sudo)
#   2. Read the step response from the CSV file and compute features
#      (overshoot, steady-state error, oscillation, rise time) and the project score A_k
#   3. Decide the next gains in tune() from these features (rule-based search) and repeat
#   4. Log every run (gains, features, decision) to a tuning-log CSV, print the final gains
#   5. Draw all runs in one HTML graph with PLOT_GRAPH_PROJ.py (legend: PID gains)
# Keep AUTO_CONTROL_PROJ, EVALUATOR.py, PROJECT_SCORE, PLOT_GRAPH_PROJ.py and this file in the same folder.
# Run: python3 AUTO_TUNE_PROJ.py <P0> <I0> <D0>     (initial gains given by the evaluator)
#      python3 AUTO_TUNE_PROJ.py <P0> <I0> <D0> <목표 rev> <실행시간 s>   (튜닝용 목표·실행시간도 지정, 예: 100 100 100 10 5)
#      python3 AUTO_TUNE_PROJ.py <P0> <I0> <D0> <목표 rev>               (실행시간은 MAX_TIME 기본값)
#
# 튜닝 방식 요약
#   - 성능지표: 평가 기준과 같은 A_k = ∫_{T-4}^{T} t·|e(t)| dt (작을수록 좋음)
#     점수 = A_k × (1 + 진동·overshoot 벌점), 진동 OSC_BAD회 이상은 '불안정' 표시
#     A_k를 '과도 몫'(도착 과정)과 '정상상태 몫'(끝까지 남은 오차 × ∫t dt)으로 나눠 원인 판단에 씀
#   - 응답 진단: stuck / stuck_brake / hunting / windup / unstable / slow_brake / slow / late / late_p / overshoot / ss_over / ss_error / good
#     (넘침과 남은 오차가 함께 있으면 A_k를 더 깎는 쪽을 원인으로 봄)
#   - 진단별로 '어떤 게인을 어느 방향으로' 바꿀지 우선순위 목록을 만들고 하나씩 시도
#     같은 목적이라 서로 상쇄되지 않는 경우(unstable: P↓+D↑, slow_brake·stuck_brake: P↑+D↓,
#     I가 범위를 넘게 큰 slow: I↓+P↑)만 묶어서 먼저 시도
#   - P_up/P_down은 D도 같은 배율 → D/P 비율(제동 시작 위치) 유지. Ponly는 P만
#   - 점수가 기준의 IMPROVE배 미만이면 채택(새 기준점), 아니면 기준점으로 돌아가 다음 후보 시도
#   - 모든 후보가 실패하면 변경 폭(step_scale)을 절반으로 줄임 → 폭이 충분히 작아지면 종료
#   - LIMITS는 범위 밖으로 더 나가는 변경만 막음 (값을 상한·하한으로 잘라 붙이지 않음)
#   - 다음 게인은 항상 "직전 응답의 진단 + 현재 게인 × 규칙 배율"로만 정해짐 (미리 정한 목표값 없음)
#
# 극단적인 초기값 대응 (평가자가 0, 아주 큰 값, 한쪽만 극단인 값을 줄 때. 모두 '진단 + 현재 게인 × 배율'이고 정해 둔 게인으로 가지 않음)
#   - 응답이 안 바뀐 채 채택되면(점수 ±3%) 보폭을 2배씩 키움 → 한 번에 한 자릿수씩 줄이거나 키움
#   - 범위(LIMITS)를 자릿수로 넘은 게인은 처음 보폭도 그만큼 키움, 범위 밖 게인을 줄이는 변경은 점수가 최저의 1.25배까지 허용
#   - D가 극단적으로 커서 처음부터 제동이 걸리는 상태(stuck_brake): D × (목표의 30% ÷ 현재 제동 시작 오차) 배율로 한 번에 풂
#   - 아무 변화 없는 상태에서 서로 같은 목적인 변경은 한 번에 묶음 (P↑+D 풀기+I↓ 등)
#   - P가 0이면 배율로 키울 수 없어서, '처음 오차에서 출력이 포화되는 P(= 100 ÷ 목표 거리)'로만 켬. 그 뒤 P도 배율로 변함
#   - I가 P의 8배 이상이면서 크게 넘치면 windup으로 보고 I↓+P↑ 묶음, 넘침 없이 늦게 도착하면(late) 제동 과다로 보고 D↓
#   - 한계: 9회 안팎(제한 1분)이라 여러 게인이 동시에 극단이면 못 풀 수 있음 (예: P가 아주 작은데 I와 D가 모두 10000)
#
# 안전·검증 (run_motor()는 원본 그대로, safe_run()이 바깥에서 감쌈)
#   - 1회 실행이 MAX_TIME + RUN_TIMEOUT을 넘거나 오류로 끝나면: 제어 프로그램 종료 → 게인 0 실행으로 PWM 0
#     → 지금까지의 최고 게인으로 결과 출력, 로그에 사유 기록 (Ctrl+C도 같은 정지 처리)
#   - CSV가 없거나, 행 부족·NaN·시간 역행·실행 시간 부족·공식 A_k 계산 불가이면 그 실행만 제외 (로그에 excluded)
#   - 시작 전에 입력(초기 게인은 유한한 0 이상, 목표는 0이 아닌 수, 실행 시간은 5~10 s)을 검사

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


# ===== 안전한 실행: run_motor()는 원본 그대로 두고 바깥에서 감쌈 =====
RUN_TIMEOUT = 10.0      # 1회 실행이 (실행 시간 + 이 값) [s]을 넘으면 멈춘 것으로 보고 중단
MIN_ROWS = 50           # CSV 데이터가 이보다 적으면 불완전한 측정으로 보고 튜닝에서 제외


class RunFailed(Exception):
    """제어 프로그램 실행 자체가 실패 (시간 초과, 오류 종료, CSV 없음) → 튜닝 중단"""


class BadData(Exception):
    """CSV는 있지만 측정이 불완전 (행 부족, NaN, 시간 역행 등) → 그 실행만 제외하고 계속"""


def stop_motor():
    """비정상 종료 뒤 모터를 확실히 멈춤.
    1) 남아 있는 제어 프로그램을 끝냄 (sudo 아래에서 돌던 ./AUTO_CONTROL_PROJ)
    2) 게인 0으로 0.2 s 실행 → 제어 입력 0 → 두 PWM 핀 모두 0 출력
    ※ 소프트웨어 정지일 뿐이므로, 실습 장비의 전원 스위치(물리적 정지)를 손 닿는 곳에 둘 것"""
    for cmd in (["sudo", "pkill", "-f", r"^\./AUTO_CONTROL_PROJ "],
                ["sudo", "./AUTO_CONTROL_PROJ", "1", "0.2", str(ENC_PER_REV), "0", "0", "0"]):
        try:
            subprocess.run(cmd, capture_output=True, text=True, timeout=5)
        except Exception:
            pass                        # 한쪽이 실패해도 다음 정지 명령은 계속 시도


def _on_alarm(signum, frame):
    raise TimeoutError


def safe_run(reference, gains, max_time):
    """run_motor()를 시간 제한·오류 처리와 함께 실행하고, CSV 파일이 실제로 있는지 확인한다.
    어떤 실패든 stop_motor()로 정지 처리한 뒤 RunFailed를 낸다.
    기다리는 최대 시간은 max_time + RUN_TIMEOUT [s]"""
    limit = max_time + RUN_TIMEOUT
    old = signal.signal(signal.SIGALRM, _on_alarm)
    signal.alarm(int(math.ceil(limit)))
    try:
        csv_file = run_motor(reference, gains, max_time)
    except TimeoutError:
        stop_motor()
        raise RunFailed(f"시간 초과 ({limit:g} s 동안 끝나지 않음)")
    except SystemExit:                  # run_motor()는 제어 프로그램이 오류로 끝나면 exit() 호출
        stop_motor()
        raise RunFailed("AUTO_CONTROL_PROJ가 오류로 종료됨 (위 출력 참고)")
    except Exception as e:              # 출력이 비어 파일명을 못 읽은 경우 등
        stop_motor()
        raise RunFailed(f"실행 결과를 읽지 못함: {e!r}")
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, old)
    if not (csv_file.endswith(".csv") and Path(csv_file).is_file()):
        stop_motor()                    # 프로그램은 끝났더라도 같은 정지 처리
        raise RunFailed(f"CSV 파일이 없음: {csv_file!r}")
    return csv_file


# ===== Tuning settings (조정 가능) =====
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
SLOW_RISE = 1.5     # MAX_SPEED가 없을 때만: 목표 10 rev에서 90% 도달이 이보다 길면 "느림" [s] (거리에 비례)
MAX_SPEED = 6.39    # 실제로 측정한 출력축 최고 속도 [rev/s]. 넣으면 "느림" 기준을 자동 계산
                    # (출력 100%로 달려도 걸리는 시간은 게인으로 못 줄이므로, 그 시간 + 여유를 기준으로 삼음)
SS_WINDOW = 0.5     # 정상상태 오차를 보는 마지막 구간 [s]
HUNT_AMP = 0.02     # 불안정 판정 후, 마지막 2 s 오차 폭이 이 이하 [rev]면 '목표 근처 헌팅'(I 원인)
                    # 이보다 크면 '큰 진동'(P 과다·D 부족 원인)
WINDOW = 4.0        # A_k 적분 구간 길이 [s] (T-4 ~ T, PROJECT_SCORE와 같음)

# 게인 변경 배율 (step_scale = 1일 때). step_scale이 줄면 배율도 1에 가까워짐
UP = {"P": 1.6, "I": 2.0, "D": 1.8}
DOWN = {"P": 0.65, "I": 0.5, "D": 0.55}
STUCK_UP = 2.5      # 안 움직일 때 P 배율
I_RATIO = 0.5       # I가 0일 때 처음 켜는 값 = P × I_RATIO
                    # (C 코드는 멈춘 채 남은 오차에만 적분하므로, 데드존을 빨리 넘으려면 I가 커야 함)
D_RATIO = 0.02      # D가 0일 때 처음 켜는 값 = P × D_RATIO
OUT_MAX = 100.0     # C 코드의 출력 한계 (PWM ±100)
                    # P가 0이면 배율로는 키울 수 없어 '규모'를 물리에서 가져옴: 처음 오차(목표 거리)에서 출력이
                    # 딱 포화되는 P = OUT_MAX / 목표 거리. 목표 거리로 정해지는 값이지 튜닝 목표값이 아니고,
                    # 이후 게인은 모두 응답 진단 + 배율로 정해짐
BRAKE_FRAC = 0.3    # D_unbrake: 제동이 남은 거리 '목표의 30%'부터 걸리도록 D를 줄임 (처음부터 제동 걸리는 상태 해소용)
FLAT_TOL = 0.03     # 채택된 변경 뒤 점수가 ±3% 안이면 '응답이 안 바뀜'(정보 없음)으로 보고 보폭을 키움
ESC_CAP = 8.0       # 보폭 키우기 상한 (boost 값)
ESC_INIT = True         # 범위를 넘은 자릿수만큼 첫 보폭 키움 (10배 밖이면 보폭 2배, 100배 밖이면 3배 ...)
RELIEF_TOL = 1.25       # 범위 밖 게인을 줄이는 변경의 채택 허용폭 (지금까지 본 최저 점수 대비)
LATE_RATIO = 1.15       # 도달 시간이 '최고 속도 최소 시간'의 이 배수를 넘으면(넘침 없고 과도 몫이 큼) 제동 과다로 봄
IWIND_RATIO = 8.0       # I가 P의 이 배수 이상이면 큰 넘침의 원인을 적분 쌓임(windup)으로 봄
PICK_LOWEST = True      # 최종 게인: 실행한 응답 중 점수가 가장 낮은 안정 응답 (False면 '마지막으로 채택된 기준점')
                        # (범위 안으로 들어오는 변경을 따라가다 점수가 나빠진 채 끝나는 일을 막음)
WRONG_FRAC = 0.3        # 1 s 뒤 목표 반대쪽으로 이만큼(목표 거리 대비) 가 있으면 방향 반대로 보고 중단
CHATTER_AMP = 0.1       # '목표 근처 떨림' 판정의 진동 폭 상한 [rev] (실제 모터에서 P=1000일 때 0.06 rev 관측)
CHATTER_GAIN = 0.5      # 안정한 기준에서 '목표 근처 떨림' 응답으로 옮기려면 A_k가 기준 점수의 이 배수 이하여야 함
RANGE_TOL = 1.25    # 범위 안으로 들어오는 변경은 점수가 기준의 1.25배 이하일 때만 채택 (범위 안 선호는 하되 점수를 크게 희생하지 않음)
ESC_CAP_RELIEF = 4.0    # 범위 밖 게인을 줄일 때의 상한 (한 번에 범위 아래로 너무 지나치지 않게)
MOVED_TOL = 0.02        # 평평한 구간 채택 시 '이동 비율'이 이만큼 줄어드는 것은 마찰 차이로 보고 허용
MIN_STEP_SCALE = 0.15   # 변경 폭이 이보다 작아지면 수렴으로 보고 종료
IMPROVE = 0.94      # 점수가 기준의 94% 미만이어야 개선으로 인정
                    # (같은 게인을 반복 실행하면 A_k가 실제 모터에서 5~10% 흔들림 → 6% 미만의 개선은 노이즈일 수 있으나, 이보다 높이면 진짜 개선도 놓침)

# 점수 벌점 (A_k만 보면 진동하는 게인이 이동 구간 덕분에 더 낮게 나올 수 있음)
PEN_OSC = 0.05      # 진동(부호 변화) 1회 초과분마다 +5%
PEN_OS = 0.02       # overshoot가 OS_TOL을 넘는 1%p마다 +2%

# 게인 범위 (C 코드의 PID 구현 단위에 맞게 조정)
# 범위는 '이 밖으로 더 나가지 않음'만 뜻함 (평가자 초기값이 밖이어도 그대로 실행하고, 규칙 배율로 조금씩 들어옴)
# P 상한 근거: C 코드 출력은 PWM 0~100이므로 오차가 100/P [rev]보다 크면 항상 최대 출력.
#   P = 150이면 0.67 rev 안쪽에서만 비례 동작 (최고속도 6.39 rev/s로 약 0.1 s 구간).
#   이보다 키우면 거의 on/off 동작이 되어 A_k로 구분이 안 되고 진동만 늘어남
LIMITS = {"P": (0.1, 150.0), "I": (0.0, 500.0), "D": (0.0, 50.0)}


def analyze(csv_file):
    """CSV에서 step 응답 특징과 비용(A_k)을 계산한다. 측정이 불완전하면 BadData."""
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
        raise BadData(f"실행 시간이 {t[-1]:.2f} s로 짧음 (설정 {MAX_TIME} s) → 중간에 끊긴 측정")
    r = target[0]
    sgn = np.sign(r)            # 위에서 r = 0은 걸러짐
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
    if np.isnan(a_k):           # 공식 점수를 못 구하면 다른 방식으로 대신 계산하지 않고 그 실행을 제외
        raise BadData("공식 A_k를 계산하지 못함 (실행 시간이 5~10 s가 아닌 측정)")

    # A_k를 원인별로 나눔: 끝까지 남은 오차가 적분 구간 전체에 남긴 몫(정상상태 몫)과 나머지(과도 몫)
    #   정상상태 몫 = |남은 오차| × ∫_{T-4}^{T} t dt = |남은 오차| × (T² − (T−4)²) / 2
    T = float(t[-1])
    a_ss = min(abs(ss_signed) * (T ** 2 - max(T - WINDOW, 0.0) ** 2) / 2, float(a_k))
    a_tr = float(a_k) - a_ss
    # 진동 폭: 마지막 2 s 동안 오차의 최대 크기 (헌팅인지 큰 진동인지 구분)
    amp = float(np.max(np.abs(err[t >= T - 2.0])))

    # 방향 반대 의심: 1 s가 지났는데 목표 반대쪽으로 목표 거리의 WRONG_FRAC 이상 가 있음
    #   (모터 두 선이나 엔코더 A/B가 바뀌면 오차가 커질수록 출력이 커지는 되먹임이라 어떤 게인이든 최고 속도로 달아남)
    late = y[t >= 1.0]
    wrong_dir = bool(len(late) and late[0] < -WRONG_FRAC * R)

    penalty = PEN_OSC * max(0, osc - 1) + PEN_OS * max(0.0, overshoot - OS_TOL)
    return {"wrong_dir": wrong_dir, "cost": float(a_k) * (1 + penalty), "a_k": float(a_k), "unstable": bool(osc >= OSC_BAD or overshoot > OS_BAD),
            "mean_err": float(ev.evaluate(t, position, target)),
            "overshoot": float(overshoot), "ss_err": ss_err, "ss_signed": ss_signed,
            "osc": osc, "rise_time": rise_time, "moved": float(moved),
            "target": float(R), "a_ss": a_ss, "a_tr": a_tr, "amp": amp}


def slow_limit(target):
    """이 시간보다 늦게 90%에 도달하면 '느림' (목표 거리에 비례).
    최고 속도로 0.9×|목표|를 가는 시간(물리적 최소) × 1.2 + 가속·제동 여유 0.2 s
    예) 6.39 rev/s: 1 rev → 0.37 s, 5 rev → 1.05 s, 10 rev → 1.89 s"""
    if MAX_SPEED:
        return abs(target) * 0.9 / MAX_SPEED * 1.2 + 0.2
    return SLOW_RISE * abs(target) / 10     # MAX_SPEED가 없으면 10 rev 기준 SLOW_RISE에 비례


def diagnose(f, gains):
    """응답 상태를 판단하고, 시도할 게인 변경 후보를 우선순위대로 반환한다."""
    state, cands = _diagnose(f, gains)
    if gains[0] <= 0:           # P = 0: 어떤 진단이든 먼저 P를 켬 (D·I만으로는 위치를 제어할 수 없고, 배율로는 P를 키울 수 없음)
        return state, ["P_zero"] + cands
    # I가 범위를 넘게 큰 경우, 그 상태의 첫 후보(출발·가속을 돕는 변경)에 I↓를 묶어서 한 번에 시도
    #  - 안 움직임(stuck): I는 움직인 뒤에야 문제가 되지만 시간이 부족해 같이 처리
    #  - 느림(slow): 적분이 출력을 가득 채워 P가 할 일이 없는 상태 → I↓와 P↑ 모두 '적분 주도 응답'을 '비례 주도 응답'으로 옮김
    if state in ("stuck", "stuck_brake", "slow", "slow_brake") and gains[1] > LIMITS["I"][1]:
        cands = [cands[0] + "+I_down"] + cands
    # 초기값이 범위 밖이면 그 게인을 범위 쪽으로 줄이는 변경을 먼저 시도 (배율로 조금씩, 강제 이동 없음)
    for i, k in enumerate("PID"):
        if gains[i] > LIMITS[k][1]:
            cands = to_front(cands, f"{k}_down")
    return state, cands


def to_front(cands, action):
    """action을 후보 맨 앞으로. 단, 맨 앞이 action을 포함하는 묶음이면(예: 'Ponly_up+D_down'에 대한 'D_down') 그대로 둠"""
    if cands and "+" in cands[0]:
        parts = cands[0].split("+")
        # D_unbrake도 'D를 줄이는 변경'이라 D_down을 대신함
        if action in parts or (action.endswith("_down") and action.split("_")[0] + "_unbrake" in parts):
            return cands
    return [action] + [c for c in cands if c != action]


def _diagnose(f, gains):
    """상태 판단 (위에서부터 먼저 해당하는 것). 후보에 '+'가 있으면 두 게인을 한 번에 바꾸는 묶음 시도:
    서로 같은 목적이라 상쇄되지 않는 조합만 묶고, 거절되면 다음 후보(하나씩)로 넘어감"""
    # 1) 거의 안 움직임: 미는 힘이 데드존(정지 마찰)도 못 넘음
    if f["moved"] < MOVE_MIN:
        # D가 크면 출발하자마자 제동이 걸려 못 움직일 수 있음: 제동은 오차가 (D/P)×속도보다 작아질 때 시작하므로
        # (D/P)×최고속도 ≥ 목표 거리면 처음부터 제동 → D를 먼저 줄임 (MAX_SPEED를 알 때만 판단 가능)
        if gains[2] > 0 and MAX_SPEED and gains[0] > 0 and (gains[2] / gains[0]) * MAX_SPEED >= f["target"]:
            # P↑와 D↓는 둘 다 D/P(제동비)를 낮추고 출발을 돕는 방향이라 묶어서 먼저 시도, 거절되면 하나씩
            #   D_unbrake: 응답이 '처음부터 제동'이라는 진단으로 나온 배율 = (목표의 BRAKE_FRAC 배 ÷ 현재 제동 시작 오차)를 현재 D에 곱함
            #   (D를 0.55배씩 줄이면 D가 극단적으로 클 때 시간 안에 못 풀림. 현재 D × 진단 배율이라 정해진 D 값으로 가지는 않음)
            return "stuck_brake", ["Ponly_up+D_unbrake", "D_unbrake", "Ponly_up+D_down", "D_down", "P_stuck"]
        return "stuck", ["P_stuck", "D_down"] if gains[2] > 0 else ["P_stuck"]
    # 2) 불안정: 진동 폭으로 원인을 나눔
    if f["osc"] >= OSC_BAD or f["overshoot"] > OS_BAD:
        if f["amp"] <= HUNT_AMP and gains[1] > 0:
            # 목표 근처 몇 카운트에서 왔다 갔다 = 멈출 때마다 쌓인 적분이 데드존을 넘겨 밀어냄
            return "hunting", ["I_down", "P_down", "D_up"]
        # I가 P보다 훨씬 큼(I ≥ IWIND_RATIO × P) = 큰 넘침의 원인은 적분 쌓임(windup): P만으로는 안 넘치므로 I↓가 원인 처방.
        # P도 같이 키우면 적분 주도 응답이 비례 주도 응답으로 빨리 옮겨감 (I↓와 P↑는 같은 목적이라 묶음)
        if gains[0] > 0 and gains[1] >= IWIND_RATIO * gains[0]:
            return "windup", ["I_down+Ponly_up", "I_down", "Ponly_down+D_up", "P_down", "D_up"]
        # 크게 흔들림 = 미는 힘(P) 과다 + 제동(D) 부족 → 둘 다 '진동 줄이기' 방향이라 묶어서 먼저
        return "unstable", ["Ponly_down+D_up", "P_down", "D_up", "I_down"]
    # 3) 느림: 목표 근처(90%)에 늦게 도착
    if f["rise_time"] is None or f["rise_time"] > slow_limit(f["target"]):
        if gains[2] > 0 and f["overshoot"] == 0:
            # 느린데 전혀 안 넘침 = 제동이 너무 일찍·세게 걸림 → P↑와 D↓ 모두 '빨리 가기' 방향이라 묶음
            #   처음부터 제동이 걸리는 정도로 D/P가 크면 D_unbrake(진단 배율)로 한 번에 풀고, 아니면(해당 없음) D_down으로
            return "slow_brake", ["Ponly_up+D_unbrake", "Ponly_up+D_down", "D_down", "Ponly_up", "I_up"]
        # 미는 힘 부족 (D는 그대로 둬서 D/P 비율도 같이 줄어 제동이 늦게 걸림)
        return "slow", ["Ponly_up", "D_down", "I_up"]
    # 3.5) 늦음: 넘치지 않고 A_k 대부분이 '도착 과정'(과도 몫)인데 최고 속도로 가는 최소 시간보다 LATE_RATIO배 넘게 걸림
    #      = 제동이 일찍·세게 걸려 기어서 도착(D/P 과다). 느림 기준(slow_limit)에는 안 걸려도 A_k가 크게 남는 상태
    if (MAX_SPEED and f["overshoot"] <= OS_TOL
            and f["rise_time"] is not None and f["rise_time"] > LATE_RATIO * abs(f["target"]) * 0.9 / MAX_SPEED):
        if gains[2] > 0 and f["a_tr"] > 2 * f["a_ss"]:
            return "late", ["Ponly_up+D_down", "D_down", "Ponly_up", "I_up"]
        # D가 없으면 제동 과다가 아니라 미는 힘(P) 부족: 도착 과정이 A_k의 절반 이상이면 I보다 P를 먼저 키움
        # (실제 모터는 P=10에서도 1.7 s에 도착해 '느림' 기준에는 안 걸리지만, 최소 시간보다 늦어 A_k의 과도 몫이 큼)
        if gains[2] <= 0 and f["a_tr"] >= f["a_ss"]:
            return "late_p", ["Ponly_up", "I_up"]
    # 4) 넘침과 남은 오차: 둘 다 있으면 A_k를 더 많이 깎는 쪽을 원인으로 봄
    has_os = f["overshoot"] > OS_TOL
    has_ss = f["ss_err"] > SS_TOL
    if has_os and has_ss:
        cause = "ss" if f["a_ss"] >= f["a_tr"] else "os"
    else:
        cause = "os" if has_os else ("ss" if has_ss else None)
    if cause == "os":
        return "overshoot", ["D_up", "I_down", "P_down"]
    if cause == "ss":
        if f["ss_signed"] < 0:
            # 지나친 채 멈춤: 제동 부족이거나, 느리게 다가가는 동안 쌓인 적분이 밀어낸 것
            return "ss_over", ["D_up", "I_down", "P_down", "I_up"]
        # 못 미친 채 멈춤 = 데드존에 걸림 → 멈춘 뒤 오차를 쌓아 미는 I
        return "ss_error", ["I_up", "P_up", "D_down"]
    # 5) 양호: 흔들림·넘침 기미가 있으면 약하게, 없으면 더 빠르게 시도
    if f["osc"] >= 2 or f["overshoot"] > OS_TOL / 2:
        return "good", ["P_down", "D_up", "I_up", "P_up"]
    return "good", ["P_up", "I_up", "D_up", "D_down"]


def apply_action(gains, action, step_scale, boost=1.0, esc=None):
    """현재 게인에 변경 후보 하나를 적용한 새 게인을 반환한다 (배율 기반).
    boost: 같은 변경이 연속으로 성공하면 커지는 가속 계수
    LIMITS는 '범위 밖으로 더 나가는 변경'만 막는다: 값을 상한·하한으로 잘라 붙이지 않음
    → 다음 게인은 항상 '현재 값 × 규칙 배율' (범위 숫자 자체가 게인이 되는 일 없음)
    막히면 원래 게인을 그대로 반환 → tune()에서 '이미 실행한 게인'으로 처리되어 다른 후보로 넘어감"""
    if "+" in action:           # 묶음: 앞의 변경을 적용한 결과에 뒤의 변경을 이어서 적용
        g = list(gains)
        for part in action.split("+"):
            nxt = apply_action(g, part, step_scale, boost, esc)
            if nxt == g:            # 한쪽이라도 막히면 묶음 전체를 건너뜀
                return list(gains)
            g = nxt
        return g
    g = {"P": gains[0], "I": gains[1], "D": gains[2]}
    if action == "P_zero":
        # P가 0이면 배율로는 키울 수 없음 → 오차 전체에서 출력이 포화되는 P(OUT_MAX 주석 참고)로 켬. P가 0이 아니면 해당 없음
        if g["P"] > 0:
            return list(gains)
        return [round(OUT_MAX / abs(REFERENCE), 4), g["I"], g["D"]]
    if action == "D_unbrake":
        # 제동이 걸리기 시작하는 오차 = (D/P) × 최고속도. 이것이 목표의 BRAKE_FRAC 배가 되도록 현재 D에 배율을 곱함
        # (이미 그보다 작으면, 또는 속도·P·D를 모르면 이 변경은 해당 없음 → 막음)
        if not MAX_SPEED or g["P"] <= 0 or g["D"] <= 0:
            return list(gains)
        brake_err = g["D"] / g["P"] * MAX_SPEED
        goal = BRAKE_FRAC * abs(REFERENCE)
        if brake_err <= goal:
            return list(gains)
        g["D"] *= goal / brake_err
        return [round(g["P"], 4), round(g["I"], 4), round(g["D"], 4)]
    name, way = ("P", "up") if action == "P_stuck" else action.split("_")
    couple = name == "P" and action != "P_stuck"   # P_up / P_down: D도 같은 배율
    if name == "Ponly":                            # Ponly_up/down: P만 바꿈 (D 그대로 → D/P 비율이 바뀜)
        name = "P"
    old = g[name]
    if action == "P_stuck":
        new = old * (1 + (STUCK_UP - 1) * max(step_scale, 0.5) * boost)
    elif way == "up":
        if old <= 0:    # 0인 게인은 P에 비례한 값으로 처음 켬
            new = g["P"] * (I_RATIO if name == "I" else D_RATIO) * step_scale
        else:
            new = old * (1 + (UP[name] - 1) * step_scale * boost)
    else:
        # 같은 감소가 연속 성공하면 폭이 커짐 (최소 0.2배). 평가자가 범위를 크게 넘는 값을 줘도 제한 시간 안에
        # 줄어들게 하는 장치이고, 여전히 '현재 값 × 배율'이라 정해 둔 숫자로 가지 않음
        b = boost
        if esc and old > LIMITS[name][1]:   # 범위를 넘은 게인: 연속 가속 계수(esc)를 씀 (esc 상한 ESC_CAP_RELIEF가 범위 아래로 지나치는 것을 막음)
            b = max(boost, esc[name])
        factor = max(0.2, 1 - (1 - DOWN[name]) * step_scale * min(b, 3.0))
        if b > 3.0:                     # 가속 구간: 0.2배를 (b/3)제곱으로 더 줄임
            factor = 0.2 ** (b / 3.0)
        new = old * factor
        if name != "P" and new < 1e-4:
            new = 0.0
    g[name] = new
    # P를 바꾸면 D도 같은 배율로 → 현재 D/P 비율(제동을 시작하는 오차 ≈ D/P × 속도) 유지
    if couple and old > 0 and g["D"] > 0:
        g["D"] *= new / old

    def leaves(k):      # 범위 밖으로 (더) 나가는가
        lo, hi = LIMITS[k]
        before = {"P": gains[0], "I": gains[1], "D": gains[2]}[k]
        return (g[k] > hi and g[k] > before) or (g[k] < lo and g[k] < before)
    if any(leaves(k) for k in g):
        return list(gains)
    return [round(g["P"], 4), round(g["I"], 4), round(g["D"], 4)]


def in_limits(gains):
    return all(LIMITS[k][0] <= v <= LIMITS[k][1] for k, v in zip("PID", gains))


def is_relief(action, best_gains):
    """범위(LIMITS)를 넘어 있는 게인을 줄이는 변경인가"""
    for part in action.split("+"):
        name, way = part.split("_")
        name = "P" if name == "Ponly" else name
        if name in "PID" and way == "down" and best_gains["PID".index(name)] > LIMITS[name][1]:
            return True
    return False


def better(new_gains, f_new, best_gains, f_best, action=None, state=None, lowest=None):
    """새 응답이 기준보다 나은가
    1) 안정한 응답 > 불안정(진동)한 응답
    2) 같은 부류면 점수가 기준의 IMPROVE배 미만일 때
    3) 범위(LIMITS)를 넘은 게인을 줄이는 변경은 점수가 크게 나빠지지 않으면(아래 relief) 채택
       (범위 안이라는 이유만으로 점수가 나쁜 쪽을 채택하지 않음)"""
    if f_new["unstable"] != f_best["unstable"]:
        if f_best["unstable"]:
            return True                 # 불안정 → 안정: 항상 채택
        # 안정 → 불안정: '목표 근처 떨림'(넘침 없음·진동 폭 CHATTER_AMP 이하)뿐이고 A_k가 절반 이하로 좋아질 때만 채택
        # (P가 범위를 크게 넘는 초기값은 안정이어도 느린데, D를 풀면 A_k는 크게 좋아지지만 PWM 떨림으로 '불안정' 표시가 붙음.
        #  이때 안정 쪽에 머물면 9회 동안 초기값을 못 벗어남. 큰 진동·큰 넘침(적분 쌓임 등)은 해당 안 됨. 다음에 안정 응답이 나오면 그쪽이 다시 우선)
        return (f_new["overshoot"] <= OS_TOL and f_new["amp"] <= CHATTER_AMP and f_new["a_k"] <= CHATTER_GAIN * f_best["cost"])
    if in_limits(new_gains) != in_limits(best_gains):
        # 범위 안이 범위 밖보다 낫다고 보되(P가 크면 실제 모터에서 PWM 떨림이 큼), 점수가 RANGE_TOL배 넘게 나빠지면 채택하지 않음
        return in_limits(new_gains) and f_new["cost"] <= f_best["cost"] * RANGE_TOL
    if f_new["cost"] < f_best["cost"] * IMPROVE:
        return True
    # 점수가 평평한 구간(응답이 똑같이 나쁨)에서는 6% 개선이 안 나와 영영 못 움직이므로, 두 경우만 '나빠지지 않으면' 채택
    #   (a) 범위를 넘은 게인을 줄이는 변경 (b) 아예 못 움직이는 상태(stuck)에서 P를 키우거나 D를 줄이는 변경
    # 기준: 지금까지 본 최저 점수의 1/IMPROVE배(≈ +6%, 노이즈 폭) 이내 → 여러 번 쌓여도 그 안에서만 움직임
    ref = lowest if lowest is not None else f_best["cost"]
    moved_ok = f_new["moved"] >= f_best["moved"] - MOVED_TOL
    not_worse = f_new["cost"] <= ref / IMPROVE and moved_ok
    if action and not f_new["unstable"] or (action and f_best["unstable"]):
        # 범위 밖 게인을 줄이는 변경은 최저 점수의 RANGE_TOL배까지 허용 (기준이 '마지막 채택'이 아니라 '최저 점수'라 누적되지 않음)
        if is_relief(action, best_gains) and f_new["cost"] <= ref * RELIEF_TOL and moved_ok:
            return True
        if action == "P_zero" and f_new["cost"] <= ref * RANGE_TOL:
            return True
        # P가 '출력이 포화되는 규모(OUT_MAX/목표)'보다 작으면 P를 조금 키워도 응답이 거의 안 바뀜(데드존 아래) →
        # 점수가 나빠지지 않으면 채택해 보폭을 키움 (그렇지 않으면 I만 키우는 쪽으로 빠져 P가 영영 안 커짐)
        if (state in ("slow", "slow_brake", "stuck", "stuck_brake") and best_gains[0] < OUT_MAX / abs(REFERENCE)
                and all(part in ("Ponly_up", "P_up", "P_stuck") for part in action.split("+")) and not_worse):
            return True
        if (state in ("stuck", "stuck_brake") and not_worse
                and all(part in ("P_stuck", "D_down", "D_unbrake", "Ponly_up", "I_down") for part in action.split("+"))):
            return True
    return False


def tune(initial_gains, deadline=None, max_runs=MAX_RUNS):
    """초기 게인에서 시작해 제한 시간 안에 응답 기반 규칙으로 게인을 개선한다.
    deadline: 끝나야 하는 시각(time.time() 기준). 없으면 지금부터 TIME_LIMIT"""
    t_start = time.time()
    if deadline is None:
        deadline = t_start + TIME_LIMIT
    log_name = time.strftime("TUNE_LOG_%Y%m%d_%H%M%S") + ".csv"
    log_file = open(log_name, "w", newline="")
    log = csv.writer(log_file)
    log.writerow(["run", "elapsed_s", "P", "I", "D", "A_k", "score", "A_k_transient", "A_k_steady", "amp_rev", "mean_err", "overshoot_%",
                  "ss_err_rev", "osc", "rise_time_s", "state", "result",
                  "best_P", "best_I", "best_D", "best_score", "next_action", "step_scale", "csv_file"])

    seen = []           # 이번 튜닝에서 측정된 모든 (게인, 특징)

    def run(gains):
        """1회 실행. 측정이 불완전하면 f = None (그 결과는 튜닝에서 제외)"""
        csv_file = safe_run(REFERENCE, gains, MAX_TIME)
        csv_files.append(csv_file)
        try:
            f = analyze(csv_file)
        except BadData as e:
            print(f"-> 측정 불완전, 이 실행은 제외: {e}")
            return csv_file, None
        if f["wrong_dir"]:
            stop_motor()
            raise RunFailed("모터가 목표 반대 방향으로 이탈함 → 모터 두 선 또는 엔코더 A/B 연결 방향을 확인하세요 (게인 문제가 아님)")
        seen.append((list(gains), f))
        rt = "-" if f["rise_time"] is None else f"{f['rise_time']:.2f}s"
        print(f"-> A_k = {f['a_k']:.4f}, score = {f['cost']:.4f}"
              f"{' (unstable)' if f['unstable'] else ''} [과도 {f['a_tr']:.3f} / 정상 {f['a_ss']:.3f}], OS = {f['overshoot']:.1f}%, "
              f"ss = {f['ss_err']:.4f} rev, osc = {f['osc']}, rise = {rt}")
        return csv_file, f

    def write_log(n, gains, f, state, result, best, action, scale, csv_file):
        if f is None:           # 제외된 실행: 게인과 사유만 기록
            log.writerow([n, f"{time.time() - t_start:.1f}", *gains] + [""] * 10 +
                         [state, result, *best["gains"], f"{best['f']['cost']:.5f}",
                          action, f"{scale:.3f}", csv_file])
            log_file.flush()
            return
        log.writerow([n, f"{time.time() - t_start:.1f}", *gains, f"{f['a_k']:.5f}", f"{f['cost']:.5f}",
                      f"{f['a_tr']:.5f}", f"{f['a_ss']:.5f}", f"{f['amp']:.4f}",
                      f"{f['mean_err']:.5f}", f"{f['overshoot']:.2f}", f"{f['ss_err']:.5f}",
                      f["osc"], "" if f["rise_time"] is None else f"{f['rise_time']:.3f}",
                      state, result, *best["gains"], f"{best['f']['cost']:.5f}",
                      action, f"{scale:.3f}", csv_file])
        log_file.flush()        # 중간에 멈춰도 기록이 남도록 매번 저장

    best = None
    try:
        # 1회차: 평가자가 준 초기 게인 그대로 실행
        gains = list(initial_gains)
        csv_file, f = run(gains)
        if f is None:               # 첫 응답이 없으면 진단 자체가 불가능 → 한 번만 다시 측정
            print("첫 실행 측정이 불완전 → 같은 게인으로 한 번 더 실행")
            csv_file, f = run(gains)
            if f is None:
                raise RunFailed("초기 게인의 응답을 측정하지 못함")
        best = {"gains": gains, "f": f}
        lowest = f["cost"]          # 지금까지 본 최저 점수 (평평한 구간 채택 기준)
        state, candidates = diagnose(f, best["gains"])
        tried = set()               # 현재 기준점에서 이미 실패한 후보
        tested = {tuple(gains)}     # 이미 실행한 게인 (같은 게인 반복 실행 방지)
        step_scale = 1.0
        boost, last_accepted = 1.0, None
        esc = {"P": 1.0, "I": 1.0, "D": 1.0}    # 범위를 넘은 게인을 줄이는 중일 때의 연속 가속 계수
        for k_i, k in enumerate("PID"):         # 범위를 자릿수로 넘은 만큼 첫 보폭도 키움 (10배 밖이면 2, 100배 밖이면 3 ...)
            if ESC_INIT and gains[k_i] > LIMITS[k][1]:
                esc[k] = min(1.0 + math.log10(gains[k_i] / LIMITS[k][1]), ESC_CAP_RELIEF)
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
                    b = boost if a == last_accepted else 1.0
                    g = apply_action(base, a, step_scale, b, esc)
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

            if f is None:                                   # 측정 불완전 → 제외 (기준점 유지)
                tried.add(action)
                boost, last_accepted = 1.0, None
                last_result = "excluded (bad data)"
                continue
            lowest = min(lowest, f["cost"])
            if better(gains, f, best["gains"], best["f"], action, state, lowest):   # 개선 → 새 기준점
                flat = abs(f["cost"] - best["f"]["cost"]) <= FLAT_TOL * best["f"]["cost"]
                prev_gains, prev_cost = best["gains"], best["f"]["cost"]
                best = {"gains": gains, "f": f}
                for part in action.split("+"):          # 범위 밖 게인을 줄이는 변경이 채택되면 다음 보폭을 2배로
                    nm = part.split("_")[0]
                    nm = "P" if nm == "Ponly" else nm
                    if part.endswith("_down") and nm in esc and prev_gains["PID".index(nm)] > LIMITS[nm][1]:
                        # 점수가 2배 넘게 좋아지면 지금 보폭으로 충분(오히려 범위 아래로 지나칠 위험) → 그대로 둠.
                        # 개선이 작으면(응답이 아직 범위 밖 게인에 지배됨) 보폭을 2배로
                        if f["cost"] > 0.5 * prev_cost:
                            esc[nm] = min(esc[nm] * 2.0, ESC_CAP_RELIEF)
                for k_i, k in enumerate("PID"):
                    if gains[k_i] <= LIMITS[k][1]:
                        esc[k] = 1.0
                state, candidates = diagnose(f, best["gains"])
                # 방금 성공한 변경을 같은 방향으로 먼저 다시 시도. 단, late/late_p는 진단이 '도착이 늦다'(P 부족·D 과다)이므로
                # 진단 순서를 그대로 씀 (아니면 잔류 오차를 줄이던 I_up이 계속 앞서서 P가 영영 안 커짐: 0/0/0 실측)
                if action in candidates and state not in ("late", "late_p"):
                    candidates = to_front(candidates, action)
                tried.clear()
                # 같은 변경이 연속 성공하면 더 크게 (예: P가 한참 작을 때 빨리 키움)
                # 응답이 거의 안 바뀐 채 채택됐으면(정보 없음) 보폭을 2배씩 키움 (상한 ESC_CAP)
                if flat and action == last_accepted:
                    boost = min(max(boost, 1.0) * 2.0, ESC_CAP)
                elif flat:
                    boost = 2.0
                else:
                    boost = min(boost * 1.6, 3.0) if action == last_accepted else 1.0
                last_accepted = action
                last_result = "accepted"
            else:                                           # 악화 → 기준점 유지, 다음 후보
                tried.add(action)
                boost, last_accepted = 1.0, None
                last_result = "rejected"

    except RunFailed as e:
        print(f"Stop: run failed - {e} → 결과는 실패 전까지 평가한 실행 중 최고 점수 게인")
        if best is None:
            raise
        log.writerow(["", f"{time.time() - t_start:.1f}", "", "", "", *[""] * 10,
                      "", "stop: run failed", *best["gains"], f"{best['f']['cost']:.5f}", str(e), "", ""])
    finally:
        log_file.close()             # 어떤 이유로 끝나도 로그 파일은 닫힘
    if PICK_LOWEST and best is not None:
        stable = [(f["cost"], g, f) for g, f in seen if not f["unstable"]]
        if stable:
            c, g, f = min(stable, key=lambda x: x[0])
            if c < best["f"]["cost"] - 1e-9:
                print(f"최종 선택: 마지막 기준점(점수 {best['f']['cost']:.4f}) 대신 실행한 응답 중 가장 낮은 안정 응답"
                      f"(점수 {c:.4f}, 게인 {g})을 사용")
                best = {"gains": g, "f": f}
    print(f"Tuning log: {log_name}")
    print(f"Best score  : {best['f']['cost']:.5f}"
          f"{' (unstable: no stable response found)' if best['f']['unstable'] else ''}")
    return best["gains"], best["f"]["a_k"]


# ===== Run tuning and show the result =====
def parse_gains(texts):
    """P I D 문자열 3개 → 유한한 0 이상 숫자 3개. 아니면 ValueError"""
    g = [float(x) for x in texts]
    for k, v in zip("PID", g):
        if not math.isfinite(v):
            raise ValueError(f"{k}가 숫자가 아님 ({v})")
        if v < 0:
            raise ValueError(f"{k}가 음수 ({v:g}) → 방향이 반대인 제어가 되어 위험")
    return g


def parse_number(text, name):
    """목표 위치·실행 시간 입력 파싱 (정수처럼 쓰면 정수로 → 제어 프로그램에 '10'으로 전달)"""
    try:
        v = float(text)
    except ValueError:
        raise ValueError(f"{name}가 숫자가 아님 ({text})")
    if not math.isfinite(v):
        raise ValueError(f"{name}가 숫자가 아님 ({text})")
    return int(v) if v == int(v) else v


def parse_reference(text):
    v = parse_number(text, "목표 위치")
    if v == 0:
        raise ValueError("목표 위치는 0이 아니어야 함 (평가 조건 r_k ≠ 0)")
    return v


def parse_max_time(text):
    v = parse_number(text, "실행 시간")
    if not (5 <= v <= 10):
        raise ValueError(f"실행 시간은 5~10 s ({v:g}) (A_k가 T-4 ~ T 구간을 쓰기 때문)")
    return v


if __name__ == "__main__":
    usage = "사용법: python3 AUTO_TUNE_PROJ.py P I D [목표rev [실행시간s]]   (예: python3 AUTO_TUNE_PROJ.py 100 100 100 10 5)"
    args = sys.argv[1:]
    try:
        if len(args) not in (3, 4, 5):
            raise ValueError(f"인자 개수가 {len(args)}개 (P I D 세 값, 뒤에 목표·실행시간은 선택)")
        init = parse_gains(args[:3])
        if len(args) >= 4:
            REFERENCE = parse_reference(args[3])
        if len(args) == 5:
            MAX_TIME = parse_max_time(args[4])
    except ValueError as e:
        print(f"입력 오류: {e}\n{usage}")
        sys.exit(1)
    print(f"Initial gains: {init}")
    print(f"Tuning target: {REFERENCE} rev, run time T = {MAX_TIME} s")

    t_all = time.time()                     # 시작부터 최종 게인 출력까지 실제로 걸린 시간 (그래프 그리기 전까지)
    try:
        best_gains, best_score = tune(init)
    except KeyboardInterrupt:               # Ctrl+C: 로그는 tune()의 finally에서 닫힘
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
