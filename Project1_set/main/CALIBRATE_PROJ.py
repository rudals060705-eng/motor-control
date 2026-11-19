# CALIBRATE_PROJ
# 자동 튜닝 전에 모터 특성을 한 번에 측정하고, 튜너/C 코드 설정값을 추천한다.
# AUTO_CONTROL_PROJ(C)를 그대로 사용 (C 코드 수정 없음, run_motor()도 AUTO_TUNE_PROJ.py 것을 그대로 사용)
#
# 측정 항목
#   1. 회전 방향      : +목표로 돌렸을 때 위치가 +로 가는지 (배선/부호 확인)
#   2. 최고 속도      : P를 크게 주고 먼 목표로 → 출력 100%일 때 속도 [rev/s]
#   3. 시동 데드존    : P만 쓰고 목표를 고정한 채 P를 조금씩 키움 → 처음 움직이는 P × 목표 = 데드존 PWM
#   4. 정지 데드존    : P만 쓴 실행에서 멈춘 위치의 오차 × P = 모터가 멈추는 PWM
#   5. 반복성(노이즈) : 같은 게인을 여러 번 → A_k 평균, 표준편차
#   6. 제어 주기      : CSV 시간 간격 → 평균, 최대, 늦은 루프 수
#   7. 엔코더 튐      : 한 샘플 사이 위치 변화가 최고 속도로 불가능한 크기인지
#   (선택) 8. 엔코더 카운트 확인 : 모터를 끈 채 손으로 출력축을 정확히 N바퀴 돌림
#
# Run: python3 CALIBRATE_PROJ.py                    (반복성은 게인 20 0 0으로)
#      python3 CALIBRATE_PROJ.py 20 5 0.5           (반복성 측정에 쓸 게인: 수동 튜닝 값 추천)
#      python3 CALIBRATE_PROJ.py 20 5 0.5 --hand    (8번 손 회전 확인도 함께)
# 같은 폴더에 AUTO_CONTROL_PROJ, AUTO_TUNE_PROJ.py, EVALUATOR.py, PROJECT_SCORE.py 필요

import csv
import sys
import time
import numpy as np
import EVALUATOR as ev
import PROJECT_SCORE as ps
from AUTO_TUNE_PROJ import run_motor, ENC_PER_REV, REFERENCE, MAX_TIME   # 튜너와 같은 실행 방식/설정

# ===== 측정 설정 (조정 가능) =====
DIR_REF, DIR_P, DIR_TIME = 2, 20, 2          # 1. 방향 확인
SPEED_REF, SPEED_P, SPEED_TIME = 50, 100, 4  # 2. 최고 속도 (목표가 멀어서 계속 출력 100%)
DZ_REF, DZ_TIME = 2, 1.5                     # 3. 시동 데드존: 목표 2 rev, 1.5초씩
DZ_P_START, DZ_P_GROW, DZ_P_MAX = 1.0, 1.3, 50.0   # P를 1부터 1.3배씩, 최대 50 (PWM 100)
DZ_MOVE_COUNTS = 3                           # 이만큼(카운트) 움직이면 "움직였다"
STOP_REF, STOP_TIME = 3, 3                   # 4. 정지 데드존
STOP_P_LIST = [5, 10, 20]
REPEAT_N = 3                                 # 5. 반복 횟수
SPEED_WINDOW = 10                            # 속도 계산 구간 (샘플 수, 10 = 0.1초): 양자화 노이즈 감소
LATE_DT = 0.015                              # 이보다 긴 주기 = 늦은 루프 [s]

csv_files = []
results = []        # (항목, 값, 단위, 설명)


def run(reference, gains, max_time):
    f = run_motor(reference, gains, max_time)
    csv_files.append(f)
    return f, *ev.read_csv(f)


def add(item, value, unit, note=""):
    results.append((item, value, unit, note))
    v = f"{value:.4g}" if isinstance(value, float) else str(value)
    print(f"  {item}: {v} {unit}  {note}")


# ===== 1. 회전 방향 =====
print("\n[1] 회전 방향 확인")
_, t, pos, tgt = run(DIR_REF, [DIR_P, 0, 0], DIR_TIME)
final = pos[-1]
add("방향 확인 최종 위치", float(final), "rev", f"목표 +{DIR_REF}")
if final < 0.2 * DIR_REF:
    print("  !! 위치가 +쪽으로 가지 않음: 모터 배선(MOTOR1/2) 또는 엔코더(A/B)가 반대이거나 모터가 안 돎")
    print("  !! 배선을 확인한 뒤 다시 실행하세요. 측정을 중단합니다.")
    sys.exit(1)

# ===== 2. 최고 속도 =====
print("\n[2] 최고 속도 (출력 100%)")
_, t, pos, tgt = run(SPEED_REF, [SPEED_P, 0, 0], SPEED_TIME)
w = SPEED_WINDOW
vel = (pos[w:] - pos[:-w]) / (t[w:] - t[:-w])
max_speed = float(np.max(vel))
accel_idx = np.where(vel >= 0.9 * max_speed)[0]
accel_time = float(t[accel_idx[0]]) if len(accel_idx) else float("nan")
add("최고 속도", max_speed, "rev/s", "MAX_SPEED (Python)")
add("최고 속도 90% 도달 시간", accel_time, "s", "가속 시간")
if pos[-1] >= SPEED_REF * 0.95:
    print("  !! 목표에 거의 도달함: 끝까지 최고 속도였는지 불확실. SPEED_REF를 늘려 다시 측정 권장")

# ===== 3. 시동 데드존 (처음 움직이는 PWM) =====
print("\n[3] 시동 데드존 (P를 키우며 처음 움직이는 지점)")
p = DZ_P_START
p_prev = 0.0
start_dz = None
while p <= DZ_P_MAX:
    _, t, pos, tgt = run(DZ_REF, [round(p, 3), 0, 0], DZ_TIME)
    moved_counts = np.max(np.abs(pos)) * ENC_PER_REV
    print(f"  P {p:.3g} (PWM {p * DZ_REF:.1f}) -> {moved_counts:.0f} counts")
    if moved_counts >= DZ_MOVE_COUNTS:
        start_dz = (p_prev * DZ_REF, p * DZ_REF)
        break
    p_prev = p
    p *= DZ_P_GROW
if start_dz:
    add("시동 데드존", float(np.mean(start_dz)), "PWM %",
        f"{start_dz[0]:.1f}~{start_dz[1]:.1f} 사이 (softPwm은 정수라 1 미만은 0)")
else:
    add("시동 데드존", float("nan"), "PWM %", f"P {DZ_P_MAX}까지 안 움직임: 배선/전원 확인")

# ===== 4. 정지 데드존 (멈추는 PWM) =====
print("\n[4] 정지 데드존 (P만 쓴 실행의 남은 오차 × P)")
stop_dz = []
for p in STOP_P_LIST:
    _, t, pos, tgt = run(STOP_REF, [p, 0, 0], STOP_TIME)
    e_ss = float(np.mean(np.abs(STOP_REF - pos[t >= t[-1] - 0.5])))
    counts = e_ss * ENC_PER_REV
    note = ""
    if counts >= 1.5:
        stop_dz.append(p * e_ss)
    else:
        note = "(오차 1카운트 수준: 제외)"
    print(f"  P {p}: 남은 오차 {e_ss:.4f} rev ({counts:.1f} counts) -> PWM {p * e_ss:.2f} {note}")
stop_dz_val = float(np.median(stop_dz)) if stop_dz else float("nan")
add("정지 데드존", stop_dz_val, "PWM %", "P × 남은 오차의 중앙값")

# ===== 5. 반복성 =====
gains = [float(x) for x in sys.argv[1:4]] if len(sys.argv) >= 4 and sys.argv[1] != "--hand" else [20, 0, 0]
print(f"\n[5] 반복성: 게인 {gains}, 목표 {REFERENCE} rev, {MAX_TIME} s × {REPEAT_N}회")
a_list = []
for i in range(REPEAT_N):
    f, t, pos, tgt = run(REFERENCE, gains, MAX_TIME)
    a = ps.evaluate(t, pos, tgt)
    a_list.append(a)
    print(f"  {i + 1}회: A_k = {a:.5f}")
a_mean, a_std = float(np.mean(a_list)), float(np.std(a_list, ddof=1)) if REPEAT_N > 1 else 0.0
cv = a_std / a_mean if a_mean > 0 else float("nan")
add("A_k 평균", a_mean, "", f"게인 {gains}")
add("A_k 표준편차", a_std, "")
add("A_k 변동계수", cv, "", "표준편차 / 평균")

# ===== 6, 7. 제어 주기와 엔코더 튐 (모든 실행의 CSV) =====
print("\n[6] 제어 주기, [7] 엔코더 튐")
dts, jumps = [], []
for f in csv_files:
    t, pos, tgt = ev.read_csv(f)
    dts.extend(np.diff(t))
    jumps.extend(np.abs(np.diff(pos)) / np.maximum(np.diff(t), 1e-6))
dts, jumps = np.array(dts), np.array(jumps)
add("제어 주기 평균", float(np.mean(dts) * 1000), "ms")
add("제어 주기 최대", float(np.max(dts) * 1000), "ms")
add("늦은 루프 비율", float(np.mean(dts > LATE_DT) * 100), "%", f"{LATE_DT * 1000:.0f} ms 초과")
glitch_limit = max_speed * 1.7
add("한 샘플 최대 속도", float(np.max(jumps)), "rev/s", "엔코더 튐 확인용")
add("튐 의심 샘플 수", int(np.sum(jumps > glitch_limit)), "개", f"{glitch_limit:.1f} rev/s 초과")

# ===== (선택) 8. 손으로 돌려 엔코더 카운트 확인 =====
if "--hand" in sys.argv:
    turns = 10
    print(f"\n[8] 엔코더 확인: 모터는 꺼진 상태(게인 0)로 10초 동안 기록합니다.")
    print(f"    출력축에 표시를 붙이고, Enter를 누른 뒤 10초 안에 정확히 {turns}바퀴 +방향으로 돌리세요.")
    input("    준비되면 Enter: ")
    _, t, pos, tgt = run(1, [0, 0, 0], 10)
    add("손 회전 측정 위치", float(pos[-1]), "rev", f"{turns}바퀴면 {turns}.00 근처가 정상")
    if abs(abs(pos[-1]) - turns) > 0.1:
        add("추정 카운트/rev", float(abs(pos[-1]) * ENC_PER_REV / turns), "counts", "216과 다르면 확인 필요")

# ===== 추천 설정 =====
print("\n===== 추천 설정 =====")
rec = []
rec.append(("AUTO_TUNE_PROJ.py", f"MAX_SPEED = {max_speed:.2f}"))
rec.append(("AUTO_TUNE_PROJ.py", f"REFERENCE = {max(1, round(max_speed * 1.0)):g}     # 최고 속도로 약 1초 거리"))
if cv == cv and cv > 0:
    rec.append(("AUTO_TUNE_PROJ.py", f"IMPROVE = {max(0.7, min(0.99, 1 - 2 * cv)):.2f}     # 노이즈(변동계수 {cv:.3f})의 2배 이상 좋아져야 채택"))
rec.append(("AUTO_CONTROL_PROJ.c", f"#define VEL_MAX {glitch_limit:.1f}     // 최고 속도 × 1.7"))
dz = stop_dz_val if stop_dz_val == stop_dz_val else (np.mean(start_dz) if start_dz else None)
if dz:
    e_tol = 2 / ENC_PER_REV
    rec.append(("참고", f"데드존 PWM ≈ {dz:.1f}: 2카운트 오차에서 P만으로 움직이려면 P ≥ {dz / e_tol:.0f} (보통은 I가 담당)"))
    rec.append(("참고", f"I로 데드존을 1초 안에 넘으려면 (오차 0.02 rev 기준) I ≥ {dz / 0.02:.0f}"))
for where, line in rec:
    print(f"  [{where}] {line}")

# ===== 저장 =====
name = time.strftime("CALIBRATION_%Y%m%d_%H%M%S.csv")
with open(name, "w", newline="") as fp:
    wr = csv.writer(fp)
    wr.writerow(["item", "value", "unit", "note"])
    for r in results:
        wr.writerow(r)
    wr.writerow([])
    wr.writerow(["recommend_file", "setting"])
    for r in rec:
        wr.writerow(r)
    wr.writerow([])
    wr.writerow(["run_csv_files"])
    for f in csv_files:
        wr.writerow([f])
print(f"\n측정 결과 저장: {name}")
print(f"측정에 쓴 CSV {len(csv_files)}개는 PLOT_GRAPH_PROJ.py로 그래프를 볼 수 있음")
