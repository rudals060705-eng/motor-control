# MEU3014 1차 프로젝트 – 파일 세트

폴더 두 개는 서로 다른 세트입니다. **한 폴더 안의 파일끼리만** 같이 쓰세요.

```
Project1_set/
├── main/    ← 권장 세트 (개선형 PID)
├── basic/   ← 비교용 세트 (기본형 PID)
└── docs/    ← C 코드 변경 사항 검토(PDF), C·튜너 줄별 분석(HTML)
```

## main/ (권장)

| 파일 | 역할 | 상태 |
|---|---|---|
| `AUTO_CONTROL_PROJ.c` | 개선형 PID: 멈췄을 때만 적분, 측정값 미분 + 필터, 글리치 제거, 실제 dt | 수정 |
| `AUTO_TUNE_PROJ.py` | 자동 튜닝, 규칙 기반 1분 (최종본, 702줄) | 수정 |
| `AUTO_CONTROL_PROJ_줄별분석.pdf` | 개선형 C 코드 줄별 설명 | 새로 만듦 |
| `CALIBRATE_PROJ.py` | 모터 특성 측정 + 설정값 추천 | 새로 만듦 |
| `EVALUATOR.py`, `PROJECT_SCORE.py`, `PLOT_GRAPH_PROJ.py` | 제공 코드 | 원본 그대로 |

### 사용 순서

1. **컴파일** (`.c`를 고칠 때마다 다시)
   ```
   gcc -o AUTO_CONTROL_PROJ AUTO_CONTROL_PROJ.c -lwiringPi
   ```
2. **측정**
   ```
   python3 CALIBRATE_PROJ.py 20 0 0
   ```
3. **추천값 넣기** → 출력의 `===== 추천 설정 =====` 참고
   - `AUTO_CONTROL_PROJ.c`: `#define VEL_MAX` → 다시 컴파일
   - `AUTO_TUNE_PROJ.py`: `MAX_SPEED`, `REFERENCE`, `IMPROVE`
4. **수동 튜닝**: 강의자료 15쪽 순서(Kp → Kd → Ki)로 직접 진행
   ```
   sudo ./AUTO_CONTROL_PROJ <목표> <시간> 216 <P> <I> <D>
   ```
   - 먼 목표(10~20 rev)로 P와 D, 가까운 목표(1~2 rev)로 I를 맞춥니다.
   - 반대 방향(−)과 실행 시간 5초·10초도 확인합니다.
5. **자동 튜닝 확인** (평가와 같은 1분)
   ```
   python3 AUTO_TUNE_PROJ.py <P0> <I0> <D0> [목표rev [실행시간s]]
   ```
   최고 속도는 튜닝 중 출력 포화 응답에서 직접 재므로, `MAX_SPEED`는 첫 값으로만 쓰입니다.

### 결과 파일

- `TUNE_LOG_*.csv`: 매 실행의 게인, A_k, 진단, 다음 행동 (평가 제출용 튜닝 기록)
- `CALIBRATION_*.csv`: 측정 결과
- `TUNE_*.html`: 응답 그래프

## basic/ (비교용)

조원의 기본형 PID(`positionControl()`: 처음부터 적분, 오차 미분, 필터 없음)와 거기에 맞춘 튜너입니다.

```
gcc -o AUTO_CONTROL_PROJ AUTO_CONTROL_PROJ.c -lwiringPi
python3 AUTO_TUNE_PROJ2.py 20 5 0.5            # 15분 탐색 (기본)
python3 AUTO_TUNE_PROJ2.py 20 5 0.5 --eval     # 평가용 1분
```

기본형은 이동 중에도 적분이 쌓여서, 목표 거리에 따라 좋은 게인이 달라집니다. 보고서에서 개선형과 비교하는 근거로 쓰기 좋습니다.

## 주의

- **세트를 섞지 마세요.** 특히 `CALIBRATE_PROJ.py`는 main의 `AUTO_TUNE_PROJ.py`가 있어야 동작합니다.
- **최종으로 쓸 `.c`를 하나 정하세요.** 수동 튜닝, 자동 튜닝, 평가를 모두 같은 `.c`로 해야 합니다. 같은 게인도 `.c`에 따라 효과가 다릅니다.
- **조교 확인을 권장합니다.** main의 `.c`에는 강의자료 범위 밖의 구현 기법(anti-windup, 미분 필터 등)이 들어 있습니다. 근거는 `docs/`의 PDF에 정리했습니다.
- 실제 모터 실측은 튜너 이전 버전으로 했습니다. 최종본에서 더한 규칙(속도 측정, P 속도 비율, D 다듬기, 적분 주도 넘침)은 시뮬레이션으로 확인했으니 실제 모터에서 다시 확인하세요.

## docs/

- `AUTO_CONTROL_PROJ_변경사항_검토.pdf`: 개선형 C의 변경 사항과 평가 조건 검토
- `AUTO_CONTROL_PROJ_줄별분석.html`: 개선형 C 줄별 설명, 기본형과 비교 (브라우저로 열기, PDF판은 `main/`에 있음)
- `AUTO_TUNE_PROJ_줄별분석.html`: 최종 `AUTO_TUNE_PROJ.py` 줄별 설명 (브라우저로 열기)
