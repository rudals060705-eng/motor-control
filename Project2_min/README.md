# 메카트로닉스 2차 프로젝트: 2축 X-Y 테이블 (최소 구성)

제어: **PID + 피드포워드(FF) + 외란 관측기(DOB) + 교차결합(CCC)**. 그 밖의 기법(MPC, ADAPT, ILC 등)과 시뮬레이터는 뺐다.

```
step1_tune/   문제 1: 축별 PID 자동 튜닝 (1차 프로젝트 코드, 모터 1/2 핀 선택)
xy/           문제 2~7, 2단계: 2축 제어
  XY_CONTROL.c      메인 제어 프로그램 (pos / vel / path / duty 모드)
  gains.txt         모든 설정 (게인, FF, DOB, CCC 켜고 끄기)
  CALIBRATE_XY.py   모터 특성 측정 → gains.txt 자동 갱신
  COMPARE.py        설정 비교 (예: base vs "DOB=1"), 평균 ± 표준편차
  PLOT_XY.py        CSV → HTML 그래프 + 지표
  REPORT_FIGS.py    답안지용 PNG (matplotlib 필요, 노트북에서)
  RUN_STAGE1.sh     문제 2~7 한 번에
  RUN_STAGE2_EXAMPLES.sh  2단계 예제(꺾은선, 원)
  paths/            경로 파일 (문법: paths/README_path.txt)
```

## 처음 / 부팅할 때마다
```bash
sudo encoder_fix c
cd step1_tune && make && cd ../xy && make && chmod +x *.sh
```

## 펌웨어가 바뀌면 (평가 당일)
```bash
cd xy
sudo ./XY_CONTROL duty 1 40 1                  # 배선 확인 (위치가 + 로 증가)
python3 CALIBRATE_XY.py --write                 # K_m, τ, 데드존, VLIM 측정 → gains.txt
nano gains.txt                                  # X_KP, Y_KP ← 출력의 'P 시작'
python3 COMPARE.py paths/ex2_circle.txt base "DOB=1" -n 1   # 더 나은 쪽 선택
```
DOB를 쓰려면 gains.txt에서 `DOB 1`.

## 경로 실행
```bash
sudo ./XY_CONTROL path paths/<경로>.txt 1
python3 PLOT_XY.py <생성된 CSV>
```

## 제어 법칙 (축마다, 10 ms 주기)
u = Kp·e + Ki·∫e + Kd·(v_ref − v̂) + Kff·(v_ref + τ·a_ref) + CCC − d̂

- FF: Kff = 1/K_m (CALIBRATE 측정). 두 축의 추종 지연 차이를 없애 윤곽오차 감소
- DOB: d̂ = Q필터[(v[k] − a·v[k−1])/b − u[k−1]], a = e^(−T/τ), b = K_m(1 − a)
- CCC: 경로 법선 방향 보정 UCMAX·tanh(KC·ε/UCMAX), 이동 중에만

## 실측 결과 (Raspberry Pi, RMS 윤곽오차)
| 조건 | 경로 | base(PID+FF) | +CCC | +DOB |
|---|---|---|---|---|
| Project, 모델 맞음 | 대각선 직선 | 1.0 µm | 1.0 µm | – |
| Project, 모델 맞음 | 원 / 꺾은선 | 2.1 / 1.5 µm | – | 1.9 / 1.5 µm |
| Practice2, 모델 틀림 | 원 / 꺾은선 | 50.9 / 76.2 µm | – | 2.3 / 3.6 µm |
| Practice2, 모델 맞음 | 원 / 꺾은선 | 3.5 / 4.5 µm | 2.5 / 2.9 µm | 2.3 / 1.9 µm |
(PID만, FF 없음: 문제 6 대각선 86 µm)
