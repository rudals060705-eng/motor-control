experiments/ : README "고급 제어기" 비교를 재현하는 자료 (모두 PC 시뮬레이터 결과)
  gains_exp.txt           실험에 쓴 설정 (배포용 gains.txt와 다른 점: Kp 150, TAU 측정값)
  RUN_SIM_EXPERIMENTS.sh  같은 조건으로 전부 다시 실행 (약 25분)
  raw/COMPARE_*.csv       표에 쓴 실행별 원자료
      ex2_circle_..._213147  원, 모터 바뀜 (MPC+DOB 행은 외란 이중 보상 버그가 있던 실행 → 표에서는 214456 값 사용)
      ex2_circle_..._213631  원, 모터 그대로 (MPC+DOB 행은 버그 실행 → 표에서는 214650 값 사용)
      ex1_polyline_..._214114 꺾인 직선, 모터 바뀜 (MPC+DOB 행은 버그 실행 → 214738 값 사용)
      *_2144*, *_2146*, *_2147*  버그 수정 뒤 MPC+DOB, DOB+ADAPT 재실행
  raw/MC_*.csv            몬테카를로 (무작위 모터 표본별 파라미터와 지표)
  raw/ilc_*.txt           ILC 반복별 지표
주의: 반복 실행 간 차이는 PC의 실행 타이밍 변동일 뿐, 실제 Pi의 잡음·지터를 나타내지 않는다.
