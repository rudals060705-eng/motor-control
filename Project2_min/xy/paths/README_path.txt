경로 파일 문법 (한 줄에 하나, # 뒤는 주석, 시작점은 항상 (0,0))
  LINE x1 y1 [V ts]          현재 점에서 (x1,y1)까지 직선
  ARC  cx cy deg [V ts]      중심 (cx,cy)로 deg도 회전 (+ 반시계, − 시계). 반지름 = 현재 점~중심 거리
  WAIT sec                   제자리 대기
  SPEED V ts                 이후 구간의 기본 최고속도 [mm/s]와 가속시간 [s]
  SETTLE sec                 이후 구간 끝의 정착 대기 [s]
예) 사각형:  LINE 30 0 / LINE 30 30 / LINE 0 30 / LINE 0 0
    반원:    ARC 10 0 180
    중심이 (0,0)이 아닌 원을 그리려면 먼저 LINE으로 원 위의 한 점까지 간 다음 ARC
