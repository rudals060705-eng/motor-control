test_geom.c : 윤곽오차 계산(segDist)이 맞는지 검사
  직선·원호(±360°, 부분 호, 경계 각도)마다 무작위 점 3000개에서 segDist와
  "경로를 20만 점으로 찍어 구한 최단거리"를 비교. 차이 1 µm 넘으면 실패.
  실행 (PC, 약 3분):
    gcc -O2 -I../sim -o test_geom test_geom.c ../sim/sim_wiringpi.c -lm -lpthread && ./test_geom
  결과(2026-12-09): 36000 tests, 0 fails
