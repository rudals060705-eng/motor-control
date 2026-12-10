#!/bin/bash
# README "고급 제어기" 표를 다시 만드는 스크립트 (PC 시뮬레이터, 약 25분)
#   사용: cd experiments && ./RUN_SIM_EXPERIMENTS.sh
#   결과: work/ 폴더에 COMPARE_*.csv, ILC 출력, MC_*.csv
set -e
cd "$(dirname "$0")"
ROOT=$(cd .. && pwd)
export PATH=$ROOT/sim/bin:$PATH
(cd $ROOT/xy && make sim >/dev/null)
rm -rf work && mkdir work && cd work
cp $ROOT/xy/{XY_CONTROL,PLOT_XY.py,COMPARE.py,ILC.py,MONTE_CARLO.py} . && cp -r $ROOT/xy/paths .
cp ../gains_exp.txt gains.txt
SPECS=(base "USE_FF=0" "CTRL=1" "DOB=1" "ADAPT=1" "CTRL=1,DOB=1" "DOB=1,ADAPT=1")
# "모터 바뀜" 조건 (게인·FF는 원래 모터 기준 그대로)
CHANGED="SIM_KT1=0.22 SIM_KE1=0.22 SIM_J1=6.2e-4 SIM_KT2=0.34 SIM_KE2=0.34 SIM_DZ2=5 SIM_DELAY_MS=8"
echo "== 원, 모터 그대로 ==";  python3 COMPARE.py paths/ex2_circle.txt "${SPECS[@]}" -n 2
echo "== 원, 모터 바뀜 ==";    env $CHANGED python3 COMPARE.py paths/ex2_circle.txt "${SPECS[@]}" -n 2
echo "== 꺾인 직선, 모터 바뀜 =="; env $CHANGED python3 COMPARE.py paths/ex1_polyline.txt "${SPECS[@]}" -n 1
echo "== ILC, 원, 모터 바뀜 =="; env $CHANGED python3 ILC.py paths/ex2_circle.txt 5 | tee ilc_circle_changed.txt
echo "== 몬테카를로: 무작위 모터 8개, base vs DOB =="; python3 MONTE_CARLO.py paths/ex2_circle.txt base "DOB=1" -n 8 -s 1
echo "== 몬테카를로: 배포 펌웨어 범위, Project 측정 게인 그대로, base vs DOB =="
cp ../gains_project_fw.txt gains.txt
python3 MONTE_CARLO.py paths/ex2_circle.txt base "DOB=1" -n 10 -s 2 --range fw
python3 MONTE_CARLO.py paths/ex1_polyline.txt base "DOB=1" -n 6 -s 3 --range fw
