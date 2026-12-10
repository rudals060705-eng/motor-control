#!/bin/bash
# RUN_STAGE2_EXAMPLES.sh : 2단계 예제 두 개 리허설 (현장에서는 경로 파일만 새로 만들어 같은 방식으로)
#   실행: ./RUN_STAGE2_EXAMPLES.sh          약 1분
set -e
cd "$(dirname "$0")"
mkdir -p results
for p in ex1_polyline ex2_circle; do
  sudo ./XY_CONTROL path paths/$p.txt 1 -o results/S2_$p | tail -1
  sleep 1
  python3 PLOT_XY.py results/S2_$p.csv -o results/S2_$p
done
