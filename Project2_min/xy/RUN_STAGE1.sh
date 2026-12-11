#!/bin/bash
# RUN_STAGE1.sh : 1단계 문제 2~7 결과를 한 번에 만든다 (gains.txt를 다 채운 뒤 실행)
#   결과: results/ 폴더에 CSV와 HTML.  약 2분 30초.
#   실행: ./RUN_STAGE1.sh
set -e
cd "$(dirname "$0")"
[ -x XY_CONTROL ] || { echo "먼저 make"; exit 1; }
mkdir -p results
R=results

# 비교용 설정 파일: 피드포워드 끔 / CCC 켬
sed 's/^USE_FF .*/USE_FF  0/' gains.txt > $R/gains_noFF.txt
KC=${KC:-30}
sed "s/^KC .*/KC      $KC/" gains.txt > $R/gains_CCC.txt

run() { sudo ./XY_CONTROL "$@" | tail -1; sleep 1; }

echo "[문제 2] 두 축 위치 스텝 10 mm"
run pos 10 10 5 -o $R/P2_pos_step10
echo "[문제 3] 두 축 속도 제어 3 mm/s"
run vel 3 3 4 -o $R/P3_vel_3mms
echo "[문제 4] 보간 없는 (50,50) 스텝"
run pos 50 50 12 -o $R/P4_xy_step50
echo "[문제 5] X축 50 mm 사다리꼴: FF 없음 / 있음"
run path paths/p5_x50.txt 1 -g $R/gains_noFF.txt -o $R/P5_trap_noFF
run path paths/p5_x50.txt 1 -o $R/P5_trap_FF
echo "[문제 6·7] (0,0)→(50,50) 직선 보간: FF 없음 / FF / FF+CCC"
run path paths/p6_xy50.txt 1 -g $R/gains_noFF.txt -o $R/P6_line_noFF
run path paths/p6_xy50.txt 1 -o $R/P6_line_FF
run path paths/p6_xy50.txt 1 -g $R/gains_CCC.txt -o $R/P6_line_FF_CCC

echo; echo "===== 그래프와 지표 ====="
python3 PLOT_XY.py $R/P2_pos_step10.csv -o $R/P2
python3 PLOT_XY.py $R/P3_vel_3mms.csv -o $R/P3
python3 PLOT_XY.py $R/P4_xy_step50.csv -o $R/P4
python3 PLOT_XY.py $R/P5_trap_noFF.csv $R/P5_trap_FF.csv -o $R/P5
python3 PLOT_XY.py $R/P6_line_noFF.csv $R/P6_line_FF.csv $R/P6_line_FF_CCC.csv -o $R/P6_P7
echo; echo "===== 답안지용 PNG와 숫자 요약 ====="
python3 REPORT_FIGS.py $R || echo "(matplotlib 없음: sudo apt install python3-matplotlib)"
echo "끝: results/ 의 PNG를 답안지에 넣고, SUMMARY.txt 숫자로 비교 문장을 쓰세요. (HTML은 확대해서 볼 때)"
