# 문제 1 축별 튜닝 프로그램 만들기: make  (axis1/ = 모터 1 핀, axis2/ = 모터 2 핀)
PY = AUTO_TUNE_PROJ.py EVALUATOR.py PROJECT_SCORE.py PLOT_GRAPH_PROJ.py

all: axis1/AUTO_CONTROL_PROJ axis2/AUTO_CONTROL_PROJ

axis%/AUTO_CONTROL_PROJ: AUTO_CONTROL_PROJ.c $(PY)
	mkdir -p axis$*
	cp $(PY) axis$*/
	gcc -O2 -DAXIS=$* -o $@ AUTO_CONTROL_PROJ.c -lwiringPi -lm -lpthread

clean:
	rm -rf axis1 axis2
