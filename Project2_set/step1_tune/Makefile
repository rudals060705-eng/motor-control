# 축별 튜닝 프로그램 만들기:  make        (Raspberry Pi)
#                           make sim    (PC에서 시뮬레이터로 연습)
PY = AUTO_TUNE_PROJ.py CALIBRATE_PROJ.py EVALUATOR.py PROJECT_SCORE.py PLOT_GRAPH_PROJ.py

all: axis1/AUTO_CONTROL_PROJ axis2/AUTO_CONTROL_PROJ

axis%/AUTO_CONTROL_PROJ: AUTO_CONTROL_PROJ.c $(PY)
	mkdir -p axis$*
	cp $(PY) axis$*/
	gcc -O2 -DAXIS=$* -o $@ AUTO_CONTROL_PROJ.c -lwiringPi -lm -lpthread

sim: AUTO_CONTROL_PROJ.c $(PY)
	for a in 1 2; do mkdir -p axis$$a; cp $(PY) axis$$a/; \
	  gcc -O2 -DAXIS=$$a -I../sim -o axis$$a/AUTO_CONTROL_PROJ AUTO_CONTROL_PROJ.c ../sim/sim_wiringpi.c -lm -lpthread; done

clean:
	rm -rf axis1 axis2
