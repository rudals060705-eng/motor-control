# make      : Raspberry Pi용 XY_CONTROL
# make sim  : PC 시뮬레이터용 XY_CONTROL (../sim)
XY_CONTROL: XY_CONTROL.c
	gcc -O2 -o XY_CONTROL XY_CONTROL.c -lwiringPi -lm -lpthread

sim: XY_CONTROL.c
	gcc -O2 -I../sim -o XY_CONTROL XY_CONTROL.c ../sim/sim_wiringpi.c -lm -lpthread

clean:
	rm -f XY_CONTROL
