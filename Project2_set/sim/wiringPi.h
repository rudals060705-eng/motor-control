/* PC용 가짜 wiringPi: Pico HILS 가상 모터 2개를 흉내 낸다 (sim_wiringpi.c) */
#ifndef SIM_WIRINGPI_H
#define SIM_WIRINGPI_H
#define INPUT 0
#define OUTPUT 1
#define LOW 0
#define HIGH 1
#define PUD_OFF 0
#define PUD_DOWN 1
#define PUD_UP 2
#define INT_EDGE_SETUP 0
#define INT_EDGE_FALLING 1
#define INT_EDGE_RISING 2
#define INT_EDGE_BOTH 3
#ifndef TRUE
#define TRUE 1
#define FALSE 0
#endif
int wiringPiSetupGpio(void);
void pinMode(int pin, int mode);
void pullUpDnControl(int pin, int pud);
void digitalWrite(int pin, int value);
int digitalRead(int pin);
int wiringPiISR(int pin, int mode, void (*function)(void));
unsigned int micros(void);
unsigned int millis(void);
void delay(unsigned int ms);
void delayMicroseconds(unsigned int us);
#endif
