#ifndef SIM_SOFTPWM_H
#define SIM_SOFTPWM_H
int softPwmCreate(int pin, int initialValue, int pwmRange);
void softPwmWrite(int pin, int value);
#endif
