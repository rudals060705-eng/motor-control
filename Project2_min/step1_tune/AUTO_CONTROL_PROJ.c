/* AUTO_CONTROL_PROJ  (Project 2: AXIS 선택 추가, 나머지는 1차 프로젝트 main 세트와 같음) */
/* Usage: sudo ./AUTO_CONTROL_PROJ <reference [rev]> <max time [s]> <encoder counts per rev> <P> <I> <D> */
/* Ex)    sudo ./AUTO_CONTROL_PROJ 10 6 216 10 0 0      (P)   */
/*        sudo ./AUTO_CONTROL_PROJ 10 6 216 10 1 0.5    (PID) */

#include <stdio.h>
#include <stdlib.h>     // atof()
#include <string.h>
#include <signal.h>
#include <wiringPi.h>
#include <softPwm.h>
#include <time.h>
#include <unistd.h>     // geteuid(), fchown()
#include <pthread.h>    // [Project 2] 엔코더 ISR 보호



#define LOOPTIME 10  // Sampling Time [ms]
/* [Project 2] HILS 2축: 컴파일할 때 축을 고른다 (실습 11 배선)
 *   gcc -DAXIS=1 ... → 모터 1 (X축): 엔코더 17·27, PWM 19·26
 *   gcc -DAXIS=2 ... → 모터 2 (Y축): 엔코더 23·24, PWM 20·21
 *   (Makefile이 axis1/, axis2/ 폴더에 각각 만들어 준다) */
#ifndef AXIS
#define AXIS 1
#endif
#if AXIS == 1
#define ENCODERA 17 // Hall Sensor A
#define ENCODERB 27 // Hall Sensor B
#define MOTOR1 19   // Motor DI 1
#define MOTOR2 26   // Motor DI 2
#else
#define ENCODERA 23 // Hall Sensor A (motor 2)
#define ENCODERB 24 // Hall Sensor B (motor 2)
#define MOTOR1 20   // Motor DI 1 (motor 2)
#define MOTOR2 21   // Motor DI 2 (motor 2)
#endif

#define NUM_ROWS 1100   // Size of array (row)
#define NUM_COLUMNS 3   // Size of array (col): time, position, target
#define DAQ_TIME 10000  // Data logging for 10s (max time must be <= this)

#define SHOW_LOG FALSE   // Show position in terminal
#define AUTO_NAME TRUE  // Name CSV file with current date/time

int encA;
int encB;
int encoderPosition = 0;    // Position of Encoder [count]
float redGearPosition = 0;  // Position of Motor [rev]

// Set by arguments
float referencePosition = 0;    // [rev]
unsigned int maxTime = 0;       // Auto exit time [ms]
int encPerRev = 0;              // Encoder counts per 1 rev of output shaft
float pGain = 0;                // P gain
float iGain = 0;                // I gain (0 if not used)
float dGain = 0;                // D gain (0 if not used)

float errorPosition = 0;
float controlInput = 0;     // Output of controller (PWM duty)

unsigned int checkTime;         // [us]
unsigned int checkTimeBefore;   // [us]
unsigned int startTime;         // [us]

int dataIndex = 0;
float dataArray[NUM_ROWS][NUM_COLUMNS]; // 2D array (rows x cols)
FILE* file;
char name[80];          // File name without extension
char filename[100];     // CSV file name

void handle_sigint(int sig) {   // Ctrl+C or max time: stop motor, save CSV and exit
    softPwmWrite(MOTOR1, 0);
    softPwmWrite(MOTOR2, 0);

    fprintf(file, "P gain, I gain, D gain\n");                   // Gains of this run (first 2 rows)
    fprintf(file, "%g, %g, %g\n", pGain, iGain, dGain);
    fprintf(file, "Time (s), Position (rev), Target (rev)\n");   // Header (third row)
    for (int i = 0; i < dataIndex; i++)
    {
        fprintf(file, "%.4f, %.3f, %.3f\n", dataArray[i][0], dataArray[i][1], dataArray[i][2]);
    }
    fclose(file);
    printf("CSV file created: %s\n", filename);   // Last line: Python reads the file name

    delay(100);    // Wait for softPwm threads to set pins LOW before exit
    exit(0);
}

void updateDataArray()  // Save time [s], position [rev] and target [rev]
{
    if (dataIndex >= NUM_ROWS) return;
    if (checkTime - startTime > DAQ_TIME * 1000) return;

    dataArray[dataIndex][0] = (float)(checkTime - startTime) / 1000000.0;
    dataArray[dataIndex][1] = redGearPosition;
    dataArray[dataIndex][2] = referencePosition;
    dataIndex++;
}

// [Project 2] wiringPi는 A, B ISR을 서로 다른 스레드에서 부르므로 동시에 실행되면 카운트를 잃을 수 있음
//   → 두 ISR이 같은 뮤텍스를 잡고 실행 (해석 방식은 1차 그대로)
pthread_mutex_t encLock = PTHREAD_MUTEX_INITIALIZER;

void funcEncoderA()     // Interrupt: edge on encoder A
{
    pthread_mutex_lock(&encLock);
    encA = digitalRead(ENCODERA);
    encB = digitalRead(ENCODERB);
    if (encA == HIGH)   // Rising at A
    {
        if (encB == LOW) encoderPosition++;
        else encoderPosition--;
    }
    else                // Falling at A
    {
        if (encB == LOW) encoderPosition--;
        else encoderPosition++;
    }
    redGearPosition = (float)encoderPosition / encPerRev;
    errorPosition = referencePosition - redGearPosition;
    pthread_mutex_unlock(&encLock);
}

void funcEncoderB()     // Interrupt: edge on encoder B
{
    pthread_mutex_lock(&encLock);
    encA = digitalRead(ENCODERA);
    encB = digitalRead(ENCODERB);
    if (encB == HIGH)   // Rising at B
    {
        if (encA == LOW) encoderPosition--;
        else encoderPosition++;
    }
    else                // Falling at B
    {
        if (encA == LOW) encoderPosition++;
        else encoderPosition--;
    }
    redGearPosition = (float)encoderPosition / encPerRev;
    errorPosition = referencePosition - redGearPosition;
    pthread_mutex_unlock(&encLock);
}

/* ********************************** */
/* ****** REWRITE THIS SECTION ****** */
/* ********************************** */
#define PWM_MAX     100.0   // softPwm range (softPwmCreate(..., 0, 100))
#define DT          (LOOPTIME / 1000.0)  // Nominal control period [s]
#define V_STOP      0.5     // Motor is "stopped" when |filtered velocity| < this [rev/s] (1 count per 10 ms = 0.46)
#define INT_DEADBAND 1      // Stop integrating when |error| <= this many encoder counts (anti-hunting)
#define D_FILTER    0.3     // Low-pass filter for D term (0~1, smaller = smoother)
#define VEL_MAX     10.9    // Faster than this [rev/s] is a glitch (calibration: max speed 6.39 rev/s x 1.7)

float integral = 0;         // Integral of error [rev*s]
float prevPosition = 0;     // Position at last loop [rev] (start = 0)
float dFiltered = 0;        // Filtered velocity [rev/s]
unsigned int prevControlTime = 0;   // Time of last control [us] (0 = first call)

void positionControl(float error)   // Position controller for motor PWM (PID)
{
    // Read the position once (encoder interrupt can change it at any time)
    pthread_mutex_lock(&encLock);       // [Project 2] ISR과 같은 잠금으로 일관된 값 읽기
    float position = redGearPosition;
    pthread_mutex_unlock(&encLock);
    error = referencePosition - position;

    // Real elapsed time: a late loop (OS scheduling) must not look like a speed jump
    unsigned int now = micros();
    float dt = (prevControlTime == 0) ? DT : (now - prevControlTime) / 1000000.0;
    prevControlTime = now;
    if (dt < 0.5 * DT) dt = 0.5 * DT;
    if (dt > 3.0 * DT) dt = 3.0 * DT;

    // D: derivative of measurement, not of error (no kick when target changes)
    //    Encoder is 1/216 rev per count -> raw velocity is noisy: reject glitches, then low-pass
    float velocity = (position - prevPosition) / dt;
    prevPosition = position;
    if (velocity > VEL_MAX || velocity < -VEL_MAX) velocity = dFiltered;   // Glitch: keep last value
    dFiltered += D_FILTER * (velocity - dFiltered);
    float dTerm = -dGain * dFiltered;

    // PID output before saturation
    float pTerm = pGain * error;
    float u = pTerm + iGain * integral + dTerm;

    // Integral: accumulate only the error that remains while the motor is stopped
    //   (e.g. stuck in the deadzone). No integration while moving -> no windup, no
    //   I-induced overshoot, and it works for any P (no fixed distance zone needed).
    float absError = (error > 0) ? error : -error;
    float absVel = (dFiltered > 0) ? dFiltered : -dFiltered;
    int saturated = (u >= PWM_MAX && error > 0) || (u <= -PWM_MAX && error < 0);
    int stopped = absVel < V_STOP;
    int onTarget = absError <= (float)INT_DEADBAND / encPerRev;   // Within encoder resolution
    if (!saturated && stopped && !onTarget) {
        integral += error * dt;
    }
    if (iGain > 0) {        // Clamp: I term alone never exceeds full PWM
        float iMax = PWM_MAX / iGain;
        if (integral > iMax) integral = iMax;
        if (integral < -iMax) integral = -iMax;
    }

    // Output saturation (PWM range)
    controlInput = pTerm + iGain * integral + dTerm;
    if (controlInput > PWM_MAX) controlInput = PWM_MAX;
    if (controlInput < -PWM_MAX) controlInput = -PWM_MAX;

    if (controlInput > 0) {         // Direction by sign (+: MOTOR1, -: MOTOR2)
        softPwmWrite(MOTOR2, 0);    // Turn off the other side first
        softPwmWrite(MOTOR1, (int)controlInput);
    }
    else {
        softPwmWrite(MOTOR1, 0);
        softPwmWrite(MOTOR2, (int)(-controlInput));
    }
}


int main(int argc, char *argv[])
// argc is number of arguments (+1 for program name)
// argv is array of arguments (CHAR)
{
    if (argc != 7) {
        // Exception
        printf("Arguments must be 6\n");
        printf("First arg: reference position (rev)\n");
        printf("Second arg: max time (sec, <= %d)\n", DAQ_TIME / 1000);
        printf("Third arg: encoder counts per 1 rev\n");
        printf("Fourth ~ sixth arg: P gain, I gain, D gain (enter 0 if not used)\n");
        printf("Ex) %s 10 6 216 10 0 0      (P)\n", argv[0]);     // argv[0]: program name
        printf("    %s 10 6 216 10 1 0.5    (PID)\n", argv[0]);
        return 1;
    }

    referencePosition = atof(argv[1]);      // atof: char* -> float
    maxTime = atof(argv[2]) * 1000;         // [s] -> [ms]
    encPerRev = atoi(argv[3]);              // atoi: char* -> int
    pGain = atof(argv[4]);
    iGain = atof(argv[5]);
    dGain = atof(argv[6]);

    if (maxTime > DAQ_TIME) {
        printf("Max time must be <= %d sec\n", DAQ_TIME / 1000);
        return 1;
    }
    if (encPerRev <= 0) {
        printf("Encoder counts must be > 0\n");
        return 1;
    }
    printf("Reference: %.2f rev, Max time: %.2f s, Encoder: %d, Gain: P %g, I %g, D %g\n",
           referencePosition, maxTime / 1000.0, encPerRev, pGain, iGain, dGain);
    if (geteuid() != 0) printf("Warning: run with sudo, or encoder counts may be lost\n");

    if (AUTO_NAME) {    // Date_time + gains, ex) 20261101_204818_P10_I0.5_D0
        char timeText[20];
        time_t now = time(NULL);
        strftime(timeText, sizeof(timeText), "%Y%m%d_%H%M%S", localtime(&now));

        // %g prints numbers without extra zeros (10, 0.5)
        sprintf(name, "%s_P%g_I%g_D%g", timeText, pGain, iGain, dGain);
    }
    else {
        printf("Enter the file name: ");
        scanf("%s", name);
    }
    sprintf(filename, "%s.csv", name);   // Add extension
    file = fopen(filename, "w+");
    if (getenv("SUDO_UID")) fchown(fileno(file), atoi(getenv("SUDO_UID")), atoi(getenv("SUDO_GID")));   // CSV owner: you, not root

    signal(SIGINT, handle_sigint);
    wiringPiSetupGpio();
    pinMode(ENCODERA, INPUT);
    pinMode(ENCODERB, INPUT);
    pullUpDnControl(ENCODERA, PUD_OFF);   // Internal pull OFF (external pull-up circuit)
    pullUpDnControl(ENCODERB, PUD_OFF);   // Internal pull OFF (external pull-up circuit)

    // [Project 2] 다른 축의 PWM 핀을 LOW로 (튜닝하지 않는 축이 움직이지 않게)
    {
        int other[2] = {AXIS == 1 ? 20 : 19, AXIS == 1 ? 21 : 26};
        for (int k = 0; k < 2; k++) { pinMode(other[k], OUTPUT); digitalWrite(other[k], LOW); }
    }

    softPwmCreate(MOTOR1, 0, 100);  // Create soft Pwm
    softPwmCreate(MOTOR2, 0, 100);  // Create soft Pwm

    // Call encoder functions on every edge of A and B
    wiringPiISR(ENCODERA, INT_EDGE_BOTH, funcEncoderA);
    wiringPiISR(ENCODERB, INT_EDGE_BOTH, funcEncoderB);

    errorPosition = referencePosition - redGearPosition;
    checkTimeBefore = micros();
    startTime = micros();
    
    while(1)
    {
        checkTime = micros();
        if (checkTime - checkTimeBefore >= LOOPTIME * 1000)  // Run every LOOPTIME
        {
            positionControl(errorPosition);

            if (SHOW_LOG) {
                printf("gearPos: %f errorPos: %f\n", redGearPosition, errorPosition);
            }

            updateDataArray();

            checkTimeBefore += LOOPTIME * 1000;     // Keep fixed sampling period

            if (checkTime - startTime >= maxTime * 1000)  // Time over
            {
                raise(SIGINT);  // Call handle_sigint (stop motor, save CSV, exit)
            }
        }
    }
    return 0;
}
