/* sim_wiringpi.c : PC에서 Raspberry Pi + Pico HILS를 흉내 내는 시뮬레이터
 *
 * 모터 모델 (실습 11 12쪽, L 무시):  J dω/dt = kt·i − b·ω,  i = (V − ke·ω)/R,  V = 12·(d_fwd − d_rev)/100
 * 엔코더: 1회전 216 엣지(4체배), A/B 직교 신호를 만들고 등록된 ISR을 부른다.
 * 배선: 모터1 PWM 19(정)·26(역), 엔코더 17(A)·27(B) / 모터2 PWM 20·21, 엔코더 23·24 / 리셋 25
 *
 * 환경변수로 모터를 바꿔 "다른 펌웨어"를 연습할 수 있다 (기본값 = 실습 11 값)
 *   SIM_J1 SIM_J2 SIM_B1 SIM_B2 SIM_R1 SIM_R2 SIM_KT1 SIM_KT2 SIM_KE1 SIM_KE2
 *   SIM_DZ1 SIM_DZ2  : 정지 마찰 데드존 [duty %] (기본 0)
 *   SIM_PRESET       : 배포된 펌웨어의 모터 값으로 시작 (Practice1, Practice2, Practice3, Project, hils)
 *                      (HILS_firmware.zip의 .uf2 안 파라미터 표에서 읽은 값: kt=ke=0.28, R=6, V=12, 216 엣지 공통)
 *   SIM_DELAY_MS     : 입력 지연 [ms] (기본 3)
 */
#define _GNU_SOURCE
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "wiringPi.h"
#include "softPwm.h"

#define NPIN 64
#define CPR 216
#define DT_SIM 50e-6
#define DELAY_BUF 4096

static volatile int duty[NPIN];
static volatile int level[NPIN];
static void (*isr[NPIN])(void);
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static struct timespec t0;
static int started = 0;

typedef struct {
    double J, b, R, kt, ke, dz;
    double w, th;           /* rad/s, rad */
    long cnt;               /* 엔코더 카운트 */
    int pf, pr, pa, pb;     /* 핀 */
    double vbuf[DELAY_BUF]; int vi;
} Motor;
static Motor m[2];
static int delay_steps = 60;

static double envd(const char *k, double d) { const char *v = getenv(k); return v ? atof(v) : d; }

/* 펌웨어별 (b1, J1, b2, J2) */
static void preset(double *b1, double *J1, double *b2, double *J2) {
    const char *p = getenv("SIM_PRESET");
    if (!p) return;
    struct { const char *n; double b1, J1, b2, J2; } T[] = {
        {"hils",      7.5e-4, 3.1e-4,  7.5e-4, 4.34e-4},
        {"Practice1", 7.5e-4, 1.66e-3, 7.5e-4, 5.5e-4},
        {"Practice2", 1.0e-3, 6.0e-4,  3.5e-3, 2.2e-3},
        {"Practice3", 8.0e-3, 1.3e-3,  7.5e-4, 1.0e-3},
        {"Project",   4.0e-3, 1.5e-3,  1.5e-3, 7.0e-4}};
    for (unsigned i = 0; i < sizeof T / sizeof T[0]; i++)
        if (!strcmp(p, T[i].n)) { *b1 = T[i].b1; *J1 = T[i].J1; *b2 = T[i].b2; *J2 = T[i].J2; return; }
    fprintf(stderr, "SIM_PRESET %s unknown\n", p);
}

static double now_s(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (t.tv_sec - t0.tv_sec) + (t.tv_nsec - t0.tv_nsec) * 1e-9;
}

static void set_level(int pin, int v) {
    if (level[pin] == v) return;
    level[pin] = v;
    if (isr[pin]) isr[pin]();
}

/* 카운트 하나 진행: Gray 순서 00→10→11→01→00 이 + 방향 (Week_9 ISR 기준) */
static void step_encoder(Motor *mo, int dir) {
    static const int seqA[4] = {0, 1, 1, 0}, seqB[4] = {0, 0, 1, 1};
    mo->cnt += dir;
    int ph = (int)(((mo->cnt % 4) + 4) % 4);
    if (level[mo->pa] != seqA[ph]) set_level(mo->pa, seqA[ph]);
    else set_level(mo->pb, seqB[ph]);
}

static void *sim_thread(void *arg) {
    (void)arg;
    double tlast = now_s();
    for (;;) {
        double t = now_s();
        while (tlast + DT_SIM <= t) {
            tlast += DT_SIM;
            for (int k = 0; k < 2; k++) {
                Motor *mo = &m[k];
                double d = (double)duty[mo->pf] - (double)duty[mo->pr];
                mo->vbuf[mo->vi] = d;
                int j = (mo->vi - delay_steps + DELAY_BUF) % DELAY_BUF;
                mo->vi = (mo->vi + 1) % DELAY_BUF;
                double de = mo->vbuf[j];
                /* 정지 마찰(데드존) 흉내: 멈춰 있고 |duty| < dz 이면 안 움직임 */
                if (fabs(mo->w) < 1e-3 && fabs(de) < mo->dz) { mo->w = 0; continue; }
                double V = 12.0 * de / 100.0;
                double i = (V - mo->ke * mo->w) / mo->R;
                double fr = (mo->dz > 0 && fabs(mo->w) > 1e-3) ? copysign(mo->kt * 12.0 * mo->dz / 100.0 / mo->R, mo->w) : 0;
                mo->w += DT_SIM * (mo->kt * i - mo->b * mo->w - fr) / mo->J;
                mo->th += DT_SIM * mo->w;
                long target = (long)floor(mo->th / (2 * M_PI) * CPR);
                pthread_mutex_lock(&lock);
                while (mo->cnt < target) step_encoder(mo, +1);
                while (mo->cnt > target) step_encoder(mo, -1);
                pthread_mutex_unlock(&lock);
            }
        }
        struct timespec s = {0, 20000}; nanosleep(&s, NULL);
    }
    return NULL;
}

int wiringPiSetupGpio(void) {
    if (started) return 0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    double b1 = 7.5e-4, J1 = 3.1e-4, b2 = 7.5e-4, J2 = 4.34e-4;
    preset(&b1, &J1, &b2, &J2);
    m[0] = (Motor){envd("SIM_J1", J1), envd("SIM_B1", b1), envd("SIM_R1", 6.0),
                   envd("SIM_KT1", 0.28), envd("SIM_KE1", 0.28), envd("SIM_DZ1", 0)};
    m[1] = (Motor){envd("SIM_J2", J2), envd("SIM_B2", b2), envd("SIM_R2", 6.0),
                   envd("SIM_KT2", 0.28), envd("SIM_KE2", 0.28), envd("SIM_DZ2", 0)};
    m[0].pf = 19; m[0].pr = 26; m[0].pa = 17; m[0].pb = 27;
    m[1].pf = 20; m[1].pr = 21; m[1].pa = 23; m[1].pb = 24;
    delay_steps = (int)(envd("SIM_DELAY_MS", 3.0) * 1e-3 / DT_SIM);
    if (delay_steps >= DELAY_BUF) delay_steps = DELAY_BUF - 1;
    pthread_t th; pthread_create(&th, NULL, sim_thread, NULL); pthread_detach(th);
    started = 1;
    return 0;
}
void pinMode(int pin, int mode) { (void)pin; (void)mode; }
void pullUpDnControl(int pin, int pud) { (void)pin; (void)pud; }
void digitalWrite(int pin, int value) {
    if (pin >= 0 && pin < NPIN) duty[pin] = value ? 100 : 0;
    if (pin == 25 && value) {                     /* 리셋: 두 모터 상태 0 (카운트 위상은 유지) */
        for (int k = 0; k < 2; k++) { m[k].w = 0; m[k].th = (double)m[k].cnt * 2 * M_PI / CPR; }
    }
}
int digitalRead(int pin) { return level[pin]; }
int wiringPiISR(int pin, int mode, void (*f)(void)) { (void)mode; isr[pin] = f; return 0; }
unsigned int micros(void) { return (unsigned int)(now_s() * 1e6); }
unsigned int millis(void) { return (unsigned int)(now_s() * 1e3); }
void delay(unsigned int ms) { usleep(ms * 1000); }
void delayMicroseconds(unsigned int us) { usleep(us); }
int softPwmCreate(int pin, int initialValue, int range) { (void)range; duty[pin] = initialValue; return 0; }
void softPwmWrite(int pin, int value) {
    if (value < 0) value = 0;
    if (value > 100) value = 100;
    duty[pin] = value;
}
