/* XY_CONTROL : 2축 이송계(X-Y Table) 제어 프로그램 (메카트로닉스 2차 프로젝트)
 *
 * 1차 프로젝트 AUTO_CONTROL_PROJ.c(main 세트)의 PID를 두 축으로 늘리고
 * 사다리꼴 프로파일, 직선/원호 보간, 피드포워드, 교차결합(CCC), 윤곽오차 기록을 더했다.
 * 위치 단위는 mm (피치 1 mm → 1 rev = 1 mm), 시간은 s, 출력은 PWM duty [%].
 *
 * 사용법 (Raspberry Pi에서 sudo로 실행, 게인은 gains.txt에서 읽음)
 *   sudo ./XY_CONTROL pos  <x_ref> <y_ref> <time>          두 축 위치 스텝      (문제 1·2·4)
 *   sudo ./XY_CONTROL vel  <vx> <vy> <time>                두 축 속도 제어      (문제 3)
 *   sudo ./XY_CONTROL path <path file> [hold time]         경로 파일 실행       (문제 5·6·7, 2단계)
 *   sudo ./XY_CONTROL duty <axis 1|2> <duty> <time>        개루프 duty 입력     (모터 특성 측정)
 *   sudo ./XY_CONTROL sine <axis 0|1|2> <amp> <freq> <time> 사인 목표           (주파수 응답, 0 = 두 축)
 *   맨 끝 옵션: -g <파일> gains.txt 대신 그 파일 / -o <이름> CSV 이름 / -l <ILC 표> 반복학습 보정 입력
 *
 * 제어기 선택 (gains.txt, 기본은 PID + FF):
 *   CTRL 0 = PID + 피드포워드,  CTRL 1 = MPC (축별 2상태 모델, 예측 지평 MPC_N, |u|≤100 제약)
 *   DOB 1   = 외란 관측기 (모델과 실제의 차이를 duty로 추정해 빼 줌, CTRL 0/1 모두와 함께 사용)
 *   ADAPT 1 = 칼만 필터 기반 K_m 온라인 추정 + 불확실성 가중 피드포워드 (가중은 휴리스틱)
 *   ILC     = ILC.py 가 같은 경로를 반복하며 -l 표를 학습
 *
 * 출력: CSV (1행: # 설정 요약, 2행: 열 이름)
 *   t,xr,yr,vxr,vyr,x,y,vx,vy,ux,uy,eps,seg,dt,dtc,dhx,dhy,kmx,kmy,skmx,skmy
 *   dt = 실제 주기, dtc = 계산에 쓴 (제한된) 주기, dh = DOB 추정 외란 [duty], km/skm = 추정 K_m과 표준편차
 *   skx/sky = 엔코더 누락 의심 전이 누적 횟수 (값이 늘어난 행의 vx/vy가 그 순간의 속도·방향)
 *   eps = 윤곽오차 [mm]: 실제 위치에서 전체 목표 경로까지의 최단거리 (path 모드), 그 밖에는 0
 *   마지막 줄에 "CSV file created: 이름" 을 출력 (Python 스크립트가 읽음)
 *
 * 컴파일: gcc -O2 -o XY_CONTROL XY_CONTROL.c -lwiringPi -lm -lpthread   (make)
 * 시뮬레이터: make sim  (PC에서 가상 모터로 연습)
 */

#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <unistd.h>
#include <wiringPi.h>
#include <softPwm.h>

/* ===== 하드웨어 (실습 11 배선) ===== */
#define LOOPTIME 10                 /* 제어 주기 [ms] (공지: 0.01 s) */
#define DT (LOOPTIME / 1000.0)
static const int ENC_A[2] = {17, 23};    /* 모터1(X) A, 모터2(Y) A */
static const int ENC_B[2] = {27, 24};
static const int PWM_F[2] = {19, 20};    /* + 방향 PWM */
static const int PWM_R[2] = {26, 21};    /* − 방향 PWM */
#define RESET_PIN 25                /* HIGH 펄스 → Pico 가상 모터 위치·속도 0 */
#define PWM_MAX 100.0

#define MAX_ROWS 60000              /* 10 ms × 60000 = 600 s */
#define MAX_SEG 64

/* ===== 게인과 설정 (gains.txt) ===== */
typedef struct {
    double kp, ki, kd;      /* 위치 PID [duty/mm], [duty/(mm·s)], [duty/(mm/s)] */
    double kff;             /* 속도 피드포워드 [duty/(mm/s)] = 1/K_m */
    double dzp, dzm;        /* 데드존 보상 [duty]: + 방향, − 방향 */
    double tau;             /* 모터 시정수 [s]: 가속도 피드포워드 Kff·τ·a_ref (0 = 끔) */
    double kvp, kvi;        /* 속도 제어(vel 모드) PI */
} AxisGain;

static AxisGain G[2] = {
    {100, 0, 0, 15.5, 0, 0, 0, 3, 30},
    {100, 0, 0, 15.5, 0, 0, 0, 3, 30},
};
static double KC = 0;           /* CCC 게인 [duty/mm] */
static double VFILT = 0.3;      /* 속도 추정 LPF 계수 (0~1) */
static double SETTLE = 0.3;     /* 구간 끝 정착 대기 [s] */
static double V_STOP = 0.5;     /* 이보다 느리면 "멈춤" [mm/s] (적분 조건) */
static double VEL_MAX = 15.0;   /* 이보다 빠른 속도 측정은 글리치 [mm/s] */
static int ENC = 216;           /* 1 mm(1 rev)당 엔코더 카운트 */
static int USE_RESET = 1;       /* 시작할 때 Pico 리셋 펄스 */
static int USE_FF = 1;          /* 피드포워드 켜기 */
static double VLIM[2] = {4.5, 4.5}; /* 축별 경로 속도 상한 [mm/s] (≈ 0.7 × 최고속도) */
static double UCMAX = 20;       /* CCC 보정 상한 [duty] (tanh로 부드럽게 제한) */
static double dtNow = DT;       /* 이번 주기에 계산에 쓴 간격 [s] (실제 간격을 0.5~3 T로 제한) */
static double dtRaw = DT;       /* 이번 주기의 실제 간격 [s] */

/* 고급 제어 옵션 */
static int CTRL = 0;            /* 0 = PID+FF, 1 = MPC */
static int USE_DOB = 0;         /* 외란 관측기 */
static double DOB_TQ = 0.05;    /* DOB Q 필터 시정수 [s] (클수록 느리고 잡음에 강함) */
static int USE_ADAPT = 0;       /* 베이지안 K_m 추정 */
static double ADAPT_Q = 1e-9;   /* 파라미터 변화(과정) 잡음 분산 */
static double ADAPT_R = 0.05;   /* 속도 측정 잡음 분산 [(mm/s)^2] */
static int MPC_N = 10;          /* 예측 지평 [스텝] */
static double MPC_WP = 1.0, MPC_WV = 0.01, MPC_WU = 1e-5;   /* 위치·속도·출력변화 가중치 */
static double TAU_DEF = 0.025;  /* TAU가 0일 때 모델에 쓸 시정수 [s] */
static float *ilcU[2] = {NULL, NULL};   /* ILC 보정 [duty], 샘플 번호별 */
static int ilcLen = 0;

/* ===== 엔코더 (ISR) =====
 * wiringPi는 핀마다 ISR을 별도 스레드에서 부르므로, A/B ISR이 동시에 실행되면
 * encCount += 1 이 겹쳐 카운트를 잃을 수 있다 (volatile만으로는 막지 못함).
 * → 축마다 뮤텍스로 보호하고, 두 핀을 함께 읽어 "이전 상태 → 지금 상태" 표로 해석한다.
 *   상태 = (A<<1)|B,  + 방향: 00 → 10 → 11 → 01 → 00  (1차 프로젝트 ISR과 같은 방향)
 *   두 비트가 한꺼번에 바뀐 전이 = 엣지를 놓쳤다는 신호. 몇 개를 놓쳤는지(2, 6, …), 방향이 바뀌었는지는
 *   알 수 없으므로 "직전 방향으로 2카운트"는 추정일 뿐이다. 감지 횟수(encSkip)를 끝에 출력해서
 *   실제 Pi에서 누락이 얼마나 생기는지 확인하는 것이 목적이다.
 *    뮤텍스는 동시 갱신 경합을 막을 뿐, ISR 지연에 따른 엣지 누락을 완전히 막지는 못한다.) */
static volatile long encCount[2] = {0, 0};
static int encState[2] = {0, 0};
static int encDir[2] = {0, 0};
static volatile long encSkip[2] = {0, 0};
static pthread_mutex_t encLock[2] = {PTHREAD_MUTEX_INITIALIZER, PTHREAD_MUTEX_INITIALIZER};
static const int QDEC[16] = {   /* index = 이전*4 + 지금 */
     0, -1, +1,  0,     /* 이전 00 */
    +1,  0,  0, -1,     /* 이전 01 */
    -1,  0,  0, +1,     /* 이전 10 */
     0, +1, -1,  0 };   /* 이전 11 */

static void encUpdate(int k) {
    pthread_mutex_lock(&encLock[k]);
    int st = (digitalRead(ENC_A[k]) << 1) | digitalRead(ENC_B[k]);
    int d = QDEC[(encState[k] << 2) | st];
    if (d) encDir[k] = d;
    else if (st != encState[k]) { d = 2 * encDir[k]; encSkip[k]++; }   /* 2비트 동시 변화 */
    encCount[k] += d;
    encState[k] = st;
    pthread_mutex_unlock(&encLock[k]);
}
static long encRead(int k) {
    pthread_mutex_lock(&encLock[k]);
    long c = encCount[k];
    pthread_mutex_unlock(&encLock[k]);
    return c;
}
static void isrX(void) { encUpdate(0); }
static void isrY(void) { encUpdate(1); }

/* ===== PWM 출력 ===== */
static void writePwm(int k, double u) {
    if (u > PWM_MAX) u = PWM_MAX;
    if (u < -PWM_MAX) u = -PWM_MAX;
    int d = (int)(fabs(u) + 0.5);           /* 버림 대신 반올림 */
    if (u >= 0) { softPwmWrite(PWM_R[k], 0); softPwmWrite(PWM_F[k], d); }
    else        { softPwmWrite(PWM_F[k], 0); softPwmWrite(PWM_R[k], d); }
}

/* ===== 축 제어기 상태 ===== */
typedef struct {
    double pos, posPrev, vhat;  /* [mm], [mm/s] */
    double integ;               /* 위치 적분 [mm·s] */
    double vinteg;              /* 속도 적분 [mm] */
    double u;                   /* 마지막 출력 [duty] */
    double vraw, vrawPrev;      /* 필터 안 한 속도 [mm/s] */
    double uprev;               /* 지난 주기에 실제로 낸 duty (포화 후) */
    double dhat;                /* DOB 외란 추정 [duty] */
    double bhat, Pb;            /* ADAPT: 이산 모델 v[k+1] = a v[k] + b u[k] 의 b 추정값과 분산 */
    double kmhat, skm;          /* 추정 K_m, 표준편차 */
    double umpc[32];            /* MPC 직전 해 (warm start) */
} AxisState;
static AxisState S[2];


/* 위치 제어: PID(1차 main 세트 규칙) + 속도·가속도 피드포워드 + 외부 보정(CCC)
 *   D 항 Kd·(v_ref − v̂) = Kd·d(e)/dt : 위치 오차의 미분. 목표가 고정이면 −Kd·v̂ (1차와 같음) */
/* 피드포워드에 쓸 1/K_m: ADAPT면 추정 K_m을 쓰되, 불확실성(σ)이 클수록 줄여서 사용.
 *   가중 K̂²/(K̂²+σ²)는 휴리스틱이다 (베이지안 최적 제어에서 유도한 것이 아님). */
static double kffUse(int k) {
    if (!USE_ADAPT || S[k].kmhat <= 0) return G[k].kff;
    double km = S[k].kmhat, s2 = S[k].skm * S[k].skm;
    return (1.0 / km) * (km * km / (km * km + s2));
}
static double tauOf(int k) { return G[k].tau > 0 ? G[k].tau : TAU_DEF; }

static double dzFor(const AxisGain *g, double dir) { return dir > 0 ? g->dzp : (dir < 0 ? -g->dzm : 0); }

static double positionControl(int k, double ref, double vref, double aref, double extra) {
    AxisGain *g = &G[k]; AxisState *s = &S[k];
    double e = ref - s->pos;
    double tol = 1.0 / ENC;                     /* 1카운트 */

    double pTerm = g->kp * e;
    double dTerm = g->kd * (vref - s->vhat);
    double ff = USE_FF ? kffUse(k) * (vref + g->tau * aref) : 0;   /* 모델 v/u = Km/(τs+1) 의 역 */
    double dz = 0;
    if (fabs(vref) > 1e-6) dz = dzFor(g, vref);                  /* 움직이는 중: 목표 방향으로 */
    else if (fabs(e) > 2 * tol) dz = dzFor(g, e);                /* 정지 목표: 허용대 밖일 때만 */
    double u = pTerm + g->ki * s->integ + dTerm + ff + dz + extra;

    /* 적분: 목표도 멈춰 있고(v_ref = 0) 모터도 멈춰 있고, 포화가 아니고, 1카운트 넘게 남았을 때만
     *   (경로 추종 중 한 축 속도가 0을 지날 때 적분이 쌓이지 않게) */
    int saturated = (u >= PWM_MAX && e > 0) || (u <= -PWM_MAX && e < 0);
    if (!saturated && fabs(vref) < 1e-6 && fabs(s->vhat) < V_STOP && fabs(e) > tol) s->integ += e * dtNow;
    if (g->ki > 0) {
        double imax = PWM_MAX / g->ki;
        if (s->integ > imax) s->integ = imax;
        if (s->integ < -imax) s->integ = -imax;
    }
    u = pTerm + g->ki * s->integ + dTerm + ff + dz + extra;
    if (u > PWM_MAX) u = PWM_MAX;
    if (u < -PWM_MAX) u = -PWM_MAX;
    return u;
}

/* 속도 제어: 피드포워드 + PI (+ anti-windup) */
static double velocityControl(int k, double vref) {
    AxisGain *g = &G[k]; AxisState *s = &S[k];
    double ev = vref - s->vhat;
    double ff = g->kff * vref + (fabs(vref) > 1e-6 ? dzFor(g, vref) : 0);
    double u = ff + g->kvp * ev + g->kvi * s->vinteg;
    int saturated = (u >= PWM_MAX && ev > 0) || (u <= -PWM_MAX && ev < 0);
    if (!saturated) s->vinteg += ev * dtNow;
    u = ff + g->kvp * ev + g->kvi * s->vinteg;
    if (u > PWM_MAX) u = PWM_MAX;
    if (u < -PWM_MAX) u = -PWM_MAX;
    return u;
}

/* ===== 사다리꼴 프로파일: 거리 L, 최고속도 V, 가속시간 ts → 시각 t의 s, v ===== */
static double trapTime(double L, double V, double ts) {
    if (L <= 0) return 0;
    if (L < V * ts) V = L / ts;                 /* 짧으면 삼각형 */
    return L / V + ts;
}
static void trap(double t, double L, double V, double ts, double *s, double *v, double *a_out) {
    if (L <= 0) { *s = 0; *v = 0; *a_out = 0; return; }
    if (ts < 1e-3) ts = 1e-3;
    if (L < V * ts) V = L / ts;
    double a = V / ts, T = L / V + ts;
    if (t <= 0)          { *s = 0; *v = 0; *a_out = 0; }
    else if (t < ts)     { *s = 0.5 * a * t * t; *v = a * t; *a_out = a; }
    else if (t < T - ts) { *s = 0.5 * V * ts + V * (t - ts); *v = V; *a_out = 0; }
    else if (t < T)      { *s = L - 0.5 * a * (T - t) * (T - t); *v = a * (T - t); *a_out = -a; }
    else                 { *s = L; *v = 0; *a_out = 0; }
}

/* ===== 경로 (path 파일) ===== */
enum { SEG_LINE, SEG_ARC, SEG_WAIT };
typedef struct {
    int type;
    double x0, y0, x1, y1;      /* 시작점, 끝점 */
    double cx, cy, R, th0, sweep;   /* 원호: 중심, 반지름, 시작각, 회전각 [rad] (+ 반시계) */
    double L, V, ts, T, settle; /* 길이, 최고속도, 가속시간, 이동시간, 정착대기 */
    double ux, uy;              /* 직선 방향 */
} Seg;
static Seg seg[MAX_SEG];
static int nseg = 0;

static int loadPath(const char *fn) {
    FILE *f = fopen(fn, "r");
    if (!f) { printf("Path file not found: %s\n", fn); return -1; }
    char line[256];
    double x = 0, y = 0, V = 4.0, ts = 0.3, settle = SETTLE;
    while (fgets(line, sizeof line, f)) {
        char *c = strchr(line, '#'); if (c) *c = 0;
        char cmd[16]; double a[6];
        int n = sscanf(line, "%15s %lf %lf %lf %lf %lf %lf", cmd, &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]);
        if (n < 1) continue;
        for (char *p = cmd; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;
        if (nseg >= MAX_SEG) { printf("Too many segments (max %d)\n", MAX_SEG); break; }
        Seg *s = &seg[nseg];
        memset(s, 0, sizeof *s);
        s->x0 = x; s->y0 = y;
        if (!strcmp(cmd, "SPEED") && n >= 2) { V = a[0]; if (n >= 3) ts = a[1]; continue; }   /* 기본 V, ts */
        if (!strcmp(cmd, "SETTLE") && n >= 2) { settle = a[0]; continue; }
        if (!strcmp(cmd, "LINE") && n >= 3) {           /* LINE x1 y1 [V ts] */
            s->type = SEG_LINE; s->x1 = a[0]; s->y1 = a[1];
            s->V = (n >= 4) ? a[2] : V; s->ts = (n >= 5) ? a[3] : ts;
            s->L = hypot(s->x1 - x, s->y1 - y);
            s->ux = s->L > 0 ? (s->x1 - x) / s->L : 1; s->uy = s->L > 0 ? (s->y1 - y) / s->L : 0;
            /* 축별 속도 상한: 각 축 속도 = V·|u| ≤ VLIM */
            double vmax = 1e9;
            if (fabs(s->ux) > 1e-9 && VLIM[0] / fabs(s->ux) < vmax) vmax = VLIM[0] / fabs(s->ux);
            if (fabs(s->uy) > 1e-9 && VLIM[1] / fabs(s->uy) < vmax) vmax = VLIM[1] / fabs(s->uy);
            if (s->V > vmax) { printf("Segment %d: V %.2f -> %.2f mm/s (axis limit)\n", nseg + 1, s->V, vmax); s->V = vmax; }
        } else if (!strcmp(cmd, "ARC") && n >= 4) {     /* ARC cx cy sweep_deg [V ts] (+ = 반시계) */
            s->type = SEG_ARC; s->cx = a[0]; s->cy = a[1]; s->sweep = a[2] * M_PI / 180.0;
            s->V = (n >= 5) ? a[3] : V; s->ts = (n >= 6) ? a[4] : ts;
            s->R = hypot(x - s->cx, y - s->cy);
            if (s->R < 1e-6) { printf("ARC: start point is the center\n"); fclose(f); return -1; }
            s->th0 = atan2(y - s->cy, x - s->cx);
            s->L = s->R * fabs(s->sweep);
            s->x1 = s->cx + s->R * cos(s->th0 + s->sweep); s->y1 = s->cy + s->R * sin(s->th0 + s->sweep);
            double vmax = VLIM[0] < VLIM[1] ? VLIM[0] : VLIM[1];     /* 원에서는 두 축 모두 최대 V까지 */
            if (s->V > vmax) { printf("Segment %d: V %.2f -> %.2f mm/s (axis limit)\n", nseg + 1, s->V, vmax); s->V = vmax; }
        } else if (!strcmp(cmd, "WAIT") && n >= 2) {    /* WAIT sec */
            s->type = SEG_WAIT; s->x1 = x; s->y1 = y; s->T = a[0]; s->settle = 0;
            nseg++; continue;
        } else { printf("Bad path line: %s\n", line); fclose(f); return -1; }
        s->T = trapTime(s->L, s->V, s->ts);
        s->settle = settle;
        x = s->x1; y = s->y1;
        nseg++;
    }
    fclose(f);
    if (nseg == 0) { printf("No segment in %s\n", fn); return -1; }
    return 0;
}

/* 구간 k의 시각 t에서 목표 위치·속도 */
static void segRef(const Seg *s, double t, double *xr, double *yr, double *vx, double *vy, double *ax, double *ay) {
    *ax = *ay = 0;
    if (s->type == SEG_WAIT) { *xr = s->x1; *yr = s->y1; *vx = *vy = 0; return; }
    double d, v, a;
    trap(t, s->L, s->V, s->ts, &d, &v, &a);
    if (s->type == SEG_LINE) {
        *xr = s->x0 + d * s->ux; *yr = s->y0 + d * s->uy;
        *vx = v * s->ux; *vy = v * s->uy;
        *ax = a * s->ux; *ay = a * s->uy;
    } else {
        double dir = s->sweep >= 0 ? 1 : -1;
        double th = s->th0 + dir * d / s->R;
        double c = cos(th), sn = sin(th);
        *xr = s->cx + s->R * c; *yr = s->cy + s->R * sn;
        *vx = -dir * v * sn; *vy = dir * v * c;
        /* 접선 가속도 a + 구심 가속도 v²/R (중심 방향) */
        *ax = -dir * a * sn - v * v / s->R * c;
        *ay = dir * a * c - v * v / s->R * sn;
    }
}

/* 점 (px,py)에서 구간까지 최단거리 */
static double segDist(const Seg *s, double px, double py) {
    if (s->type == SEG_WAIT) return hypot(px - s->x1, py - s->y1);
    if (s->type == SEG_LINE) {
        double ax = s->x1 - s->x0, ay = s->y1 - s->y0, L2 = ax * ax + ay * ay;
        double t = L2 > 0 ? ((px - s->x0) * ax + (py - s->y0) * ay) / L2 : 0;
        if (t < 0) t = 0;
        if (t > 1) t = 1;
        return hypot(px - (s->x0 + t * ax), py - (s->y0 + t * ay));
    }
    double r = hypot(px - s->cx, py - s->cy);
    if (fabs(s->sweep) >= 2 * M_PI - 1e-9) return fabs(r - s->R);
    double th = atan2(py - s->cy, px - s->cx);
    double rel = (th - s->th0) * (s->sweep >= 0 ? 1 : -1);    /* 회전 방향으로 잰 각 */
    rel = fmod(rel, 2 * M_PI); if (rel < 0) rel += 2 * M_PI;
    if (rel <= fabs(s->sweep)) return fabs(r - s->R);
    double d0 = hypot(px - s->x0, py - s->y0), d1 = hypot(px - s->x1, py - s->y1);
    return d0 < d1 ? d0 : d1;
}

/* 현재 구간 기준의 부호 있는 윤곽오차와 법선 방향 (CCC용) */
static double segSignedErr(const Seg *s, double xr, double yr, double px, double py, double *nx, double *ny) {
    if (s->type == SEG_LINE && s->L > 0) {
        *nx = -s->uy; *ny = s->ux;
        return (xr - px) * (*nx) + (yr - py) * (*ny);
    }
    if (s->type == SEG_ARC) {
        double dx = px - s->cx, dy = py - s->cy, r = hypot(dx, dy);
        if (r < 1e-9) { *nx = *ny = 0; return 0; }
        *nx = dx / r; *ny = dy / r;                 /* 바깥 방향 */
        return s->R - r;                             /* 안쪽에 있으면 + → 바깥으로 민다 */
    }
    *nx = *ny = 0; return 0;
}

/* ===== 목표 생성 (상태 없음: 어떤 시각 t든 계산 가능 → MPC가 미래 목표를 볼 수 있음) ===== */
typedef struct { double x[2], v[2], a[2]; int seg; } Ref;
static const char *MODE = "";
static double P1 = 0, P2 = 0;          /* 모드 인자 */
static int AXSEL = 0;
static double segT0[MAX_SEG + 1];       /* 구간 시작 시각 */

static void getRef(double t, Ref *r) {
    memset(r, 0, sizeof *r);
    if (!strcmp(MODE, "pos")) { r->x[0] = P1; r->x[1] = P2; return; }
    if (!strcmp(MODE, "sine")) {
        double w = 2 * M_PI * P2;
        for (int k = 0; k < 2; k++) {
            if ((k == 0 && AXSEL == 2) || (k == 1 && AXSEL == 1)) continue;
            r->x[k] = P1 * sin(w * t); r->v[k] = P1 * w * cos(w * t); r->a[k] = -P1 * w * w * sin(w * t);
        }
        return;
    }
    if (strcmp(MODE, "path")) return;
    int i = 0;
    while (i < nseg && t >= segT0[i + 1]) i++;
    r->seg = i;
    if (i >= nseg) { r->x[0] = seg[nseg - 1].x1; r->x[1] = seg[nseg - 1].y1; return; }
    segRef(&seg[i], t - segT0[i], &r->x[0], &r->x[1], &r->v[0], &r->v[1], &r->a[0], &r->a[1]);
}

/* ===== MPC: 축마다 이산 모델  v[i+1] = a·v[i] + b·(u[i] + d̂),  x[i+1] = x[i] + T·v[i+1]
 *   비용 J = Σ WP(x−x_ref)² + WV(v−v_ref)² + WU(Δu)²   (i = 1..N)
 *   J = ½uᵀHu − gᵀu 꼴 → 제약 없는 해 u = H⁻¹g, |u|>100이면 투영 경사법으로 |u|≤100 제약 해
 *   첫 입력만 쓰고 다음 주기에 다시 푼다 (receding horizon). H⁻¹은 시작할 때 한 번 계산. */
#define NMAX 30
typedef struct { int N; double a, b; double Gv[NMAX][NMAX], Gx[NMAX][NMAX], Fv[NMAX], Fx[NMAX];
                 double H[NMAX][NMAX], Hinv[NMAX][NMAX], Lip; } MpcModel;
static MpcModel M[2];
static long mpcNoConv = 0;          /* 투영 경사법이 300회 안에 수렴 못 한 횟수 */
static unsigned int ctrlMaxUs = 0;  /* 한 주기 계산(측정~출력)에 걸린 최대 시간 [µs] */
static long ctrlOver = 0;           /* 계산이 5 ms를 넘은 주기 수 */

static int invert(int n, double A[NMAX][NMAX], double Inv[NMAX][NMAX]) {
    double W[NMAX][2 * NMAX];
    for (int i = 0; i < n; i++) for (int j = 0; j < 2 * n; j++) W[i][j] = j < n ? A[i][j] : (j - n == i);
    for (int c = 0; c < n; c++) {
        int p = c; for (int r = c + 1; r < n; r++) if (fabs(W[r][c]) > fabs(W[p][c])) p = r;
        if (fabs(W[p][c]) < 1e-15) return -1;
        if (p != c) for (int j = 0; j < 2 * n; j++) { double tmp = W[c][j]; W[c][j] = W[p][j]; W[p][j] = tmp; }
        double d = W[c][c]; for (int j = 0; j < 2 * n; j++) W[c][j] /= d;
        for (int r = 0; r < n; r++) if (r != c) { double f = W[r][c]; for (int j = 0; j < 2 * n; j++) W[r][j] -= f * W[c][j]; }
    }
    for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) Inv[i][j] = W[i][j + n];
    return 0;
}

static void mpcSetup(int k, double km) {
    MpcModel *m = &M[k];
    int N = MPC_N < 2 ? 2 : (MPC_N > NMAX ? NMAX : MPC_N);
    m->N = N; m->a = exp(-DT / tauOf(k)); m->b = km * (1 - m->a);
    memset(m->Gv, 0, sizeof m->Gv); memset(m->Gx, 0, sizeof m->Gx);
    for (int i = 0; i < N; i++) {                       /* 행 i = 예측 i+1 스텝 뒤 */
        m->Fv[i] = pow(m->a, i + 1);
        for (int j = 0; j <= i; j++) m->Gv[i][j] = pow(m->a, i - j) * m->b;
    }
    for (int i = 0; i < N; i++) {                       /* x_{i+1} = x0 + T Σ_{m≤i} v_{m+1} */
        m->Fx[i] = 0;
        for (int q = 0; q <= i; q++) { m->Fx[i] += DT * m->Fv[q]; for (int j = 0; j < N; j++) m->Gx[i][j] += DT * m->Gv[q][j]; }
    }
    for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) {
        double h = 0;
        for (int q = 0; q < N; q++) h += MPC_WP * m->Gx[q][i] * m->Gx[q][j] + MPC_WV * m->Gv[q][i] * m->Gv[q][j];
        if (i == j) h += MPC_WU * (i < N - 1 ? 2 : 1);   /* DᵀD: Δu 벌점 */
        if (j == i + 1 || i == j + 1) h -= MPC_WU;
        m->H[i][j] = h;
    }
    invert(N, m->H, m->Hinv);
    /* 투영 경사법 보폭: H의 최대 고유값 (거듭제곱법) */
    double v[NMAX], w[NMAX], lam = 1;
    for (int i = 0; i < N; i++) v[i] = 1;
    for (int it = 0; it < 50; it++) {
        double nrm = 0;
        for (int i = 0; i < N; i++) { w[i] = 0; for (int j = 0; j < N; j++) w[i] += m->H[i][j] * v[j]; nrm += w[i] * w[i]; }
        nrm = sqrt(nrm); lam = nrm; for (int i = 0; i < N; i++) v[i] = w[i] / nrm;
    }
    m->Lip = lam;
}

static double mpcControl(int k, double t) {
    MpcModel *m = &M[k]; AxisState *s = &S[k];
    int N = m->N;
    double g[NMAX], u[NMAX], d = USE_DOB ? s->dhat : 0;
    double xr[NMAX], vr[NMAX];
    for (int i = 0; i < N; i++) { Ref r; getRef(t + (i + 1) * DT, &r); xr[i] = r.x[k]; vr[i] = r.v[k]; }
    for (int i = 0; i < N; i++) {                       /* g = Gᵀ W (r − F·state − G·d) + WU·Dᵀ d0 */
        g[i] = 0;
        for (int q = 0; q < N; q++) {
            double dsum = 0; for (int j = 0; j < N; j++) dsum += m->Gx[q][j];
            double dsv = 0;  for (int j = 0; j < N; j++) dsv += m->Gv[q][j];
            double ex = xr[q] - (s->pos + m->Fx[q] * s->vhat) - dsum * d;
            double ev = vr[q] - m->Fv[q] * s->vhat - dsv * d;
            g[i] += MPC_WP * m->Gx[q][i] * ex + MPC_WV * m->Gv[q][i] * ev;
        }
    }
    g[0] += MPC_WU * s->uprev;
    int clipped = 0;
    for (int i = 0; i < N; i++) {
        u[i] = 0; for (int j = 0; j < N; j++) u[i] += m->Hinv[i][j] * g[j];
        if (u[i] > PWM_MAX) { u[i] = PWM_MAX; clipped = 1; }
        if (u[i] < -PWM_MAX) { u[i] = -PWM_MAX; clipped = 1; }
    }
    if (clipped) {                                      /* 제약 QP: 투영 경사법 */
        int it;
        for (it = 0; it < 300; it++) {
            double gr[NMAX], step = 0;
            for (int i = 0; i < N; i++) { gr[i] = -g[i]; for (int j = 0; j < N; j++) gr[i] += m->H[i][j] * u[j]; }
            for (int i = 0; i < N; i++) {
                double un = u[i] - gr[i] / m->Lip;
                if (un > PWM_MAX) un = PWM_MAX;
                if (un < -PWM_MAX) un = -PWM_MAX;
                step += fabs(un - u[i]); u[i] = un;
            }
            if (step < 1e-4) break;                       /* 수렴 */
        }
        if (it == 300) mpcNoConv++;                       /* 수렴 못 함: 마지막 해 사용, 횟수 기록 */
    }
    for (int i = 0; i < N; i++) s->umpc[i] = u[i];
    return u[0];
}

/* ===== 관측기·추정기 (매 주기, 측정 직후) =====
 *   이산 모델 v[k] = a·v[k−1] + b·(u[k−1] + d),  a = e^{−T/τ},  b = K_m(1 − a)
 *   DOB  : d_raw = (v[k] − a·v[k−1])/b − u[k−1],  d̂ ← d̂ + β(d_raw − d̂)  (β: Q 필터)
 *   ADAPT: y = v[k] − a·v[k−1] = b·u[k−1] + 잡음 → 스칼라 칼만 필터로 b와 분산 P 갱신
 *          K_m = b/(1−a), σ_Km = √P/(1−a). 포화·정지 구간은 정보가 없어 갱신하지 않음 */
static void observe(int k) {
    AxisState *s = &S[k];
    double a = exp(-dtNow / tauOf(k));
    if (USE_DOB) {
        double km = (USE_ADAPT && s->kmhat > 0) ? s->kmhat : 1.0 / G[k].kff;
        double b = km * (1 - a);
        double draw = (s->vraw - a * s->vrawPrev) / b - s->uprev;
        double beta = dtNow / (DOB_TQ + dtNow);
        s->dhat += beta * (draw - s->dhat);
        if (s->dhat > 50) s->dhat = 50;
        if (s->dhat < -50) s->dhat = -50;
    }
    if (USE_ADAPT) {
        double phi = s->uprev - dzFor(&G[k], s->uprev);       /* 데드존 뺀 유효 입력 */
        if (fabs(s->uprev) < 0.95 * PWM_MAX && fabs(phi) > 3) {
            double y = s->vraw - a * s->vrawPrev;
            double K = s->Pb * phi / (phi * phi * s->Pb + ADAPT_R);
            s->bhat += K * (y - phi * s->bhat);
            s->Pb = (1 - K * phi) * s->Pb;
            double b0 = (1.0 / G[k].kff) * (1 - a);           /* 양수 제약: 명목값의 0.2~5배 */
            if (s->bhat < 0.2 * b0) s->bhat = 0.2 * b0;
            if (s->bhat > 5.0 * b0) s->bhat = 5.0 * b0;
        }
        s->Pb += ADAPT_Q;
        s->kmhat = s->bhat / (1 - a);
        s->skm = sqrt(s->Pb) / (1 - a);
    }
}

/* ===== 기록 ===== */
typedef struct { float t, xr, yr, vxr, vyr, x, y, vx, vy, ux, uy, eps, dt, dtc, dhx, dhy, kmx, kmy, skmx, skmy; int skx, sky; short seg; } Row;
static Row *rows;
static int nrow = 0;
static char csvName[160];
static char header[768];

static void stopAll(void) { for (int k = 0; k < 2; k++) { softPwmWrite(PWM_F[k], 0); softPwmWrite(PWM_R[k], 0); } }

static void finish(int sig) {
    (void)sig;
    stopAll();
    FILE *f = fopen(csvName, "w");
    if (f) {
        if (getenv("SUDO_UID") && fchown(fileno(f), atoi(getenv("SUDO_UID")), atoi(getenv("SUDO_GID")))) { }
        fprintf(f, "# %s\n", header);
        fprintf(f, "t,xr,yr,vxr,vyr,x,y,vx,vy,ux,uy,eps,seg,dt,dtc,dhx,dhy,kmx,kmy,skmx,skmy,skx,sky\n");
        for (int i = 0; i < nrow; i++) {
            Row *r = &rows[i];
            fprintf(f, "%.4f,%.4f,%.4f,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.1f,%.1f,%.4f,%d,%.4f,%.4f,%.2f,%.2f,%.5f,%.5f,%.5f,%.5f,%d,%d\n",
                    r->t, r->xr, r->yr, r->vxr, r->vyr, r->x, r->y, r->vx, r->vy, r->ux, r->uy, r->eps, r->seg, r->dt, r->dtc, r->dhx, r->dhy, r->kmx, r->kmy, r->skmx, r->skmy, r->skx, r->sky);
        }
        fclose(f);
        printf("Encoder 2-bit jumps (suspected missed edges): X %ld, Y %ld\n", encSkip[0], encSkip[1]);
        printf("Control compute: max %u us, over 5 ms: %ld loops, MPC not converged: %ld\n", ctrlMaxUs, ctrlOver, mpcNoConv);
        printf("CSV file created: %s\n", csvName);
    }
    delay(100);
    exit(0);
}

/* ===== gains.txt 읽기 ===== */
static void loadGains(const char *fn) {
    FILE *f = fopen(fn, "r");
    if (!f) { printf("Warning: %s not found, using defaults\n", fn); return; }
    char line[256], key[32]; double v;
    while (fgets(line, sizeof line, f)) {
        char *c = strchr(line, '#'); if (c) *c = 0;
        if (sscanf(line, "%31s %lf", key, &v) != 2) continue;
        for (int k = 0; k < 2; k++) {
            char p[3] = {k ? 'Y' : 'X', '_', 0};
            if (strncmp(key, p, 2)) continue;
            const char *n = key + 2;
            if (!strcmp(n, "KP")) G[k].kp = v;
            else if (!strcmp(n, "KI")) G[k].ki = v;
            else if (!strcmp(n, "KD")) G[k].kd = v;
            else if (!strcmp(n, "KFF")) G[k].kff = v;
            else if (!strcmp(n, "DZ")) G[k].dzp = G[k].dzm = v;
            else if (!strcmp(n, "DZP")) G[k].dzp = v;
            else if (!strcmp(n, "DZM")) G[k].dzm = v;
            else if (!strcmp(n, "TAU")) G[k].tau = v;
            else if (!strcmp(n, "KVP")) G[k].kvp = v;
            else if (!strcmp(n, "KVI")) G[k].kvi = v;
        }
        if (!strcmp(key, "KC")) KC = v;
        else if (!strcmp(key, "VFILT")) VFILT = v;
        else if (!strcmp(key, "SETTLE")) SETTLE = v;
        else if (!strcmp(key, "V_STOP")) V_STOP = v;
        else if (!strcmp(key, "VEL_MAX")) VEL_MAX = v;
        else if (!strcmp(key, "ENC")) ENC = (int)v;
        else if (!strcmp(key, "USE_RESET")) USE_RESET = (int)v;
        else if (!strcmp(key, "USE_FF")) USE_FF = (int)v;
        else if (!strcmp(key, "VLIM_X")) VLIM[0] = v;
        else if (!strcmp(key, "VLIM_Y")) VLIM[1] = v;
        else if (!strcmp(key, "UCMAX")) UCMAX = v;
        else if (!strcmp(key, "CTRL")) CTRL = (int)v;
        else if (!strcmp(key, "DOB")) USE_DOB = (int)v;
        else if (!strcmp(key, "DOB_TQ")) DOB_TQ = v;
        else if (!strcmp(key, "ADAPT")) USE_ADAPT = (int)v;
        else if (!strcmp(key, "ADAPT_Q")) ADAPT_Q = v;
        else if (!strcmp(key, "ADAPT_R")) ADAPT_R = v;
        else if (!strcmp(key, "MPC_N")) MPC_N = (int)v;
        else if (!strcmp(key, "MPC_WP")) MPC_WP = v;
        else if (!strcmp(key, "MPC_WV")) MPC_WV = v;
        else if (!strcmp(key, "MPC_WU")) MPC_WU = v;
    }
    fclose(f);
}

static void usage(const char *p) {
    printf("Usage:\n");
    printf("  sudo %s pos  <x_ref> <y_ref> <time>\n", p);
    printf("  sudo %s vel  <vx> <vy> <time>\n", p);
    printf("  sudo %s path <path file> [hold time]\n", p);
    printf("  sudo %s duty <axis 1|2> <duty> <time>\n", p);
    printf("  sudo %s sine <axis 0|1|2> <amp> <freq> <time>\n", p);
    printf("  options at the end: -g <gains file>  -o <csv name>  -l <ILC table>\n");
}

static int loadIlc(const char *fn) {
    FILE *f = fopen(fn, "r");
    if (!f) { printf("ILC file not found: %s\n", fn); return -1; }
    ilcU[0] = calloc(MAX_ROWS, sizeof(float)); ilcU[1] = calloc(MAX_ROWS, sizeof(float));
    char line[128]; float a, b;
    while (fgets(line, sizeof line, f) && ilcLen < MAX_ROWS)
        if (sscanf(line, "%f,%f", &a, &b) == 2) { ilcU[0][ilcLen] = a; ilcU[1][ilcLen] = b; ilcLen++; }
    fclose(f);
    printf("ILC table: %d samples\n", ilcLen);
    return 0;
}

int main(int argc, char *argv[]) {
    const char *gfile = "gains.txt", *oname = NULL, *ilcFile = NULL;
    while (argc >= 3 && argv[argc - 2][0] == '-') {        /* 끝의 옵션 */
        if (!strcmp(argv[argc - 2], "-g")) gfile = argv[argc - 1];
        else if (!strcmp(argv[argc - 2], "-o")) oname = argv[argc - 1];
        else if (!strcmp(argv[argc - 2], "-l")) ilcFile = argv[argc - 1];
        else break;
        argc -= 2;
    }
    if (argc < 2) { usage(argv[0]); return 1; }
    const char *mode = argv[1];
    MODE = mode;
    loadGains(gfile);
    if (ilcFile && loadIlc(ilcFile) < 0) return 1;

    double T = 0;
    if (!strcmp(mode, "pos") || !strcmp(mode, "vel")) {
        if (argc != 5) { usage(argv[0]); return 1; }
        P1 = atof(argv[2]); P2 = atof(argv[3]); T = atof(argv[4]);
    } else if (!strcmp(mode, "path")) {
        if (argc < 3) { usage(argv[0]); return 1; }
        if (loadPath(argv[2]) < 0) return 1;
        double hold = argc >= 4 ? atof(argv[3]) : 1.0;
        segT0[0] = 0;
        for (int i = 0; i < nseg; i++) segT0[i + 1] = segT0[i] + seg[i].T + seg[i].settle;
        T = segT0[nseg] + hold;
    } else if (!strcmp(mode, "duty")) {
        if (argc != 5) { usage(argv[0]); return 1; }
        AXSEL = atoi(argv[2]); P1 = atof(argv[3]); T = atof(argv[4]);
        if (AXSEL < 1 || AXSEL > 2) { printf("axis must be 1 or 2\n"); return 1; }
    } else if (!strcmp(mode, "sine")) {
        if (argc != 6) { usage(argv[0]); return 1; }
        AXSEL = atoi(argv[2]); P1 = atof(argv[3]); P2 = atof(argv[4]); T = atof(argv[5]);
    } else { usage(argv[0]); return 1; }
    if (T <= 0 || T * 1000 / LOOPTIME >= MAX_ROWS) { printf("Time must be 0 < T < %d s\n", MAX_ROWS * LOOPTIME / 1000); return 1; }

    rows = calloc(MAX_ROWS, sizeof(Row));
    if (!rows) { printf("Out of memory\n"); return 1; }

    /* 추정기·MPC 초기화 */
    for (int k = 0; k < 2; k++) {
        double a = exp(-DT / tauOf(k)), km0 = 1.0 / G[k].kff;
        S[k].bhat = km0 * (1 - a);
        S[k].Pb = pow(0.5 * S[k].bhat, 2);              /* 사전 분포: 명목값 ± 50% (1σ) */
        S[k].kmhat = km0; S[k].skm = 0.5 * km0;
        mpcSetup(k, km0);
    }

    /* CSV 이름과 설정 요약 */
    char ts[20]; time_t now = time(NULL);
    strftime(ts, sizeof ts, "%Y%m%d_%H%M%S", localtime(&now));
    if (oname) snprintf(csvName, sizeof csvName, "%s%s", oname, strstr(oname, ".csv") ? "" : ".csv");
    else if (!strcmp(mode, "path")) {
        const char *b = strrchr(argv[2], '/'); b = b ? b + 1 : argv[2];
        char base[64]; snprintf(base, sizeof base, "%s", b); char *d = strrchr(base, '.'); if (d) *d = 0;
        snprintf(csvName, sizeof csvName, "%s_path_%s.csv", ts, base);
    } else snprintf(csvName, sizeof csvName, "%s_%s.csv", ts, mode);
    snprintf(header, sizeof header,
             "mode=%s args=%s %s %s %s | X: P=%g I=%g D=%g FF=%g TAU=%g DZ=%g/%g VP=%g VI=%g | Y: P=%g I=%g D=%g FF=%g TAU=%g DZ=%g/%g VP=%g VI=%g | KC=%g UCMAX=%g VLIM=%g/%g VFILT=%g SETTLE=%g USE_FF=%d | CTRL=%d DOB=%d(TQ %g) ADAPT=%d MPC N=%d WP=%g WV=%g WU=%g ILC=%s",
             mode, argc > 2 ? argv[2] : "", argc > 3 ? argv[3] : "", argc > 4 ? argv[4] : "", argc > 5 ? argv[5] : "",
             G[0].kp, G[0].ki, G[0].kd, G[0].kff, G[0].tau, G[0].dzp, G[0].dzm, G[0].kvp, G[0].kvi,
             G[1].kp, G[1].ki, G[1].kd, G[1].kff, G[1].tau, G[1].dzp, G[1].dzm, G[1].kvp, G[1].kvi,
             KC, UCMAX, VLIM[0], VLIM[1], VFILT, SETTLE, USE_FF,
             CTRL, USE_DOB, DOB_TQ, USE_ADAPT, M[0].N, MPC_WP, MPC_WV, MPC_WU, ilcFile ? ilcFile : "-");
    printf("%s\n", header);
    if (geteuid() != 0) printf("Warning: run with sudo, or encoder counts may be lost\n");

    signal(SIGINT, finish);
    wiringPiSetupGpio();
    for (int k = 0; k < 2; k++) {
        pinMode(ENC_A[k], INPUT); pinMode(ENC_B[k], INPUT);
        pullUpDnControl(ENC_A[k], PUD_OFF); pullUpDnControl(ENC_B[k], PUD_OFF);
        softPwmCreate(PWM_F[k], 0, 100); softPwmCreate(PWM_R[k], 0, 100);
    }
    if (USE_RESET) {                    /* Pico 가상 모터 초기화 (실습 11 InitFcn과 같은 동작) */
        pinMode(RESET_PIN, OUTPUT);
        digitalWrite(RESET_PIN, LOW); delay(300);
        digitalWrite(RESET_PIN, HIGH); delay(20); digitalWrite(RESET_PIN, LOW); delay(50);
    }
    for (int k = 0; k < 2; k++) encState[k] = (digitalRead(ENC_A[k]) << 1) | digitalRead(ENC_B[k]);
    wiringPiISR(ENC_A[0], INT_EDGE_BOTH, isrX); wiringPiISR(ENC_B[0], INT_EDGE_BOTH, isrX);
    wiringPiISR(ENC_A[1], INT_EDGE_BOTH, isrY); wiringPiISR(ENC_B[1], INT_EDGE_BOTH, isrY);
    delay(20);
    long c0[2] = {encRead(0), encRead(1)};      /* 시작 위치 = 0 */

    unsigned int start = micros(), next = start;
    double tPrev = 0;
    for (;;) {
        next += LOOPTIME * 1000;
        while ((int)(micros() - next) < 0) { }
        double t = (micros() - start) / 1e6;
        /* 실제 주기 dtRaw는 그대로 기록하고, 계산에는 0.5~3 T로 제한한 dtNow를 쓴다
         * (한 번 크게 늦은 루프가 속도·적분을 튀게 하지 않도록. CSV에서 dt ≠ dtc 이면 제한이 걸린 주기) */
        dtRaw = (nrow == 0) ? DT : t - tPrev;
        dtNow = dtRaw;
        if (dtNow < 0.5 * DT) dtNow = 0.5 * DT;
        if (dtNow > 3.0 * DT) dtNow = 3.0 * DT;
        tPrev = t;
        unsigned int tc0 = micros();

        /* 1. 측정 */
        for (int k = 0; k < 2; k++) {
            AxisState *s = &S[k];
            s->pos = (double)(encRead(k) - c0[k]) / ENC;
            double v = (s->pos - s->posPrev) / dtNow;
            if (fabs(v) > VEL_MAX) v = s->vhat;         /* 글리치 */
            s->vrawPrev = s->vraw; s->vraw = v;
            s->vhat += VFILT * (v - s->vhat);
            s->posPrev = s->pos;
            if (nrow > 1) observe(k);                   /* DOB, ADAPT */
        }

        /* 2. 목표 */
        Ref R; getRef(t, &R);
        double xr = R.x[0], yr = R.x[1], vxr = R.v[0], vyr = R.v[1], eps = 0, u[2] = {0, 0};

        /* 3. 제어 */
        if (!strcmp(mode, "vel")) {
            double on = (t >= 0.5) ? 1 : 0;              /* 0.5 s에 속도 스텝 */
            vxr = P1 * on; vyr = P2 * on;
            u[0] = velocityControl(0, vxr); u[1] = velocityControl(1, vyr);
        } else if (!strcmp(mode, "duty")) {
            u[AXSEL - 1] = (t >= 0.5) ? P1 : 0;           /* 0.5 s에 duty 스텝 */
        } else {                                          /* pos, sine, path */
            double cc[2] = {0, 0};
            if (!strcmp(mode, "path")) {
                const Seg *sg = &seg[R.seg < nseg ? R.seg : nseg - 1];
                eps = 1e9;                                /* 윤곽오차: 전체 경로까지 최단거리 */
                for (int i = 0; i < nseg; i++) { double d = segDist(&seg[i], S[0].pos, S[1].pos); if (d < eps) eps = d; }
                if (KC > 0 && R.seg < nseg && t - segT0[R.seg] < sg->T) {   /* CCC: 이동 중에만 */
                    double nx, ny, se = segSignedErr(sg, xr, yr, S[0].pos, S[1].pos, &nx, &ny);
                    double uc = UCMAX * tanh(KC * se / UCMAX);
                    cc[0] = uc * nx; cc[1] = uc * ny;
                }
            }
            for (int k = 0; k < 2; k++) {
                if (!strcmp(mode, "sine") && ((k == 0 && AXSEL == 2) || (k == 1 && AXSEL == 1))) continue;
                if (CTRL == 1) u[k] = mpcControl(k, t) + cc[k];
                else u[k] = positionControl(k, R.x[k], R.v[k], R.a[k], cc[k]);
                if (USE_DOB && CTRL != 1) u[k] -= S[k].dhat;   /* MPC는 예측 모델 안에서 d̂를 이미 보상 */
                if (ilcU[k] && nrow < ilcLen) u[k] += ilcU[k][nrow];
            }
        }

        /* 4. 출력 */
        for (int k = 0; k < 2; k++) {
            if (u[k] > PWM_MAX) u[k] = PWM_MAX;
            if (u[k] < -PWM_MAX) u[k] = -PWM_MAX;
            writePwm(k, u[k]); S[k].u = u[k];
            S[k].uprev = (double)(int)(fabs(u[k]) + 0.5) * (u[k] >= 0 ? 1 : -1);   /* 실제로 나간 duty */
        }

        unsigned int tc = micros() - tc0;
        if (tc > ctrlMaxUs) ctrlMaxUs = tc;
        if (tc > 5000) ctrlOver++;

        /* 5. 기록 */
        if (nrow < MAX_ROWS) {
            Row *r = &rows[nrow++];
            r->t = t; r->xr = xr; r->yr = yr; r->vxr = vxr; r->vyr = vyr;
            r->x = S[0].pos; r->y = S[1].pos; r->vx = S[0].vhat; r->vy = S[1].vhat;
            r->ux = u[0]; r->uy = u[1]; r->eps = eps; r->seg = R.seg; r->dt = dtRaw; r->dtc = dtNow;
            r->dhx = S[0].dhat; r->dhy = S[1].dhat; r->kmx = S[0].kmhat; r->kmy = S[1].kmhat;
            r->skmx = S[0].skm; r->skmy = S[1].skm;
            r->skx = (int)encSkip[0]; r->sky = (int)encSkip[1];   /* 누적 누락 감지 횟수: 늘어난 행의 vx, vy로 그때 속도·방향 확인 */
        }
        if (t >= T) finish(0);
    }
    return 0;
}
