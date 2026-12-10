#define main xy_main
#include "../xy/XY_CONTROL.c"
#undef main
/* 경로를 촘촘히 점으로 찍어 구한 최단거리(정답)와 segDist를 비교 */
static double brute(const Seg *s, double px, double py) {
    double best = 1e9;
    for (int i = 0; i <= 200000; i++) {
        double u = i / 200000.0, x, y;
        if (s->type == SEG_LINE) { x = s->x0 + u * (s->x1 - s->x0); y = s->y0 + u * (s->y1 - s->y0); }
        else { double th = s->th0 + u * s->sweep; x = s->cx + s->R * cos(th); y = s->cy + s->R * sin(th); }
        double d = hypot(px - x, py - y); if (d < best) best = d;
    }
    return best;
}
static Seg mkArc(double x0, double y0, double cx, double cy, double deg) {
    Seg s; memset(&s, 0, sizeof s); s.type = SEG_ARC; s.x0 = x0; s.y0 = y0; s.cx = cx; s.cy = cy;
    s.sweep = deg * M_PI / 180; s.R = hypot(x0 - cx, y0 - cy); s.th0 = atan2(y0 - cy, x0 - cx);
    s.x1 = cx + s.R * cos(s.th0 + s.sweep); s.y1 = cy + s.R * sin(s.th0 + s.sweep); return s;
}
static Seg mkLine(double x0, double y0, double x1, double y1) {
    Seg s; memset(&s, 0, sizeof s); s.type = SEG_LINE; s.x0 = x0; s.y0 = y0; s.x1 = x1; s.y1 = y1; return s;
}
int main(void) {
    Seg cases[] = { mkArc(0,0,10,0,-360), mkArc(0,0,10,0,360), mkArc(0,0,10,0,90), mkArc(0,0,10,0,-90),
                    mkArc(0,0,10,0,180), mkArc(0,0,10,0,-270), mkArc(20,0,10,0,45), mkArc(5,5,0,0,-135),
                    mkArc(-10,0,0,0,350), mkLine(0,0,50,50), mkLine(50,50,0,25), mkLine(3,3,3,3) };
    int n = sizeof cases / sizeof cases[0], fails = 0, tests = 0;
    srand(1);
    for (int c = 0; c < n; c++)
        for (int k = 0; k < 3000; k++) {
            double px = -25 + 80.0 * rand() / RAND_MAX, py = -30 + 90.0 * rand() / RAND_MAX;
            if (k < 8) { double ang[8] = {0, 1e-9, -1e-9, M_PI, -M_PI, M_PI/2, 2*M_PI-1e-9, 3}; /* 경계 각 */
                Seg *s = &cases[c]; double r = s->R ? s->R * 1.1 : 1;
                px = (s->type == SEG_ARC ? s->cx : 0) + r * cos(s->th0 + ang[k]);
                py = (s->type == SEG_ARC ? s->cy : 0) + r * sin(s->th0 + ang[k]); }
            double a = segDist(&cases[c], px, py), b = brute(&cases[c], px, py);
            tests++;
            if (fabs(a - b) > 1e-3) { if (fails < 10) printf("case %d P(%.3f,%.3f): segDist %.5f brute %.5f\n", c, px, py, a, b); fails++; }
        }
    printf("%d tests, %d fails\n", tests, fails);
    return fails != 0;
}
