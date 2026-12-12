/* ==========================================================================
   Campus Smart Route Planner  -  CSE 208 Algorithms Lab Individual Project
   Green University of Bangladesh (GUB)

   Language : C (C99)          GUI : raylib (only raylib, no raygui needed)

   Algorithms used
   ---------------
   1. Dijkstra with adjacency MATRIX      : O(V^2)
   2. Dijkstra with adjacency LIST + MIN-HEAP : O((V+E) log V)
   3. Bellman-Ford (used to CROSS-CHECK Dijkstra) : O(V*E)

   Smart features
   --------------
   * Multi-criteria cost  (distance + crowd + covered/uncovered road)
   * Rain Mode            (uncovered roads get a very high penalty)
   * Road closure         (right click on a road; "No route available" if cut off)
   * Matrix vs Heap timing (per query + benchmark at 50 / 200 / 1000 nodes)

   Files needed in the same folder : campus.txt   (and optional map.png)
   Run normally   : planner.exe          -> opens the GUI
   Run console test: planner.exe --test  -> prints results, no window
   ========================================================================== */

#include "raylib.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

#define MAXN 1000          /* maximum nodes (benchmark uses up to 1000)      */
#define MAXE 20000         /* maximum directed edges in adjacency list       */
#define INF  1e18

#define WIN_W 1180
#define WIN_H 700
#define MAP_W 880          /* left part = map, right part = control panel    */

#define C_PATH  (Color){0, 170, 70, 255}
#define C_COV   (Color){30, 100, 200, 255}
#define C_CLOSE (Color){220, 40, 40, 255}
#define C_PANEL (Color){238, 238, 244, 255}

/* ------------------------------------------------------------------ */
/*  Graph                                                              */
/* ------------------------------------------------------------------ */
typedef struct {
    int n;                              /* number of nodes                 */
    int maxW;                           /* biggest edge length (normalise) */
    int w[MAXN][MAXN];                  /* distance in metres, 0 = no road */
    unsigned char crowd[MAXN][MAXN];    /* 1 (empty) ... 5 (very crowded)  */
    unsigned char cov[MAXN][MAXN];      /* 1 = covered road, 0 = open sky  */
    unsigned char closed[MAXN][MAXN];   /* 1 = road closed                 */
    char  name[MAXN][24];
    float x[MAXN], y[MAXN];             /* screen position (GUI)           */
    int head[MAXN];                     /* adjacency list (for heap version) */
    int to[MAXE], next[MAXE], ecnt;
} Graph;

static Graph campus;    /* the real GUB campus graph          */
static Graph benchG;    /* random graph used for benchmarking */
static int   gMode = 1; /* 0 = Shortest, 1 = Smart, 2 = Rain  */

static void initGraph(Graph *g, int n)
{
    memset(g, 0, sizeof(Graph));
    g->n = n;
    for (int i = 0; i < n; i++) g->head[i] = -1;
}

static void addEdge(Graph *g, int u, int v, int w, int crowd, int cov)
{
    if (u == v || g->w[u][v] != 0) return;           /* no loop / duplicate */
    g->w[u][v] = g->w[v][u] = w;
    g->crowd[u][v] = g->crowd[v][u] = (unsigned char)crowd;
    g->cov[u][v]   = g->cov[v][u]   = (unsigned char)cov;

    g->to[g->ecnt] = v; g->next[g->ecnt] = g->head[u]; g->head[u] = g->ecnt++;
    g->to[g->ecnt] = u; g->next[g->ecnt] = g->head[v]; g->head[v] = g->ecnt++;
    if (w > g->maxW) g->maxW = w;
}

static int findNode(const char *nm)
{
    for (int i = 0; i < campus.n; i++)
        if (strcmp(campus.name[i], nm) == 0) return i;
    return -1;
}

/* campus.txt format:
      N
      name x y            (N lines)
      M
      nameA nameB distance crowd covered      (M lines)            */
static int loadCampus(const char *file)
{
    FILE *f = fopen(file, "r");
    if (!f) return 0;
    int n;
    if (fscanf(f, "%d", &n) != 1 || n < 2 || n > MAXN) { fclose(f); return 0; }
    initGraph(&campus, n);
    for (int i = 0; i < n; i++) {
        if (fscanf(f, "%23s %f %f", campus.name[i], &campus.x[i], &campus.y[i]) != 3) {
            fclose(f); return 0;
        }
    }
    int m;
    if (fscanf(f, "%d", &m) != 1) { fclose(f); return 0; }
    for (int k = 0; k < m; k++) {
        char a[32], b[32];
        int w, c, cv;
        if (fscanf(f, "%31s %31s %d %d %d", a, b, &w, &c, &cv) != 5) break;
        int u = findNode(a), v = findNode(b);
        if (u < 0 || v < 0) { printf("campus.txt: unknown node in line: %s %s\n", a, b); continue; }
        addEdge(&campus, u, v, w, c, cv);
    }
    fclose(f);
    return 1;
}

/* ------------------------------------------------------------------ */
/*  Cost of one road  (this is the "multi-criteria" part)              */
/*   mode 0 : Shortest  -> cost = distance in metres                   */
/*   mode 1 : Smart     -> 0.60*distance + 0.25*crowd + 0.15*uncovered */
/*   mode 2 : Rain      -> 0.25*distance + 0.15*crowd + 0.60*uncovered */
/*  every part is normalised to the range 0..1 first                   */
/* ------------------------------------------------------------------ */
static double edgeCost(const Graph *g, int u, int v, int mode)
{
    double d = g->w[u][v];
    if (mode == 0) return d;
    double nd = d / g->maxW;                       /* distance  0..1 */
    double nc = g->crowd[u][v] / 5.0;              /* crowd     0..1 */
    double nu = g->cov[u][v] ? 0.0 : 1.0;          /* uncovered 0 or 1 */
    if (mode == 1) return 0.60 * nd + 0.25 * nc + 0.15 * nu;
    return 0.25 * nd + 0.15 * nc + 0.60 * nu;
}

/* ------------------------------------------------------------------ */
/*  Algorithm 1 : Dijkstra with adjacency matrix  O(V^2)               */
/* ------------------------------------------------------------------ */
static void dijkstraMatrix(const Graph *g, int src, int mode, double *dist, int *par)
{
    static char done[MAXN];
    int n = g->n;
    for (int i = 0; i < n; i++) { dist[i] = INF; par[i] = -1; done[i] = 0; }
    dist[src] = 0;

    for (int it = 0; it < n; it++) {
        int u = -1;                                   /* nearest unvisited node */
        for (int i = 0; i < n; i++)
            if (!done[i] && dist[i] < INF && (u == -1 || dist[i] < dist[u])) u = i;
        if (u == -1) break;                           /* rest is unreachable    */
        done[u] = 1;

        for (int v = 0; v < n; v++) {                 /* relax all neighbours   */
            if (g->w[u][v] == 0 || g->closed[u][v] || done[v]) continue;
            double c = dist[u] + edgeCost(g, u, v, mode);
            if (c < dist[v]) { dist[v] = c; par[v] = u; }
        }
    }
}

/* ------------------------------------------------------------------ */
/*  Algorithm 2 : Dijkstra with adjacency list + MIN-HEAP              */
/*                O((V+E) log V)                                       */
/* ------------------------------------------------------------------ */
typedef struct { double key; int node; } HItem;
static HItem heap[MAXE + MAXN];
static int   hsz;

static void hpush(double key, int node)
{
    int i = hsz++;
    heap[i].key = key; heap[i].node = node;
    while (i > 0) {                                   /* bubble up   */
        int p = (i - 1) / 2;
        if (heap[p].key <= heap[i].key) break;
        HItem t = heap[p]; heap[p] = heap[i]; heap[i] = t;
        i = p;
    }
}

static HItem hpop(void)
{
    HItem top = heap[0];
    heap[0] = heap[--hsz];
    int i = 0;
    for (;;) {                                        /* bubble down */
        int l = 2 * i + 1, r = l + 1, s = i;
        if (l < hsz && heap[l].key < heap[s].key) s = l;
        if (r < hsz && heap[r].key < heap[s].key) s = r;
        if (s == i) break;
        HItem t = heap[s]; heap[s] = heap[i]; heap[i] = t;
        i = s;
    }
    return top;
}

static void dijkstraHeap(const Graph *g, int src, int mode, double *dist, int *par)
{
    int n = g->n;
    for (int i = 0; i < n; i++) { dist[i] = INF; par[i] = -1; }
    dist[src] = 0;
    hsz = 0;
    hpush(0, src);

    while (hsz > 0) {
        HItem it = hpop();
        int u = it.node;
        if (it.key > dist[u]) continue;               /* old (stale) entry */
        for (int e = g->head[u]; e != -1; e = g->next[e]) {
            int v = g->to[e];
            if (g->closed[u][v]) continue;
            double c = dist[u] + edgeCost(g, u, v, mode);
            if (c < dist[v]) { dist[v] = c; par[v] = u; hpush(c, v); }
        }
    }
}

/* ------------------------------------------------------------------ */
/*  Algorithm 3 : Bellman-Ford  (used only to double-check Dijkstra)   */
/* ------------------------------------------------------------------ */
static void bellmanFord(const Graph *g, int src, int mode, double *dist)
{
    int n = g->n;
    for (int i = 0; i < n; i++) dist[i] = INF;
    dist[src] = 0;
    for (int pass = 0; pass < n - 1; pass++) {
        int changed = 0;
        for (int u = 0; u < n; u++) {
            if (dist[u] >= INF) continue;
            for (int e = g->head[u]; e != -1; e = g->next[e]) {
                int v = g->to[e];
                if (g->closed[u][v]) continue;
                double c = dist[u] + edgeCost(g, u, v, mode);
                if (c < dist[v] - 1e-12) { dist[v] = c; changed = 1; }
            }
        }
        if (!changed) break;                          /* nothing changed -> done */
    }
}

/* ------------------------------------------------------------------ */
/*  Route = one query (source -> destination) and its result           */
/* ------------------------------------------------------------------ */
typedef struct {
    int src, dst, found, plen;
    int path[MAXN];
    double cost, distM, avgCrowd, usMatrix, usHeap;
    int covPct;
} Route;

static int buildPath(const int *par, int src, int dst, int *path)
{
    int tmp[MAXN], k = 0, cur = dst;
    while (cur != -1 && k < MAXN) {
        tmp[k++] = cur;
        if (cur == src) break;
        cur = par[cur];
    }
    if (k == 0 || tmp[k - 1] != src) return 0;        /* not reachable */
    for (int i = 0; i < k; i++) path[i] = tmp[k - 1 - i];
    return k;
}

static void initRoute(Route *r, int s, int d)
{
    memset(r, 0, sizeof(Route));
    r->src = s; r->dst = d;
}

static void computeRoute(Route *r)
{
    static double d1[MAXN], d2[MAXN];
    static int p1[MAXN], p2[MAXN];
    const int reps = 10000;                           /* repeat to measure tiny times */

    r->found = 0; r->plen = 0;
    if (r->src < 0 || r->dst < 0) return;

    clock_t t0 = clock();
    for (int k = 0; k < reps; k++) dijkstraMatrix(&campus, r->src, gMode, d1, p1);
    clock_t t1 = clock();
    for (int k = 0; k < reps; k++) dijkstraHeap(&campus, r->src, gMode, d2, p2);
    clock_t t2 = clock();
    r->usMatrix = (double)(t1 - t0) / CLOCKS_PER_SEC * 1e6 / reps;
    r->usHeap   = (double)(t2 - t1) / CLOCKS_PER_SEC * 1e6 / reps;

    if (d2[r->dst] >= 1e17) return;                   /* "No route available" */
    r->plen = buildPath(p2, r->src, r->dst, r->path);
    if (r->plen == 0) return;
    r->found = 1;
    r->cost = d2[r->dst];

    double covM = 0, crowdSum = 0;
    r->distM = 0;
    for (int i = 0; i + 1 < r->plen; i++) {
        int a = r->path[i], b = r->path[i + 1];
        r->distM += campus.w[a][b];
        if (campus.cov[a][b]) covM += campus.w[a][b];
        crowdSum += campus.crowd[a][b];
    }
    r->covPct   = r->distM > 0 ? (int)(covM * 100.0 / r->distM + 0.5) : 0;
    r->avgCrowd = r->plen > 1 ? crowdSum / (r->plen - 1) : 0;
}

static const char *disp(int i)                        /* name with spaces */
{
    static char buf[4][32];
    static int k = 0;
    k = (k + 1) & 3;
    strncpy(buf[k], campus.name[i], 31);
    buf[k][31] = 0;
    for (char *p = buf[k]; *p; p++) if (*p == '_') *p = ' ';
    return buf[k];
}

/* ------------------------------------------------------------------ */
/*  Benchmark : matrix vs heap on random graphs of 50 / 200 / 1000     */
/* ------------------------------------------------------------------ */
typedef struct { int n; double usMatrix, usHeap; int match; } BenchRow;
static BenchRow benchRows[3];
static int benchDone = 0;

static void runBenchmark(void)
{
    static double d1[MAXN], d2[MAXN];
    static int p1[MAXN], p2[MAXN];
    int sizes[3] = {50, 200, 1000};
    int reps[3]  = {1000, 200, 50};

    srand(12345);                                     /* same graphs every time */
    FILE *f = fopen("results.txt", "w");
    if (f) fprintf(f, "Nodes, Matrix Dijkstra (us/run), Heap Dijkstra (us/run), Results equal\n");

    for (int k = 0; k < 3; k++) {
        int n = sizes[k];
        initGraph(&benchG, n);
        for (int i = 0; i < n; i++)                   /* ring -> graph is connected */
            addEdge(&benchG, i, (i + 1) % n, rand() % 100 + 1, rand() % 5 + 1, rand() % 2);
        for (int j = 0; j < 3 * n; j++)               /* random extra roads */
            addEdge(&benchG, rand() % n, rand() % n, rand() % 100 + 1, rand() % 5 + 1, rand() % 2);

        clock_t t0 = clock();
        for (int r = 0; r < reps[k]; r++) dijkstraMatrix(&benchG, 0, 1, d1, p1);
        clock_t t1 = clock();
        for (int r = 0; r < reps[k]; r++) dijkstraHeap(&benchG, 0, 1, d2, p2);
        clock_t t2 = clock();

        benchRows[k].n = n;
        benchRows[k].usMatrix = (double)(t1 - t0) / CLOCKS_PER_SEC * 1e6 / reps[k];
        benchRows[k].usHeap   = (double)(t2 - t1) / CLOCKS_PER_SEC * 1e6 / reps[k];
        benchRows[k].match = 1;
        for (int i = 0; i < n; i++)
            if (fabs(d1[i] - d2[i]) > 1e-6) benchRows[k].match = 0;

        printf("n=%4d  matrix=%10.1f us   heap=%10.1f us   same result: %s\n",
               n, benchRows[k].usMatrix, benchRows[k].usHeap, benchRows[k].match ? "YES" : "NO");
        if (f) fprintf(f, "%d, %.1f, %.1f, %s\n", n, benchRows[k].usMatrix,
                       benchRows[k].usHeap, benchRows[k].match ? "YES" : "NO");
    }
    if (f) fclose(f);
    benchDone = 1;
}

/* ------------------------------------------------------------------ */
/*  Console test  (planner.exe --test)                                 */
/* ------------------------------------------------------------------ */
static void printRoute(const Route *r)
{
    if (!r->found) { printf("   No route available\n"); return; }
    printf("   ");
    for (int i = 0; i < r->plen; i++)
        printf("%s%s", campus.name[r->path[i]], i + 1 < r->plen ? " -> " : "\n");
    printf("   distance=%.0f m, covered=%d%%, avg crowd=%.1f, cost=%.3f, matrix=%.2f us, heap=%.2f us\n",
           r->distM, r->covPct, r->avgCrowd, r->cost, r->usMatrix, r->usHeap);
}

static void runConsoleTest(int argc, char **argv)
{
    static double dm[MAXN], db[MAXN];
    static int pm[MAXN];
    const char *modeName[3] = {"Shortest", "Smart", "Rain"};
    int s = findNode(argc > 2 ? argv[2] : "Bus_Stand");
    int d = findNode(argc > 3 ? argv[3] : "Cafeteria");
    if (s < 0) s = 0;
    if (d < 0) d = campus.n - 1;
    Route r;

    printf("=== 1. Routes from %s to %s ===\n", campus.name[s], campus.name[d]);
    for (int m = 0; m < 3; m++) {
        gMode = m;
        initRoute(&r, s, d);
        computeRoute(&r);
        printf("[%s]\n", modeName[m]);
        printRoute(&r);
    }

    printf("\n=== 2. Road closure: close every road of %s ===\n", campus.name[s]);
    gMode = 1;
    for (int v = 0; v < campus.n; v++) campus.closed[s][v] = campus.closed[v][s] = 1;
    initRoute(&r, s, d);
    computeRoute(&r);
    printRoute(&r);
    memset(campus.closed, 0, sizeof(campus.closed));  /* open all roads again */

    printf("\n=== 3. Bellman-Ford cross-check (all nodes, all modes) ===\n");
    int ok = 1;
    for (int m = 0; m < 3; m++) {
        dijkstraMatrix(&campus, s, m, dm, pm);
        bellmanFord(&campus, s, m, db);
        for (int i = 0; i < campus.n; i++)
            if (fabs(dm[i] - db[i]) > 1e-6) ok = 0;
    }
    printf("   Dijkstra == Bellman-Ford : %s\n", ok ? "OK" : "MISMATCH");

    printf("\n=== 4. Benchmark (matrix vs heap) ===\n");
    runBenchmark();
    printf("\n(results.txt saved)\n");
}

/* ------------------------------------------------------------------ */
/*  GUI helpers  (fonts, cards, buttons, background)                   */
/* ------------------------------------------------------------------ */
#define C_TEXT  (Color){30, 40, 60, 255}
#define C_MUTED (Color){110, 118, 135, 255}

static Font fontReg, fontBold;

static Font loadUiFont(const char *const *paths, int np, int px)
{
    for (int i = 0; i < np; i++) {
        if (!FileExists(paths[i])) continue;
        Font f = LoadFontEx(paths[i], px, NULL, 0);
        if (f.texture.id > 0) {
            SetTextureFilter(f.texture, TEXTURE_FILTER_BILINEAR);   /* smooth text */
            return f;
        }
    }
    return GetFontDefault();
}

static void txt(const char *s, float x, float y, float size, Color c, int bold)
{
    DrawTextEx(bold ? fontBold : fontReg, s, (Vector2){x, y}, size, 0.5f, c);
}

static float txtW(const char *s, float size, int bold)
{
    return MeasureTextEx(bold ? fontBold : fontReg, s, size, 0.5f).x;
}

static void card(float x, float y, float w, float h)
{
    DrawRectangleRounded((Rectangle){x + 2, y + 3, w, h}, 0.08f, 8, (Color){0, 0, 0, 28});
    DrawRectangleRounded((Rectangle){x, y, w, h}, 0.08f, 8, WHITE);
}

static void pillLabel(const char *s, float cx, float y, float size, Color bg, Color fg, int bold)
{
    float tw = txtW(s, size, bold);
    DrawRectangleRounded((Rectangle){cx - tw / 2 - 6, y, tw + 12, size + 6}, 0.5f, 8, bg);
    txt(s, cx - tw / 2, y + 2, size, fg, bold);
}

static void statRow(float x, float y, float w, const char *label, const char *val)
{
    txt(label, x, y + 1, 15, C_MUTED, 0);
    txt(val, x + w - txtW(val, 16, 1), y, 16, C_TEXT, 1);
}

static int button(Rectangle r, const char *label, int active)
{
    Vector2 m = GetMousePosition();
    int hover = CheckCollisionPointRec(m, r);
    DrawRectangleRounded((Rectangle){r.x - 1, r.y - 1, r.width + 2, r.height + 2}, 0.3f, 8,
                         active ? (Color){30, 110, 50, 255} : (Color){170, 178, 195, 255});
    DrawRectangleRounded(r, 0.3f, 8,
                         active ? (Color){46, 150, 70, 255} : (hover ? (Color){226, 236, 252, 255} : WHITE));
    float tw = txtW(label, 16, 1);
    txt(label, r.x + (r.width - tw) / 2, r.y + (r.height - 16) / 2 - 2, 16,
        active ? WHITE : C_TEXT, 1);
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

static float segDist(float px, float py, float ax, float ay, float bx, float by)
{
    float dx = bx - ax, dy = by - ay;
    float l2 = dx * dx + dy * dy;
    float t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    float cx = ax + t * dx, cy = ay + t * dy;
    return sqrtf((px - cx) * (px - cx) + (py - cy) * (py - cy));
}

/* nodes named Jn... are road junctions: small dots, no label, not clickable */
static int isJunction(int i)
{
    return strncmp(campus.name[i], "Jn", 2) == 0;
}

static int pickNode(float mx, float my)
{
    for (int i = 0; i < campus.n; i++) {
        if (isJunction(i)) continue;
        float dx = mx - campus.x[i], dy = my - campus.y[i];
        if (dx * dx + dy * dy <= 18.0f * 18.0f) return i;
    }
    return -1;
}

static int pickEdge(float mx, float my, int *pu, int *pv)
{
    for (int u = 0; u < campus.n; u++)
        for (int v = u + 1; v < campus.n; v++)
            if (campus.w[u][v] &&
                segDist(mx, my, campus.x[u], campus.y[u], campus.x[v], campus.y[v]) <= 8.0f) {
                *pu = u; *pv = v;
                return 1;
            }
    return 0;
}

static int countClosed(void)
{
    int c = 0;
    for (int u = 0; u < campus.n; u++)
        for (int v = u + 1; v < campus.n; v++)
            if (campus.w[u][v] && campus.closed[u][v]) c++;
    return c;
}

/* decorative trees / bushes on the lawn (fixed positions, away from roads) */
typedef struct { float x, y, r; } Tree;
static Tree trees[60];
static int ntrees = 0;

static void makeTrees(void)
{
    unsigned s = 2024u;
    ntrees = 0;
    for (int k = 0; k < 600 && ntrees < 50; k++) {
        s = s * 1103515245u + 12345u;  float x = (float)((s >> 8) % MAP_W);
        s = s * 1103515245u + 12345u;  float y = (float)((s >> 8) % (WIN_H - 40));
        float r = 9.0f + (float)((s >> 4) % 10);
        int ok = 1;
        for (int i = 0; i < campus.n && ok; i++) {
            float dx = x - campus.x[i], dy = y - campus.y[i];
            if (dx * dx + dy * dy < 80.0f * 80.0f) ok = 0;
        }
        for (int u = 0; u < campus.n && ok; u++)
            for (int v = u + 1; v < campus.n && ok; v++)
                if (campus.w[u][v] &&
                    segDist(x, y, campus.x[u], campus.y[u], campus.x[v], campus.y[v]) < r + 16) ok = 0;
        if (ok) { trees[ntrees].x = x; trees[ntrees].y = y; trees[ntrees].r = r; ntrees++; }
    }
}

static int roadThin = 0;                          /* thinner roads when a picture is the background */

static void road(Vector2 a, Vector2 b, Color outline, Color fill)
{
    DrawLineEx(a, b, roadThin ? 10 : 15, outline);
    DrawLineEx(a, b, roadThin ? 6 : 10, fill);
}

/* ------------------------------------------------------------------ */
/*  main                                                               */
/* ------------------------------------------------------------------ */
int main(int argc, char **argv)
{
    if (!loadCampus("campus.txt")) {
        printf("ERROR: campus.txt not found or wrong format (run from the project folder)\n");
        return 1;
    }
    if (argc > 1 && strcmp(argv[1], "--test") == 0) {
        runConsoleTest(argc, argv);
        return 0;
    }

    SetConfigFlags(FLAG_MSAA_4X_HINT);               /* smooth (anti-aliased) lines */
    InitWindow(WIN_W, WIN_H, "Campus Smart Route Planner - GUB");
    SetTargetFPS(60);

    const char *regPaths[3]  = {"C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/arial.ttf",
                                "C:/Windows/Fonts/tahoma.ttf"};
    const char *boldPaths[3] = {"C:/Windows/Fonts/segoeuib.ttf", "C:/Windows/Fonts/arialbd.ttf",
                                "C:/Windows/Fonts/tahomabd.ttf"};
    fontReg  = loadUiFont(regPaths, 3, 36);
    fontBold = loadUiFont(boldPaths, 3, 36);
    makeTrees();

    Texture2D mapTex = {0};
    int hasMap = 0;
    if (FileExists("map.png")) {
        mapTex = LoadTexture("map.png");
        hasMap = mapTex.id > 0;
        if (hasMap) { SetTextureFilter(mapTex, TEXTURE_FILTER_BILINEAR); roadThin = 1; }
    }

    Route route;
    initRoute(&route, -1, -1);

    while (!WindowShouldClose()) {
        Vector2 m = GetMousePosition();

        /* ---------- keyboard ---------- */
        if (IsKeyPressed(KEY_ONE))   { gMode = 0; computeRoute(&route); }
        if (IsKeyPressed(KEY_TWO))   { gMode = 1; computeRoute(&route); }
        if (IsKeyPressed(KEY_THREE)) { gMode = 2; computeRoute(&route); }
        if (IsKeyPressed(KEY_R)) { memset(campus.closed, 0, sizeof(campus.closed)); computeRoute(&route); }
        if (IsKeyPressed(KEY_C)) initRoute(&route, -1, -1);
        if (IsKeyPressed(KEY_T)) runBenchmark();

        /* ---------- mouse on the map ---------- */
        if (m.x < MAP_W) {
            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                int nd = pickNode(m.x, m.y);
                if (nd >= 0) {
                    if (route.src < 0 || route.dst >= 0) {      /* start a new query */
                        initRoute(&route, nd, -1);
                    } else if (nd != route.src) {               /* second click = destination */
                        route.dst = nd;
                        computeRoute(&route);
                    }
                }
            }
            if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {     /* close / open a road */
                int u, v;
                if (pickEdge(m.x, m.y, &u, &v)) {
                    campus.closed[u][v] = campus.closed[v][u] = !campus.closed[u][v];
                    computeRoute(&route);
                }
            }
        }

        /* ================== DRAW ================== */
        BeginDrawing();
        ClearBackground(RAYWHITE);

        /* ----- campus lawn background ----- */
        DrawRectangleGradientV(0, 0, MAP_W, WIN_H, (Color){226, 240, 214, 255}, (Color){196, 224, 186, 255});
        if (hasMap) {                                   /* picture fitted without stretching */
            float sc = (float)MAP_W / mapTex.width;
            if (mapTex.height * sc > WIN_H) sc = (float)WIN_H / mapTex.height;
            float dw = mapTex.width * sc, dh = mapTex.height * sc;
            DrawTexturePro(mapTex,
                           (Rectangle){0, 0, (float)mapTex.width, (float)mapTex.height},
                           (Rectangle){(MAP_W - dw) / 2, (WIN_H - dh) / 2, dw, dh},
                           (Vector2){0, 0}, 0, WHITE);
        }
        else
            for (int i = 0; i < ntrees; i++) {
                DrawCircle((int)trees[i].x + 2, (int)trees[i].y + 3, trees[i].r, (Color){60, 100, 60, 50});
                DrawCircle((int)trees[i].x, (int)trees[i].y, trees[i].r, (Color){118, 174, 108, 255});
                DrawCircle((int)(trees[i].x - trees[i].r * 0.25f), (int)(trees[i].y - trees[i].r * 0.25f),
                           trees[i].r * 0.55f, (Color){150, 200, 135, 255});
            }

        /* ----- roads ----- */
        for (int u = 0; u < campus.n; u++)
            for (int v = u + 1; v < campus.n; v++) {
                if (!campus.w[u][v]) continue;
                Vector2 a = {campus.x[u], campus.y[u]}, b = {campus.x[v], campus.y[v]};
                if (campus.closed[u][v])
                    road(a, b, (Color){150, 60, 60, 255}, (Color){238, 170, 170, 255});
                else if (campus.cov[u][v])
                    road(a, b, (Color){60, 95, 160, 255}, (Color){178, 208, 250, 255});
                else
                    road(a, b, (Color){110, 112, 122, 255}, (Color){248, 248, 248, 255});
            }

        /* ----- chosen route (green) ----- */
        if (route.found)
            for (int i = 0; i + 1 < route.plen; i++) {
                int a = route.path[i], b = route.path[i + 1];
                road((Vector2){campus.x[a], campus.y[a]}, (Vector2){campus.x[b], campus.y[b]},
                     (Color){20, 120, 60, 255}, (Color){60, 200, 100, 255});
            }

        /* ----- distance labels + closed-road badge ----- */
        for (int u = 0; u < campus.n; u++)
            for (int v = u + 1; v < campus.n; v++) {
                if (!campus.w[u][v]) continue;
                Vector2 a = {campus.x[u], campus.y[u]}, b = {campus.x[v], campus.y[v]};
                Vector2 mid = {(a.x + b.x) / 2, (a.y + b.y) / 2};
                if (hypotf(b.x - a.x, b.y - a.y) >= 55)
                    pillLabel(TextFormat("%d m", campus.w[u][v]), mid.x, mid.y - 10, 12,
                              (Color){255, 255, 255, 225}, (Color){55, 60, 75, 255}, 0);
                if (campus.closed[u][v]) {
                    Vector2 p = {a.x + (b.x - a.x) * 0.28f, a.y + (b.y - a.y) * 0.28f};
                    DrawCircle((int)p.x, (int)p.y, 11, C_CLOSE);
                    txt("X", p.x - txtW("X", 15, 1) / 2, p.y - 10, 15, WHITE, 1);
                }
            }

        /* ----- buildings ----- */
        for (int i = 0; i < campus.n; i++) {
            if (isJunction(i)) {
                DrawCircle((int)campus.x[i], (int)campus.y[i], 7, WHITE);
                DrawCircle((int)campus.x[i], (int)campus.y[i], 5, (Color){90, 100, 120, 255});
                continue;
            }
            Color col = (Color){60, 140, 225, 255};
            if (i == route.src) col = (Color){30, 160, 70, 255};
            if (i == route.dst) col = (Color){235, 95, 20, 255};
            DrawCircle((int)campus.x[i] + 2, (int)campus.y[i] + 3, 17, (Color){0, 0, 0, 55});
            DrawCircle((int)campus.x[i], (int)campus.y[i], 17, WHITE);
            DrawCircle((int)campus.x[i], (int)campus.y[i], 13, col);
            if (i == route.src) txt("S", campus.x[i] - txtW("S", 15, 1) / 2, campus.y[i] - 10, 15, WHITE, 1);
            if (i == route.dst) txt("D", campus.x[i] - txtW("D", 15, 1) / 2, campus.y[i] - 10, 15, WHITE, 1);
            pillLabel(disp(i), campus.x[i], campus.y[i] + 19, 15,
                      (Color){255, 255, 255, 235}, C_TEXT, 1);
        }

        /* ----- legend + mouse position ----- */
        DrawRectangleRounded((Rectangle){10, WIN_H - 40, 500, 30}, 0.5f, 8, (Color){255, 255, 255, 225});
        {
            const char *ln[4] = {"Open road", "Covered road", "Closed road", "Chosen route"};
            Color lo[4] = {{110, 112, 122, 255}, {60, 95, 160, 255}, {150, 60, 60, 255}, {20, 120, 60, 255}};
            Color lf[4] = {{248, 248, 248, 255}, {178, 208, 250, 255}, {238, 170, 170, 255}, {60, 200, 100, 255}};
            float lx = 22;
            for (int i = 0; i < 4; i++) {
                DrawRectangleRounded((Rectangle){lx - 1, WIN_H - 31, 28, 12}, 0.5f, 6, lo[i]);
                DrawRectangleRounded((Rectangle){lx + 1, WIN_H - 29, 24, 8}, 0.5f, 6, lf[i]);
                txt(ln[i], lx + 34, WIN_H - 36, 14, C_TEXT, 0);
                lx += 34 + txtW(ln[i], 14, 0) + 18;
            }
        }
        txt(TextFormat("mouse  x:%d  y:%d", (int)m.x, (int)m.y), 12, 8, 13, C_MUTED, 0);

        /* ================== RIGHT PANEL ================== */
        DrawRectangle(MAP_W, 0, WIN_W - MAP_W, WIN_H, (Color){238, 242, 248, 255});
        DrawRectangle(MAP_W, 0, WIN_W - MAP_W, 66, (Color){27, 58, 110, 255});
        int px = MAP_W + 15;
        txt("Smart Route Planner", (float)px, 8, 25, WHITE, 1);
        txt("GUB Campus   |   CSE 208 Project", (float)px, 40, 14, (Color){190, 205, 235, 255}, 0);

        txt("Mode  (keys 1 / 2 / 3)", (float)px, 76, 14, C_MUTED, 0);
        if (button((Rectangle){(float)px,       96, 88, 34}, "Shortest", gMode == 0)) { gMode = 0; computeRoute(&route); }
        if (button((Rectangle){(float)px + 91,  96, 88, 34}, "Smart",    gMode == 1)) { gMode = 1; computeRoute(&route); }
        if (button((Rectangle){(float)px + 182, 96, 88, 34}, "Rain",     gMode == 2)) { gMode = 2; computeRoute(&route); }

        /* ----- From / To card ----- */
        card((float)px, 142, 270, 74);
        DrawCircle(px + 16, 142 + 24, 7, (Color){30, 160, 70, 255});
        DrawCircle(px + 16, 142 + 52, 7, (Color){235, 95, 20, 255});
        txt("From", (float)px + 30, 142 + 15, 13, C_MUTED, 0);
        txt("To",   (float)px + 30, 142 + 43, 13, C_MUTED, 0);
        if (route.src >= 0) txt(disp(route.src), (float)px + 78, 142 + 10, 18, C_TEXT, 1);
        else                txt("click a building", (float)px + 78, 142 + 12, 15, C_MUTED, 0);
        if (route.dst >= 0) txt(disp(route.dst), (float)px + 78, 142 + 38, 18, C_TEXT, 1);
        else                txt("click another one", (float)px + 78, 142 + 40, 15, C_MUTED, 0);

        /* ----- result card ----- */
        if (route.found) {
            char pb[512];
            pb[0] = 0;
            int ll = 0;
            for (int i = 0; i < route.plen; i++) {
                if (isJunction(route.path[i])) continue;
                const char *nm = disp(route.path[i]);
                int L = (int)strlen(nm) + 3;
                if (strlen(pb) + (size_t)L + 2 >= sizeof(pb)) break;
                if (ll + L > 28 && ll > 0) { strcat(pb, "\n"); ll = 0; }
                strcat(pb, nm);
                if (i + 1 < route.plen) strcat(pb, " > ");
                ll += L;
            }
            int lines = 1;
            for (char *p = pb; *p; p++) if (*p == '\n') lines++;

            float ch = 10 + 20 + lines * 21 + 6 + 5 * 26 + 6 + 34 + 10;
            card((float)px, 228, 270, ch);
            float cy = 228 + 10;
            txt("Route", (float)px + 12, cy, 15, C_MUTED, 1);               cy += 20;
            txt(pb, (float)px + 12, cy, 15, (Color){20, 120, 60, 255}, 1);   cy += lines * 21 + 6;
            statRow((float)px + 12, cy, 246, "Distance",  TextFormat("%.0f m", route.distM));            cy += 26;
            statRow((float)px + 12, cy, 246, "Roads",     TextFormat("%d", route.plen - 1));             cy += 26;
            statRow((float)px + 12, cy, 246, "Covered",   TextFormat("%d %%", route.covPct));            cy += 26;
            statRow((float)px + 12, cy, 246, "Avg crowd", TextFormat("%.1f / 5", route.avgCrowd));       cy += 26;
            statRow((float)px + 12, cy, 246, "Cost",      TextFormat("%.3f", route.cost));               cy += 32;
            txt(TextFormat("Matrix Dijkstra : %.2f us", route.usMatrix), (float)px + 12, cy, 13, C_MUTED, 0); cy += 17;
            txt(TextFormat("Heap Dijkstra   : %.2f us", route.usHeap),   (float)px + 12, cy, 13, C_MUTED, 0);
        } else if (route.src >= 0 && route.dst >= 0) {
            card((float)px, 228, 270, 92);
            txt("No route available!", (float)px + 14, 228 + 12, 22, C_CLOSE, 1);
            txt("Closed roads cut off the", (float)px + 14, 228 + 44, 15, C_MUTED, 0);
            txt("destination. Reopen a road.", (float)px + 14, 228 + 62, 15, C_MUTED, 0);
        } else {
            card((float)px, 228, 270, 214);
            float cy = 228 + 10;
            txt("How to use", (float)px + 14, cy, 17, C_TEXT, 1);                         cy += 28;
            txt("1. Click a building  = From", (float)px + 14, cy, 15, C_TEXT, 0);       cy += 22;
            txt("2. Click another one = To", (float)px + 14, cy, 15, C_TEXT, 0);         cy += 22;
            txt("3. Right-click a road: close / open", (float)px + 14, cy, 15, C_TEXT, 0); cy += 32;
            txt("Shortest : only distance", (float)px + 14, cy, 15, C_MUTED, 0);        cy += 22;
            txt("Smart : distance + crowd + roof", (float)px + 14, cy, 15, C_MUTED, 0); cy += 22;
            txt("Rain : avoids roads without roof", (float)px + 14, cy, 15, C_MUTED, 0);
        }

        /* ----- buttons ----- */
        if (button((Rectangle){(float)px,       560, 88, 32}, "Benchmark", 0)) runBenchmark();
        if (button((Rectangle){(float)px + 91,  560, 88, 32}, "Reopen all", 0)) {
            memset(campus.closed, 0, sizeof(campus.closed));
            computeRoute(&route);
        }
        if (button((Rectangle){(float)px + 182, 560, 88, 32}, "Clear", 0)) initRoute(&route, -1, -1);

        /* ----- benchmark card ----- */
        card((float)px, 598, 270, 72);
        txt("Benchmark  (microseconds per run)", (float)px + 12, 598 + 5, 13, C_MUTED, 1);
        if (benchDone) {
            for (int k = 0; k < 3; k++) {
                double sp = benchRows[k].usHeap > 0 ? benchRows[k].usMatrix / benchRows[k].usHeap : 0;
                txt(TextFormat("n=%-4d  M %.1f  |  H %.1f  |  %.1fx", benchRows[k].n,
                               benchRows[k].usMatrix, benchRows[k].usHeap, sp),
                    (float)px + 12, 598 + 24 + k * 16, 13, C_TEXT, 0);
            }
        } else {
            txt("press the Benchmark button (or T)", (float)px + 12, 598 + 30, 13, C_MUTED, 0);
        }

        txt(TextFormat("Closed roads: %d     Keys: T  R  C", countClosed()), (float)px, 678, 13, C_MUTED, 0);

        EndDrawing();
    }

    if (hasMap) UnloadTexture(mapTex);
    UnloadFont(fontReg);
    UnloadFont(fontBold);
    CloseWindow();
    return 0;
}