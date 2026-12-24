/* A* — nav.py'deki Python sürümünün birebir C karşılığı (aynı maliyet, aynı komşuluk).
 * İlk planlamada otomatik derlenir: gcc -O2 -shared -fPIC astar.c -o libagv_astar.so
 * Derlenemezse nav.py Python sürümünü kullanır.
 *
 * int agv_astar(int n, const uint8_t *hard, const float *cost,
 *               int start, int goal, int *out_path, int max_out)
 *   dönüş: yol uzunluğu (hücre sayısı, başlangıç dahil) · 0 = yol yok · -1 = bellek/yer yetmedi
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct { double f; int i; } Node;

static int heap_push(Node **h, int *len, int *cap, double f, int i) {
    if (*len == *cap) {
        int nc = *cap ? *cap * 2 : 4096;
        Node *nh = (Node *)realloc(*h, (size_t)nc * sizeof(Node));
        if (!nh) return -1;
        *h = nh; *cap = nc;
    }
    int k = (*len)++;
    while (k > 0) {
        int p = (k - 1) >> 1;
        if ((*h)[p].f <= f) break;
        (*h)[k] = (*h)[p];
        k = p;
    }
    (*h)[k].f = f; (*h)[k].i = i;
    return 0;
}

static Node heap_pop(Node *h, int *len) {
    Node top = h[0];
    Node last = h[--(*len)];
    int k = 0;
    for (;;) {
        int l = 2 * k + 1, r = l + 1, m = k;
        double fm = last.f;
        if (l < *len && h[l].f < fm) { m = l; fm = h[l].f; }
        if (r < *len && h[r].f < fm) { m = r; }
        if (m == k) break;
        h[k] = h[m];
        k = m;
    }
    if (*len) h[k] = last;
    return top;
}

int agv_astar(int n, const uint8_t *hard, const float *cost, int start, int goal, int *out_path, int max_out) {
    const double SQ2 = 1.4142135623730951, K = SQ2 - 2.0;
    int N = n * n;
    double *g = (double *)malloc((size_t)N * sizeof(double));
    int *parent = (int *)malloc((size_t)N * sizeof(int));
    uint8_t *closed = (uint8_t *)calloc((size_t)N, 1);
    Node *heap = NULL; int hlen = 0, hcap = 0;
    int result = 0;
    if (!g || !parent || !closed) { result = -1; goto done; }
    for (int k = 0; k < N; k++) { g[k] = INFINITY; parent[k] = -1; }
    int gr = goal / n, gc = goal % n;
#define H(idx) ({ int _r = (idx) / n, _c = (idx) % n; int _dr = abs(_r - gr), _dc = abs(_c - gc); \
                  (double)(_dr + _dc) + K * (double)(_dr < _dc ? _dr : _dc); })
    g[start] = 0.0;
    if (heap_push(&heap, &hlen, &hcap, H(start), start)) { result = -1; goto done; }
    const int orth[4] = {-n, n, -1, 1};
    const int diag[4][3] = {{-n - 1, -n, -1}, {-n + 1, -n, 1}, {n - 1, n, -1}, {n + 1, n, 1}};
    while (hlen) {
        Node nd = heap_pop(heap, &hlen);
        int i = nd.i;
        if (closed[i]) continue;
        closed[i] = 1;
        if (i == goal) break;
        double gi = g[i];
        int c = i % n;
        for (int k = 0; k < 4; k++) {
            int d = orth[k], j = i + d;
            if (j < 0 || j >= N || (d == -1 && c == 0) || (d == 1 && c == n - 1) || hard[j] || closed[j]) continue;
            double ng = gi + 1.0 + cost[j];
            if (ng < g[j]) {
                g[j] = ng; parent[j] = i;
                if (heap_push(&heap, &hlen, &hcap, ng + H(j), j)) { result = -1; goto done; }
            }
        }
        for (int k = 0; k < 4; k++) {
            int d = diag[k][0], dv = diag[k][1], dh = diag[k][2], j = i + d;
            if (j < 0 || j >= N || (dh == -1 && c == 0) || (dh == 1 && c == n - 1) || hard[j] || closed[j]) continue;
            if (hard[i + dv] || hard[i + dh]) continue;
            double ng = gi + SQ2 * (1.0 + cost[j]);
            if (ng < g[j]) {
                g[j] = ng; parent[j] = i;
                if (heap_push(&heap, &hlen, &hcap, ng + H(j), j)) { result = -1; goto done; }
            }
        }
    }
    if (!closed[goal]) { result = 0; goto done; }
    {
        int len = 0;
        for (int i = goal; i != -1; i = parent[i]) len++;
        if (len > max_out) { result = -1; goto done; }
        int k = len - 1;
        for (int i = goal; i != -1; i = parent[i]) out_path[k--] = i;
        result = len;
    }
done:
    free(g); free(parent); free(closed); free(heap);
    return result;
}
