/*
 * mapfit - reconstruct the planets of a NewtonWars map from missile paths
 *
 * The server reports a missile's position once per frame, as floats. The
 * second difference of three such positions is the gravitational acceleration
 * averaged over two frames, so every path is a series of measurements of the
 * field, and we look for planets (position and radius; the mass follows from
 * the radius) that explain them.
 *
 * Differencing amplifies the rounding noise. Therefore residuals are summed up
 * twice along pieces of the path again, which turns them back into position
 * errors, up to an unknown start position and speed (a linear function) that is
 * projected out. This stays linear in the field and is extremely sensitive.
 *
 * Planets are added greedily where they explain most of what is left, and all
 * of them are adjusted together (Levenberg-Marquardt) after every step.
 */
#include "mapfit.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define AREA        2e6        /* of the battlefield, fixed in the server */
#define PIECE       40         /* frames per piece of path */
#define MIN_PIECE   8
#define MAX_PIECES  160
#define MAX_DOTS    24000
#define SIGMA       1.5e-4     /* noise of a position, incl. interpolation */
#define P           (3 * MAPFIT_MAX)

/* three-point quadrature for the average over two frames */
#define NODE        0.63246
#define W_SIDE      0.2080
#define W_MID       (1.0 - 2 * W_SIDE)

typedef struct
{
   int len;
   double x[PIECE][3], y[PIECE][3];     /* quadrature nodes */
   double ax[PIECE], ay[PIECE];         /* measured acceleration */
   double abs[PIECE];                   /* its magnitude */
   double b1[PIECE + 1];                /* normalized linear function */
   double sigma;
} Piece;

static Piece piece[MAX_PIECES];
static int nPiece, piecesSeen;
static char frozen[MAPFIT_MAX];  /* planets that adjust() leaves alone */
static struct { double x, y, slack; } dot[MAX_DOTS];
static int nDot;
static double maxX, maxY;
static Map map;
static double chol[P][P];      /* Cholesky factor of the information matrix */
static int cholN;
static int strideOf(void);
static double coarse;          /* > 0: compare accelerations, with this relative
                                * tolerance; 0: compare positions (precise) */
static struct { double x, y, r, ex, ey; } crash[256]; /* planet, impact point */
static int nCrash;

static double rnd(void) { return (double)rand() / RAND_MAX; }

void mapReset(void)
{
   nPiece = piecesSeen = nDot = nCrash = 0;
   maxX = maxY = 0;
   map.n = cholN = 0;
}

static void addDot(double x, double y, double slack)
{
   int i = nDot < MAX_DOTS ? nDot++ : rand() % MAX_DOTS;
   dot[i].x = x;
   dot[i].y = y;
   dot[i].slack = slack;
}

void mapAddFree(double x, double y)
{
   maxX = fmax(maxX, x);
   maxY = fmax(maxY, y);
   addDot(x, y, -4);
}

int mapFrames(void)
{
   int n = 0;
   for(int i = 0; i < nPiece; ++i) n += piece[i].len;
   return n;
}

static void field(double* w, double* h)
{
   *w = sqrt(AREA * 16 / 9);
   *h = AREA / *w;
   if(maxX > *w) { *w = maxX; *h = AREA / *w; }
   else if(maxY > *h) { *h = maxY; *w = AREA / *h; }
}

/* six-point interpolation at i + t, 0 < t < 1 */
static double interp(const float* p, int i, double t)
{
   double s = 0;
   for(int a = -2; a <= 3; ++a)
   {
      double l = 1;
      for(int b = -2; b <= 3; ++b)
         if(b != a) l *= (t - b) / (a - b);
      s += l * p[2 * (i + a)];
   }
   return s;
}

/*
 * If a path ends on a planet, gravity right before the impact tells where its
 * centre is: we know the direction a, the strength r^3 / 10 / l^2, and that the
 * impact point is at a distance r from the centre.
 */
static void findCrash(const float* xy, int n)
{
   if(n < 8 || nCrash >= 256) return;
   const float* c = xy + 2 * (n - 3);
   const float* e = xy + 2 * (n - 1);
   double ax = (double)c[2] - 2.0 * c[0] + c[-2], ay = (double)c[3] - 2.0 * c[1] + c[-1];
   double a = hypot(ax, ay), best = 1e9, br = 0, bl = 0;
   if(a < 0.6) return;
   for(double r = 20; r <= 40; r += 0.25)
   {
      double l = sqrt(r * r * r / 10 / a);
      double d = fabs(hypot(c[0] + ax / a * l - e[0], c[1] + ay / a * l - e[1]) - r);
      if(d < best) { best = d; br = r; bl = l; }
   }
   if(best > 4) return;
   crash[nCrash].x = c[0] + ax / a * bl;
   crash[nCrash].y = c[1] + ay / a * bl;
   crash[nCrash].ex = e[0];
   crash[nCrash].ey = e[1];
   crash[nCrash++].r = br;
}

void mapAddPath(const float* xy, int n)
{
   findCrash(xy, n);
   for(int i = 0; i < n; ++i)
      addDot(xy[2 * i], xy[2 * i + 1], i >= n - 2 ? 2.0 : 0.0);

   /* The first frame may contain a bogus acceleration (debris), the last one
    * is incomplete, and the interpolation needs neighbours. */
   int from = 4, to = n - 6;
   while(to - from >= MIN_PIECE)
   {
      int len = to - from < PIECE ? to - from : to - from < 2 * PIECE ? (to - from) / 2 : PIECE;
      ++piecesSeen;
      int slot = nPiece < MAX_PIECES ? nPiece++ : rand() % MAX_PIECES;
      Piece* q = &piece[slot];
      double big = 0;
      q->len = len;
      for(int k = 0; k < len; ++k)
      {
         const float* c = xy + 2 * (from + k);
         q->ax[k] = (double)c[2] - 2.0 * c[0] + c[-2];
         q->ay[k] = (double)c[3] - 2.0 * c[1] + c[-1];
         q->x[k][1] = c[0];
         q->y[k][1] = c[1];
         q->x[k][2] = interp(xy, from + k, NODE);
         q->y[k][2] = interp(xy + 1, from + k, NODE);
         q->x[k][0] = interp(xy, from + k - 1, 1 - NODE);
         q->y[k][0] = interp(xy + 1, from + k - 1, 1 - NODE);
         q->abs[k] = hypot(q->ax[k], q->ay[k]);
         big = fmax(big, q->abs[k]);
      }
      double s = 0, mid = len / 2.0;
      for(int k = 0; k <= len; ++k) s += (k - mid) * (k - mid);
      for(int k = 0; k <= len; ++k) q->b1[k] = (k - mid) / sqrt(s);
      /* interpolation gets worse close to planets */
      q->sigma = SIGMA * (1 + 20 * big * big * big);
      from += len;
   }
}

/* Turn per-frame accelerations into weighted residuals: position errors
 * without linear trend, or just the accelerations in the coarse stage. */
static void integrate(const Piece* q, const double* a, double* out)
{
   double v = 0, p = 0, m = 0, l = 0;
   out[0] = 0;
   if(coarse > 0)
   {
      int s = strideOf();
      double f = sqrt(s);
      for(int k = 0; k < q->len; ++k)
         out[k + 1] = k % s ? 0 : f * a[k] / (1.5e-4 + coarse * (0.005 + q->abs[k]));
      return;
   }
   for(int k = 0; k < q->len; ++k)
   {
      v += a[k];
      p += v;
      out[k + 1] = p;
      m += p;
      l += p * q->b1[k + 1];
   }
   m /= q->len + 1;
   for(int k = 0; k <= q->len; ++k)
      out[k] = (out[k] - m - l * q->b1[k]) / q->sigma;
}

static double massOf(double r) { return r * r * r / 10; }

static void addPlanet(const Piece* q, double x, double y, double m, double* ax, double* ay)
{
   const int stride = strideOf();
   static const double w[3] = {W_SIDE, W_MID, W_SIDE};
   for(int k = 0; k < q->len; k += stride)
      for(int j = 0; j < 3; ++j)
      {
         double dx = x - q->x[k][j], dy = y - q->y[k][j];
         double l2 = dx * dx + dy * dy + 1, f = w[j] * m / (l2 * sqrt(l2));
         ax[k] += f * dx;
         ay[k] += f * dy;
      }
}

/* The coarse stages do not need every frame. */
static int strideOf(void) { return coarse > 0.005 ? 3 : coarse > 0 ? 2 : 1; }

/* residual (measured - predicted), integrated */
static void residual(const Piece* q, const Map* m, double* ex, double* ey)
{
   double ax[PIECE] = {0}, ay[PIECE] = {0};
   for(int i = 0; i < m->n; ++i) addPlanet(q, m->x[i], m->y[i], massOf(m->r[i]), ax, ay);
   for(int k = 0; k < q->len; ++k)
   {
      ax[k] = q->ax[k] - ax[k];
      ay[k] = q->ay[k] - ay[k];
   }
   integrate(q, ax, ex);
   integrate(q, ay, ey);
}

static double dataCost(const Map* m)
{
   double ex[PIECE + 1], ey[PIECE + 1], c = 0;
   for(int i = 0; i < nPiece; ++i)
   {
      residual(&piece[i], m, ex, ey);
      for(int k = 0; k <= piece[i].len; ++k) c += ex[k] * ex[k] + ey[k] * ey[k];
   }
   return c;
}

double mapMisfit(const Map* m)
{
   double old = coarse;
   if(!nPiece) return 1e9;
   coarse = 0.003;
   double c = sqrt(dataCost(m) / (2 * mapFrames()));
   coarse = old;
   return c;
}

/* ---- soft constraints; H and g may be NULL ---- */
static double soft(double* H, double* g, int np, const int* idx, const double* d, int n, double e, double s)
{
   /* residual e with derivative d wrt. parameters idx, scale s */
   e /= s;
   if(H)
      for(int a = 0; a < n; ++a)
      {
         g[idx[a]] -= e * d[a] / s;
         for(int b = 0; b < n; ++b) H[idx[a] * np + idx[b]] += d[a] * d[b] / (s * s);
      }
   return e * e;
}

static double priorCost(const Map* m, double* H, double* g)
{
   int np = 3 * m->n;
   double c = 0, w, h;
   field(&w, &h);
   for(int i = 0; i < m->n; ++i)
   {
      double x = m->x[i], y = m->y[i], r = m->r[i];
      int ix[6] = {3 * i, 3 * i + 1, 3 * i + 2};
#define SOFT(e, s, ...) c += soft(H, g, np, ix, (double[]){__VA_ARGS__}, 3, e, s)
      SOFT(r - 30, 10, 0, 0, 1);
      if(r < 20) SOFT(r - 20, 0.1, 0, 0, 1);
      if(r > 40) SOFT(r - 40, 0.1, 0, 0, 1);
      if(x < r) SOFT(x - r, 0.5, 1, 0, -1);
      if(y < r) SOFT(y - r, 0.5, 0, 1, -1);
      if(x > w - r) SOFT(x - w + r, 0.5, 1, 0, 1);
      if(y > h - r) SOFT(y - h + r, 0.5, 0, 1, 1);
      /* no missile has been inside */
      double worst = 0, bx = 0, by = 0;
      for(int k = 0; k < nDot; ++k)
      {
         double dx = x - dot[k].x, dy = y - dot[k].y, l2 = dx * dx + dy * dy;
         if(l2 >= (r + 5) * (r + 5)) continue;
         double l = sqrt(l2) + 1e-9, in = r - dot[k].slack - l;
         if(in > worst) { worst = in; bx = dx / l; by = dy / l; }
      }
      if(worst > 0) SOFT(worst, 0.5, -bx, -by, 1);
#undef SOFT
      for(int j = 0; j < i; ++j)
      {
         double dx = x - m->x[j], dy = y - m->y[j], l = hypot(dx, dy) + 1e-9;
         double in = r + m->r[j] - l;
         if(in <= 0) continue;
         int ij[6] = {3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2};
         double d[6] = {-dx / l, -dy / l, 1, dx / l, dy / l, 1};
         c += soft(H, g, np, ij, d, 6, in, 0.5);
      }
   }
   /* there must be a planet's surface wherever a missile crashed */
   for(int k = 0; k < nCrash; ++k)
   {
      double e = 15, l = 1;
      int b = -1;
      for(int i = 0; i < m->n; ++i)
      {
         double d = hypot(m->x[i] - crash[k].ex, m->y[i] - crash[k].ey) + 1e-9;
         if(fabs(d - m->r[i] + 0.25) < fabs(e)) { e = d - m->r[i] + 0.25; l = d; b = i; }
      }
      if(b < 0) { c += 900; continue; }
      int ix[3] = {3 * b, 3 * b + 1, 3 * b + 2};
      double d[3] = {(m->x[b] - crash[k].ex) / l, (m->y[b] - crash[k].ey) / l, -1};
      c += soft(H, g, np, ix, d, 3, e, 0.5);
   }
   return c;
}

static double cost(const Map* m) { return dataCost(m) + priorCost(m, NULL, NULL); }

/* normal equations H d = g for a step d */
static void linearize(const Map* m, double* H, double* g)
{
   static const double w[3] = {W_SIDE, W_MID, W_SIDE};
   static double J[2 * (PIECE + 1)][P], Hc[P][P], gc[P];
   memset(Hc, 0, sizeof Hc);
   memset(gc, 0, sizeof gc);
   int np = 3 * m->n, act[P], na = 0, stride = strideOf();
   for(int a = 0; a < np; ++a) if(!frozen[a / 3]) act[na++] = a;
   memset(H, 0, np * np * sizeof *H);
   memset(g, 0, np * sizeof *g);
   for(int i = 0; i < nPiece; ++i)
   {
      const Piece* q = &piece[i];
      int rows = q->len + 1;
      double ex[PIECE + 1], ey[PIECE + 1], col[PIECE + 1];
      residual(q, m, ex, ey);
      for(int n = 0, c = 0; n < m->n; ++n)
      {
         if(frozen[n]) continue;
         double a[3][2][PIECE] = {{{0}}};
         double M = massOf(m->r[n]), dM = 0.3 * m->r[n] * m->r[n];
         for(int k = 0; k < q->len; k += stride)
            for(int j = 0; j < 3; ++j)
            {
               double dx = m->x[n] - q->x[k][j], dy = m->y[n] - q->y[k][j];
               double l2 = dx * dx + dy * dy + 1, f = w[j] / (l2 * sqrt(l2));
               double t = 3 * f / l2;
               a[0][0][k] += M * (f - t * dx * dx);
               a[0][1][k] -= M * t * dx * dy;
               a[1][0][k] -= M * t * dx * dy;
               a[1][1][k] += M * (f - t * dy * dy);
               a[2][0][k] += dM * f * dx;
               a[2][1][k] += dM * f * dy;
            }
         for(int p = 0; p < 3; ++p, ++c)
            for(int ax = 0; ax < 2; ++ax)
            {
               integrate(q, a[p][ax], col);
               for(int k = 0; k < rows; ++k) J[ax * rows + k][c] = col[k];
            }
      }
      for(int k = 0; k < 2 * rows; ++k)
      {
         double e = k < rows ? ex[k] : ey[k - rows];
         if(coarse > 0 && (k % rows == 0 || (k % rows - 1) % stride)) continue;
         for(int a = 0; a < na; ++a)
         {
            double ja = J[k][a];
            gc[a] += ja * e;
            for(int b = 0; b <= a; ++b) Hc[a][b] += ja * J[k][b];
         }
      }
   }
   for(int a = 0; a < na; ++a)
   {
      g[act[a]] = gc[a];
      for(int b = 0; b <= a; ++b)
         H[act[a] * np + act[b]] = H[act[b] * np + act[a]] = Hc[a][b];
   }
   priorCost(m, H, g);
   for(int a = 0; a < np; ++a)
   {
      if(!frozen[a / 3]) continue;
      for(int b = 0; b < np; ++b) H[a * np + b] = H[b * np + a] = 0;
      H[a * np + a] = 1;
      g[a] = 0;
   }
}

static int cholesky(const double* H, int n, double lambda)
{
   for(int i = 0; i < n; ++i)
      for(int j = 0; j <= i; ++j)
      {
         double s = H[i * n + j] * (i == j ? 1 + lambda : 1);
         for(int k = 0; k < j; ++k) s -= chol[i][k] * chol[j][k];
         if(i == j)
         {
            if(!(s > 0)) return 0;
            chol[i][i] = sqrt(s);
         }
         else chol[i][j] = s / chol[j][j];
      }
   return 1;
}

static void backsolve(double* z, int n)
{
   for(int i = n - 1; i >= 0; --i)
   {
      for(int k = i + 1; k < n; ++k) z[i] -= chol[k][i] * z[k];
      z[i] /= chol[i][i];
   }
}

/* Levenberg-Marquardt; returns the final cost */
static double adjust(Map* m, int iterations)
{
   static double H[P * P], g[P];
   double lambda = 1e-3, c = cost(m);
   int np = 3 * m->n;
   if(!np) return c;
   for(int it = 0; it < iterations; ++it)
   {
      linearize(m, H, g);
      int ok = 0;
      double old = c;
      for(int t = 0; t < 8 && !ok; ++t)
      {
         double z[P];
         if(cholesky(H, np, lambda))
         {
            Map n = *m;
            for(int i = 0; i < np; ++i)
            {
               z[i] = g[i];
               for(int k = 0; k < i; ++k) z[i] -= chol[i][k] * z[k];
               z[i] /= chol[i][i];
            }
            backsolve(z, np);
            for(int i = 0; i < m->n; ++i)
            {
               double big = fmax(hypot(z[3 * i], z[3 * i + 1]) / 60, fabs(z[3 * i + 2]) / 8);
               double f = big > 1 ? 1 / big : 1;
               n.x[i] += f * z[3 * i];
               n.y[i] += f * z[3 * i + 1];
               n.r[i] = fmin(42, fmax(18, n.r[i] + f * z[3 * i + 2]));
            }
            double nc = cost(&n);
            if(nc < c)
            {
               *m = n;
               c = nc;
               lambda = fmax(lambda * 0.2, 1e-12);
               ok = 1;
               break;
            }
         }
         lambda = lambda * 6 + 1e-9;
      }
      if(!ok || old - c < 1e-3 * c + 0.01) break;
   }
   return c;
}

/* Adjust only the planets closest to a place. */
static double adjustNear(Map* m, double x, double y, int count, int iterations)
{
   for(int i = 0; i < m->n; ++i)
   {
      double d = hypot(m->x[i] - x, m->y[i] - y);
      int closer = 0;
      for(int j = 0; j < m->n; ++j) closer += hypot(m->x[j] - x, m->y[j] - y) < d;
      frozen[i] = closer >= count;
   }
   double c = adjust(m, iterations);
   memset(frozen, 0, sizeof frozen);
   return c;
}

/* The best places for one more planet, given what is still unexplained. */
typedef struct { double x, y, r, gain; } Spot;

static int findSpots(const Map* m, Spot* spot, int max)
{
   static double ex[MAX_PIECES][PIECE + 1], ey[MAX_PIECES][PIECE + 1];
   double w, h, grid = 35;
   int n = 0;
   field(&w, &h);
   for(int i = 0; i < nPiece; ++i) residual(&piece[i], m, ex[i], ey[i]);
   double ox = 15 + rnd() * grid, oy = 15 + rnd() * grid;
   for(double y = oy; y <= h - 15; y += grid)
   {
      for(double x = ox; x <= w - 15; x += grid)
      {
         int bad = 0;
         for(int i = 0; i < m->n && !bad; ++i) bad = hypot(x - m->x[i], y - m->y[i]) < m->r[i] + 10;
         if(bad) continue;
         double uu = 0, ue = 0;
         for(int i = 0; i < nPiece; ++i)
         {
            const Piece* q = &piece[i];
            double ax[PIECE] = {0}, ay[PIECE] = {0}, ux[PIECE + 1], uy[PIECE + 1];
            addPlanet(q, x, y, 1000, ax, ay);
            integrate(q, ax, ux);
            integrate(q, ay, uy);
            for(int k = 0; k <= q->len; ++k)
            {
               uu += ux[k] * ux[k] + uy[k] * uy[k];
               ue += ux[k] * ex[i][k] + uy[k] * ey[i][k];
            }
         }
         double f = fmin(6.4, fmax(0.8, ue / uu));
         Spot s = {x, y, cbrt(f * 10000), 2 * f * ue - f * f * uu};
         /* keep a sorted list of mutually distant spots */
         int k, near = -1;
         for(k = 0; k < n; ++k)
            if(hypot(spot[k].x - x, spot[k].y - y) < 1.6 * grid) near = k;
         if(near >= 0)
         {
            if(spot[near].gain >= s.gain) continue;
            memmove(&spot[near], &spot[near + 1], (n - near - 1) * sizeof *spot);
            --n;
         }
         for(k = n; k > 0 && spot[k - 1].gain < s.gain; --k)
            if(k < max) spot[k] = spot[k - 1];
         if(k < max)
         {
            spot[k] = s;
            if(n < max) ++n;
         }
      }
   }
   return n;
}

static void removePlanet(Map* m, int i)
{
   --m->n;
   m->x[i] = m->x[m->n];
   m->y[i] = m->y[m->n];
   m->r[i] = m->r[m->n];
}

/* Try adding a planet in the most promising places. */
static double tryAdd(Map* m, double c, int tries, int it)
{
   Spot spot[12];
   Map best = *m;
   double bestC = c;
   if(m->n >= MAPFIT_MAX) return c;
   int n = findSpots(m, spot, tries);
   for(int i = 0; i < n; ++i)
   {
      Map t = *m;
      t.x[t.n] = spot[i].x;
      t.y[t.n] = spot[i].y;
      t.r[t.n++] = spot[i].r;
      double tc = adjustNear(&t, spot[i].x, spot[i].y, 6, it);
      if(tc < bestC) { bestC = tc; best = t; }
   }
   *m = best;
   return bestC;
}

/* Improvement that justifies one more planet; 24 is the server's default. */
static double planetCost(int n) { return n <= 24 ? 2 : 15; }

/* Simplify: drop planets, or merge neighbours, that the data does not need. */
static double simplify(Map* m, double c)
{
   for(int i = 0; i < m->n; ++i)
   {
      int near = -1;
      double nd = 150;
      for(int j = 0; j < m->n; ++j)
      {
         double d = hypot(m->x[i] - m->x[j], m->y[i] - m->y[j]);
         if(j != i && d < nd) { nd = d; near = j; }
      }
      for(int merge = 0; merge <= (near >= 0); ++merge)
      {
         Map t = *m;
         if(merge)
         {
            double a = massOf(t.r[i]), b = massOf(t.r[near]);
            t.x[near] = (a * t.x[i] + b * t.x[near]) / (a + b);
            t.y[near] = (a * t.y[i] + b * t.y[near]) / (a + b);
            t.r[near] = fmin(40, cbrt(10 * (a + b)));
         }
         removePlanet(&t, i);
         double tc = adjust(&t, 8);
         if(tc < c + planetCost(m->n))
         {
            *m = t;
            c = tc;
            --i;
            break;
         }
      }
   }
   return c;
}

/* Search at one noise level until the data is explained or time is up. */
static double search(Map* m, int patience)
{
   double goal = 2.0 * mapFrames() * 1.5;
   double c = adjust(m, 25);
   int stuck = 0;
   while(c > goal && stuck < patience)
   {
      Map t = *m;
      double tc = c;
      if(stuck)
      {
         /* shake: take some neighbouring planets away and place them anew */
         int k = 1 + rand() % 3;
         double w, h;
         field(&w, &h);
         double x = rnd() * w, y = rnd() * h;
         for(; k > 0 && t.n; --k)
         {
            int b = 0;
            for(int i = 1; i < t.n; ++i)
               if(hypot(t.x[i] - x, t.y[i] - y) < hypot(t.x[b] - x, t.y[b] - y)) b = i;
            removePlanet(&t, b);
         }
         tc = adjust(&t, 6);
      }
      for(int k = 0; k < 4 && tc > goal && (k == 0 || (stuck && t.n < m->n + 1)); ++k)
         tc = tryAdd(&t, tc, 4, 8);
      tc = adjust(&t, 15);
      if(tc + planetCost(t.n) * (t.n - m->n) < c * 0.99) { *m = t; c = tc; stuck = 0; }
      else ++stuck;
   }
   return c;
}

static void finish(const Map* m)
{
   static double H[P * P], g[P];
   map = *m;
   cholN = 0;
   coarse = 0;
   if(m->n)
   {
      linearize(m, H, g);
      if(cholesky(H, 3 * m->n, 1e-9)) cholN = 3 * m->n;
   }
}

/* Start with the planets that were hit. */
static void seed(Map* m)
{
   for(int i = 0; i < nCrash && m->n < MAPFIT_MAX - 8; ++i)
   {
      int known = 0;
      for(int j = 0; j < m->n && !known; ++j)
         known = hypot(crash[i].x - m->x[j], crash[i].y - m->y[j]) < 0.8 * (crash[i].r + m->r[j]);
      if(known) continue;
      m->x[m->n] = crash[i].x;
      m->y[m->n] = crash[i].y;
      m->r[m->n++] = crash[i].r;
   }
}

static double seconds(void)
{
   struct timespec t;
   clock_gettime(CLOCK_MONOTONIC, &t);
   return t.tv_sec + t.tv_nsec * 1e-9;
}

/* A random point on a path, preferably where the map explains it badly. */
static void badSpot(const Map* m, double* x, double* y)
{
   double ex[PIECE + 1], ey[PIECE + 1], sum = 0;
   *x = *y = 0;
   for(int i = 0; i < nPiece; ++i)
   {
      const Piece* q = &piece[i];
      residual(q, m, ex, ey);
      for(int k = 0; k < q->len; ++k)
      {
         double e = fmin(400, ex[k + 1] * ex[k + 1] + ey[k + 1] * ey[k + 1]);
         sum += e;
         if(rnd() * sum <= e) { *x = q->x[k][1]; *y = q->y[k][1]; }
      }
   }
}

/* Rearrange a few planets around a badly explained spot. */
static double hop(Map* m, double final)
{
   double x, y, c;
   int k = rand() % 4, n = m->n;
   coarse = final > 0 ? final : 0.0005;
   badSpot(m, &x, &y);
   x += (rnd() - 0.5) * 200;
   y += (rnd() - 0.5) * 200;
   for(int i = 0; i < k && m->n; ++i)
   {
      int b = 0;
      for(int j = 1; j < m->n; ++j)
         if(hypot(m->x[j] - x, m->y[j] - y) < hypot(m->x[b] - x, m->y[b] - y)) b = j;
      removePlanet(m, b);
   }
   int add = k + (n < 24 ? rand() % 2 : n > 24 ? -(rand() % 2) : 0);
   coarse = 0.03;
   c = adjustNear(m, x, y, 6, 4);
   for(int i = 0; i < add; ++i) c = tryAdd(m, c, 3, 6);
   coarse = 0.01;
   adjustNear(m, x, y, 10, 8);
   coarse = 0.003;
   c = adjust(m, 15);
   if(final < 0.003)
   {
      coarse = final;
      c = adjust(m, 15);
   }
   return c;
}

double mapFit(int fresh, double maxTime)
{
   static const double level[] = {0.3, 0.1, 0.03, 0.01};
   memset(frozen, 0, sizeof frozen);
   Map m = map;
   double c, goal, start = seconds();
   if(!nPiece) return 1e9;
   if(fresh)
   {
      m.n = 0;
      seed(&m);
      for(int i = 0; i < 4; ++i)
      {
         coarse = level[i];
         c = search(&m, 3);
         if(m.n > 1) c = simplify(&m, c);
      }
   }
   static const double fine[] = {0.003, 0.0005, 0};
   for(int i = 0; i < 3; ++i)
   {
      coarse = fine[i];
      c = adjust(&m, 30);
      goal = 2.0 * mapFrames() * (i < 2 ? 1.5 : 6);
      while(c > goal && seconds() - start < maxTime)
      {
         Map t = m;
         double tc = hop(&t, fine[i]);
         coarse = fine[i];
         if(tc + planetCost(t.n) * (t.n - m.n) < c) { m = t; c = tc; }
      }
      if(c > 5 * goal) break;
   }
   finish(&m);
   return mapMisfit(&map);
}

const Map* mapGet(void) { return &map; }

void mapSet(const Map* m) { finish(m); }

void mapSample(Map* out)
{
   double z[P];
   *out = map;
   if(!cholN) return;
   for(int i = 0; i < cholN; ++i)
      z[i] = sqrt(-2 * log(rnd() + 1e-12)) * cos(2 * M_PI * rnd());
   backsolve(z, cholN);
   for(int i = 0; i < map.n; ++i)
   {
      out->x[i] += z[3 * i];
      out->y[i] += z[3 * i + 1];
      out->r[i] = fmin(40.5, fmax(19.5, out->r[i] + z[3 * i + 2]));
   }
}
