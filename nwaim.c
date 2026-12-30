/*
 * nwaim - auto-aiming client for NewtonWars
 *         https://github.com/Draradech/NewtonWars
 *
 * Usage: nwaim [-w] <hostname> <port> <player name>
 *
 * With -w, a window shows the battlefield live (see view.c). Closing it does
 * not stop the client.
 *
 * Every time an opponent appears at a new position, the client searches for a
 * trajectory that hits it, using the same physics as the server, and fires
 * exactly one accurate shot at that position. (Only if the server deletes that
 * shot in mid-flight, see findLostShots(), it is replaced.)
 *
 * By default, servers do not tell where the planets are. Then the client works
 * it out from the paths of all finished shots (see mapfit.c). Until the map is
 * good enough for an accurate shot, it fires ranging shots: best guesses, whose
 * paths improve the map. If the server does send the planets ("sendplanets 1"),
 * they are used and no ranging is necessary.
 *
 * If a missile is about to hit us, we shoot ourselves first: it costs the same
 * death, but the attacker gets neither the kill nor our energy. We also do so
 * when we are low on energy, as we start again with much more.
 *
 * Which target to shoot at first, and how, depends on what the client has
 * learned about the opponents by watching them (see learn.c).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "learn.h"
#include "mapfit.h"
#include "view.h"

/* ---- server constants (network.h, config.c, simulation.c) ---- */
enum
{
   MSG_OWNID = 1, MSG_PLAYERLEAVE, MSG_PLAYERPOS, MSG_SHOTFINISHED, MSG_SHOTBEGIN,
   MSG_SHOTFIN, MSG_GAMEMODE, MSG_OWN_ENERGY, MSG_PLANETPOS
};
#define MAX_PLAYERS    12
#define MAX_PLANETS    64
#define MAX_NAME       15
#define SEGMENT_STEPS  25      /* integration steps per frame */
#define FPS            60.0
#define ENERGY_RATE    2.0     /* per second; server default */
#define ENERGY_LIMIT   200.0
#define PLAYER_SIZE    4.0

/* ---- aiming parameters ---- */
#define BOUNDS_MARGIN  450.0   /* server voids shots 500 outside the battlefield */
#define MAX_FRAMES     900     /* longest flight considered (server limit: ~2000) */
#define COARSE_STEPS   3       /* integration steps per frame while scanning */
#define SCAN_ANGLES    240
#define BRACKET_DIST   250.0   /* scanned paths this close may have a hit in between */
#define COARSE_DIST    25.0    /* a lone scanned path this close is worth refining */
#define REFINE_DIST    12.0    /* closer than that when zoomed in, or no hit */
#define WORTHWHILE     0.9     /* keep searching only for shots that much better */
#define DIRECT_ANGLE   60.0    /* quick hits start in the target's direction */
#define HOLD_TIME      0.1     /* s; when to look again if no shot is worthwhile */
#define GOOD_MISS      0.3     /* required distance from the target's centre */
#define ROUNDED_MISS   1.8     /* the same after rounding the angle */
#define START_ERROR    0.002   /* our position is only known as a float (~6e-5) */
#define SELF_MARGIN    0.15    /* s; shoot ourselves this much before we would be hit */
#define SELF_MAX_FOES  3       /* with more opponents, denying one of them a kill is
                                  not worth the time and traffic */
#define SELF_FRAMES    60      /* longest flight of a shot at ourselves */
#ifndef REFILL_BELOW
#define REFILL_BELOW   15.0    /* energy; shoot ourselves to start afresh */
#endif
#define REFILL_BUDGET  200     /* bytes of traffic allowance needed for that */
#define DEBRIS         10      /* missiles a death takes up; server default */

typedef struct { double x, y; } Vec;

typedef struct
{
   int n;
   double x[MAX_PLANETS], y[MAX_PLANETS], r[MAX_PLANETS], m[MAX_PLANETS];
   int known[MAX_PLAYERS];
   Vec pos[MAX_PLAYERS];
   int self;
   double x0, x1, y0, y1;      /* shots leaving this box are given up */
} World;

typedef struct { double score, angle, v, time; } Shot; /* score comes first for byScore() */

typedef struct
{
   int shot;                   /* this position has had its shot */
   int solved, failed;
   int sure;                   /* the solution is accurate, not just a guess */
   int digits;                 /* decimals of the angle that matter */
   unsigned solvedGen;         /* world generation the solution was checked in */
   unsigned posGen;            /* changes whenever this player moves */
   Shot sol;
} Target;

typedef struct
{
   int used, pid;              /* used: 0 = free, 1 = flying, 2 = given up for lost */
   unsigned posGen;            /* the target's posGen when we fired */
   double angle, v;
   Vec at;                     /* the target's position */
   double flight, due;         /* flight time in s; when it is overdue */
   int sure;                   /* not a ranging shot */
   int begun;                  /* our missiles launched since, debris included */
   int deaths;                 /* how often we died since */
   double launched;
} Fired;

/* a missile of an opponent in flight */
typedef struct
{
   int used, pid;
   double angle, v, launched;
   Vec from;
   int begun;                  /* missiles its owner launched since */
   unsigned gen;               /* the world the prediction is based on */
   double hit;                 /* when it will hit us; 0 = it won't */
} Threat;

static World world;
static Threat threat[256];
static unsigned threatNext;
static struct { unsigned gen; int ok; double v, time; char vText[16], angleText[16]; } selfShot;
static double selfSent;        /* when we shot at ourselves; 0 = not from here */
static Target target[MAX_PLAYERS];
static int havePlanets;        /* the server told us */
static int lastMsg = -1;
static int probes, rangingShots; /* in this round */
static double rangingPause;    /* no ranging shots before this time */
static unsigned worldGen;      /* bumped on every change of the world */
static unsigned aimGen;        /* bumped when we or the planets move */
static unsigned posGens;       /* bumped when any opponent moves */
static double worldTime;       /* time of the last change */

static int sock = -1;
static uint8_t* inbuf;
static size_t inlen, incap;
static int synced;
static int viewing;            /* there is a live view */

static Fired pending;          /* sent, not yet confirmed by the server */
static Fired inflight[64];
static unsigned inflightNext;
static double energy = -1;     /* < 0: unknown */
static double energyTime;       /* when the server told us */
static double energyAsked;      /* time of an unanswered request, or 0 */
static int energyVague = 1;     /* we got an unknown amount from a victim */
static double startEnergy = -1; /* what we get at every new position; < 0: unknown */
static int sinceStart;          /* nothing but time has changed our energy since then */
static double serverV = -1;     /* the velocity set at the server; < 0: unknown */
static double fps = 50;         /* the server's speed; cautious until measured */
static int slots = 16;          /* missiles per player at the server */
static double lastSend, budget = 512, budgetTime;
static int nFired, nHit, nMiss, nLate, nLost, nRanging, nRangingHit;

static double now(void)
{
   struct timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void say(const char* fmt, ...)
{
   char t[16];
   time_t c = time(NULL);
   va_list ap;
   strftime(t, sizeof t, "%H:%M:%S", localtime(&c));
   printf("%s  ", t);
   va_start(ap, fmt);
   vprintf(fmt, ap);
   va_end(ap);
   putchar('\n');
   fflush(stdout);
}

static void die(const char* fmt, ...)
{
   va_list ap;
   fprintf(stderr, "nwaim: ");
   va_start(ap, fmt);
   vfprintf(stderr, fmt, ap);
   va_end(ap);
   fputc('\n', stderr);
   exit(1);
}

/* ======================================================== ballistics ==== */

static double segDist(double ax, double ay, double bx, double by, Vec p)
{
   double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
   double t = l2 > 0 ? ((p.x - ax) * dx + (p.y - ay) * dy) / l2 : 0;
   t = t < 0 ? 0 : t > 1 ? 1 : t;
   return hypot(ax + t * dx - p.x, ay + t * dy - p.y);
}

/* Acceleration at a point; returns 1 if the point is inside a planet. */
static int gravity(const World* w, double px, double py, double* ax, double* ay)
{
   double sx = 0, sy = 0;
   int crash = 0;
   for(int i = 0; i < w->n; ++i)
   {
      double dx = w->x[i] - px, dy = w->y[i] - py;
      double l2 = dx * dx + dy * dy;
      double f = w->m[i] / (l2 * sqrt(l2));
      sx += dx * f;
      sy += dy * f;
      crash |= l2 <= w->r[i] * w->r[i];
   }
   *ax = sx;
   *ay = sy;
   return crash;
}

static double flownFrames;     /* how long the last fly() lasted */

/*
 * Fly a missile with the server's velocity verlet integrator. Returns the
 * closest distance to the target before the missile hits something else;
 * *frames is the time of the closest approach. Gives up after maxFrames.
 */
static double fly(const World* w, Vec from, int tgt, double angle, double v, int steps, double maxFrames, double* frames)
{
   double dt = 1.0 / steps, best = 1e9, bestT = 0;
   double x = from.x, y = from.y, ax, ay, nax, nay;
   double vx = v * cos(angle / 180.0 * M_PI);
   double vy = v * -sin(angle / 180.0 * M_PI);
   Vec goal = w->pos[tgt];
   int left = 0;

   gravity(w, x, y, &ax, &ay);
   flownFrames = 0;
   for(int i = 1; i <= maxFrames * steps; ++i)
   {
      double nx = x + vx * dt + ax * 0.5 * dt * dt;
      double ny = y + vy * dt + ay * 0.5 * dt * dt;
      if(gravity(w, nx, ny, &nax, &nay)) break;
      flownFrames = i * dt;
      vx += (ax + nax) * 0.5 * dt;
      vy += (ay + nay) * 0.5 * dt;
      ax = nax;
      ay = nay;

      double d = segDist(x, y, nx, ny, goal);
      if(d < best)
      {
         best = d;
         bestT = i * dt;
      }
      else if(best < PLAYER_SIZE && d > 2 * PLAYER_SIZE) break;
      x = nx;
      y = ny;

      if(x < w->x0 || x > w->x1 || y < w->y0 || y > w->y1) break;

      /* anybody else in the way (including ourselves) stops the missile */
      int blocked = 0;
      for(int p = 0; p < MAX_PLAYERS; ++p)
      {
         if(!w->known[p] || p == tgt) continue;
         double dx = w->pos[p].x - x, dy = w->pos[p].y - y, l2 = dx * dx + dy * dy;
         if(p == w->self && !left)
            left = l2 > (PLAYER_SIZE + 4) * (PLAYER_SIZE + 4);
         else if(l2 < (PLAYER_SIZE + 2) * (PLAYER_SIZE + 2))
            blocked = 1;
      }
      if(blocked) break;
   }
   if(frames) *frames = bestT;
   return best;
}

/* Many missiles at once: in single precision for scanning, else in double. */
#define LANES 8
/* (unrolling would keep the compiler from vectorizing) */
#define EACH  _Pragma("GCC unroll 1") for(int l = 0; l < LANES; ++l)

#define FLY_NAME flyCoarse
#define real     float
#define SQRT     sqrtf
#include "flymany.h"

#define FLY_NAME flyFine
#define real     double
#define SQRT     sqrt
#include "flymany.h"

/* Does the shot hit, even if our own position is slightly off? */
static int verify(const World* w, int tgt, Shot* s, double centre, double tolerance)
{
   static const Vec off[LANES] = {{0, 0}, {START_ERROR, 0}, {-START_ERROR, 0}, {0, START_ERROR}, {0, -START_ERROR}};
   double x[LANES], y[LANES], a[LANES], d[LANES], t[LANES];
   EACH
   {
      x[l] = w->pos[w->self].x + off[l].x;
      y[l] = w->pos[w->self].y + off[l].y;
      a[l] = s->angle;
   }
   flyFine(w, x, y, &tgt, 1, a, s->v, SEGMENT_STEPS, fmin(MAX_FRAMES, s->time * 1.1 + 5), d, t);
   s->time = t[0];
   int ok = fabs(d[0]) <= centre;
   EACH ok &= fabs(d[l]) <= tolerance;
   return ok;
}

/*
 * Find the exact angle for a candidate, which is somewhere within +-width. A
 * coarse look tells whether there can be a hit at all. Then the paths passing
 * the target on either side are interpolated.
 */
static int refine(const World* w, int tgt, Shot* s, double width)
{
   double x[LANES], y[LANES], a[LANES], d[LANES], t[LANES];
   double limit = fmin(MAX_FRAMES, s->time * 1.1 + 10);
   EACH { x[l] = w->pos[w->self].x; y[l] = w->pos[w->self].y; }
   for(int round = 0; round < 8; ++round)
   {
      double gap = 2 * width / LANES;
      int b = 0, n = -1;
      EACH a[l] = s->angle - width + gap * (l + 0.5);
      if(round == 0) flyCoarse(w, x, y, &tgt, 1, a, s->v, COARSE_STEPS, limit, d, t);
      else flyFine(w, x, y, &tgt, 1, a, s->v, SEGMENT_STEPS, limit, d, t);
      EACH if(fabs(d[l]) < fabs(d[b])) b = l;
      if(b > 0 && d[b - 1] * d[b] < 0) n = b - 1;
      if(b < LANES - 1 && d[b + 1] * d[b] < 0 && (n < 0 || fabs(d[b + 1]) < fabs(d[n]))) n = b + 1;
      s->angle = a[b];
      s->time = t[b];
      if(round < 2 ? fabs(d[b]) > (round ? 1 : 3) * REFINE_DIST : fabs(d[b]) > REFINE_DIST / 4) return 0;
      if(round && fabs(d[b]) < GOOD_MISS / 10) return 1;
      if(n >= 0) s->angle += (a[n] - a[b]) * d[b] / (d[b] - d[n]);
      if(round && n >= 0 && fabs(d[b]) + fabs(d[n]) < 2 * PLAYER_SIZE) return 1; /* verify() will tell */
      width = round && n >= 0 ? gap : 2 * gap;
   }
   return 0;
}

static int isSure(int tgt, const Shot* s);

/* Drop all decimals of the angle that are not needed to hit; returns how many are. */
static int shorten(int tgt, Shot* s, int sure)
{
   for(int digits = 0; digits < 6; ++digits)
   {
      char text[32];
      Shot t = *s;
      snprintf(text, sizeof text, "%.*f", digits, s->angle);
      t.angle = atof(text);
      if(sure ? verify(&world, tgt, &t, ROUNDED_MISS, ROUNDED_MISS) && isSure(tgt, &t) : digits == 1)
      {
         *s = t;
         return digits;
      }
   }
   return 6;
}

/*
 * Follow a missile exactly like the server does. Returns the frame in which it
 * hits the victim, or -1 if it does not (or hits somebody else first).
 */
static double hitFrame(const World* w, int owner, Vec from, double angle, double v, int victim, int maxFrames)
{
   double dt = 1.0 / SEGMENT_STEPS;
   double x = from.x, y = from.y, ax, ay, nax, nay;
   double vx = v * cos(angle / 180.0 * M_PI);
   double vy = v * -sin(angle / 180.0 * M_PI);
   int left = 0;

   gravity(w, x, y, &ax, &ay);
   for(int i = 1; i <= maxFrames * SEGMENT_STEPS; ++i)
   {
      double nx = x + vx * dt + ax * 0.5 * dt * dt;
      double ny = y + vy * dt + ay * 0.5 * dt * dt;
      if(gravity(w, nx, ny, &nax, &nay)) break;
      vx += (ax + nax) * 0.5 * dt;
      vy += (ay + nay) * 0.5 * dt;
      ax = nax;
      ay = nay;
      x = nx;
      y = ny;
      if(x < w->x0 || x > w->x1 || y < w->y0 || y > w->y1) break;

      /* it can only hit its owner after having left him */
      for(int p = 0; p < MAX_PLAYERS; ++p)
      {
         if(!w->known[p]) continue;
         double dx = w->pos[p].x - x, dy = w->pos[p].y - y, l2 = dx * dx + dy * dy;
         if(l2 <= PLAYER_SIZE * PLAYER_SIZE && (left || p != owner)) return p == victim ? i * dt : -1;
         if(p == owner && l2 > (PLAYER_SIZE + 1) * (PLAYER_SIZE + 1)) left = 1;
      }
      if(!left)
      {
         double dx = from.x - x, dy = from.y - y;
         left = dx * dx + dy * dy > (PLAYER_SIZE + 1) * (PLAYER_SIZE + 1);
      }
   }
   return -1;
}

/* Find a shot that soon falls back onto us: straight up against gravity. As the
 * command costs traffic allowance, the fewest digits that work are preferred. */
static void aimAtSelf(void)
{
   static const double height[] = {7, 10, 15, 22, 35}, off[] = {0, -2, 2, -6, 6};
   Vec at = world.pos[world.self];
   double ax, ay;
   selfShot.gen = worldGen;
   selfShot.ok = 0;
   if(gravity(&world, at.x, at.y, &ax, &ay)) return;
   double a = hypot(ax, ay), up = atan2(ay, -ax) * 180 / M_PI;
   for(int digits = 0; digits < 4; ++digits)
      for(int h = 0; h < 5; ++h)
         for(int o = 0; o < 5; ++o)
         {
            snprintf(selfShot.vText, sizeof selfShot.vText, "%.*f", digits, sqrt(2 * a * height[h]));
            snprintf(selfShot.angleText, sizeof selfShot.angleText, "%.*f", digits / 2, up + off[o]);
            /* exactly the numbers the server will parse */
            double v = atof(selfShot.vText), angle = atof(selfShot.angleText);
            if(v <= 0 || v > 20) continue;
            double frames = hitFrame(&world, world.self, at, angle, v, world.self, SELF_FRAMES);
            if(frames < 0) continue;
            selfShot.ok = 1;
            selfShot.v = v;
            selfShot.time = frames / fps;
            return;
         }
}

/* When will the next missile hit us? 0 = none will, as far as we know. */
static double nextHit(void)
{
   double t = now(), first = 0;
   for(int i = 0; i < 256; ++i)
   {
      Threat* m = &threat[i];
      if(!m->used) continue;
      if(t - m->launched > MAX_FRAMES / fps || m->begun >= slots) { m->used = 0; continue; }
      if(m->gen != worldGen)
      {
         double frames = hitFrame(&world, m->pid, m->from, m->angle, m->v, world.self, MAX_FRAMES);
         m->gen = worldGen;
         m->hit = frames < 0 ? 0 : m->launched + frames / fps;
      }
      if(m->hit > t && (!first || m->hit < first)) first = m->hit;
   }
   return first;
}

static int byScore(const void* a, const void* b)
{
   double d = *(const double*)a - *(const double*)b;
   return (d > 0) - (d < 0);
}

static void pump(void);
static int mapGood;            /* the best map explains what we have seen */

/* A place in the scanned angles where a target may be hit. */
typedef struct { Shot s; int tgt; double width; } Cand;

/* Find candidates among n scanned paths, with signed distances d at times t. */
static int findCands(const double* d, const double* t, int n, int tgt, double v, double wait, Cand* cand, int max)
{
   int nc = 0;
   double step = 360.0 / n;
   for(int i = 0; i < n && nc < max; ++i)
   {
      int j = (i + 1) % n, h = (i + n - 1) % n;
      double di = fabs(d[i]), dj = fabs(d[j]), angle, time, width;
      if(d[i] * d[j] < 0 && di + dj < BRACKET_DIST && fabs(t[i] - t[j]) < 5 + 0.2 * t[i])
      {
         /* passed on different sides */
         angle = (i + di / (di + dj)) * step;
         time = t[i] + (t[j] - t[i]) * di / (di + dj);
         width = 0.3 * step;
      }
      else if(di < COARSE_DIST && di <= dj && di <= fabs(d[h]) && d[i] * d[h] >= 0)
      {
         angle = i * step;
         time = t[i];
         width = step;
      }
      else continue;
      cand[nc++] = (Cand){{learnScore(tgt, wait, v, time / FPS), angle, v, time}, tgt, width};
   }
   return nc;
}

/*
 * Of all shots at the ng targets in goal[], find the best one, given our energy
 * and what we have learned about the targets, see learnScore(). If picky, only
 * those worth their energy count.
 * Returns 2 = found, 1 = found, but only as accurate as our incomplete map,
 * 0 = nothing, -1 = situation changed.
 *
 * We look for good scores first, starting with the most promising speeds. Once
 * there is a solution, only better ones matter, which leaves few and short
 * flights to compute.
 */
static int solve(const int* goal, int ng, double have, int picky, int* tgt, Shot* out)
{
   enum { V_MIN = 4, V_MAX = 50, FINE_ANGLES = 3600, PASSES = 5, MAX_CANDS = 2000 };
   static double d[MAX_PLAYERS][FINE_ANGLES], t[MAX_PLAYERS][FINE_ANGLES];
   static Cand cand[MAX_CANDS];
   double x[LANES], y[LANES], a[LANES], dd[MAX_PLAYERS * LANES], tt[MAX_PLAYERS * LANES];
   double wait[V_MAX + 1], est[V_MAX + 1], dir[MAX_PLAYERS], dist[MAX_PLAYERS], start = now(), done = 0;
   int order[V_MAX + 1], nv = 0, found = 0;
   World w = world;
   unsigned aim0 = aimGen, gen0 = posGens;

   EACH { x[l] = w.pos[w.self].x; y[l] = w.pos[w.self].y; }
   learnPlan(goal, ng, w.self, have, start);
   for(int g = 0; g < ng; ++g)
   {
      double dx = w.pos[goal[g]].x - x[0], dy = w.pos[goal[g]].y - y[0];
      dist[g] = hypot(dx, dy);
      dir[g] = atan2(-dy, dx) * 180 / M_PI;
   }
   for(int v = V_MIN; v <= V_MAX; ++v)
   {
      wait[v] = fmax(0, v - have) / ENERGY_RATE;
      est[v] = 1e9;
      for(int g = 0; g < ng; ++g)
         est[v] = fmin(est[v], learnScore(goal[g], wait[v], v, dist[g] / v / FPS));
      int k = nv++;
      for(; k > 0 && est[order[k - 1]] > est[v]; --k) order[k] = order[k - 1];
      order[k] = v;
   }

   for(int pass = 0; pass < PASSES && found < 2; ++pass)
   {
      int fine = pass == PASSES - 1;   /* the last resort */
      int n = fine ? FINE_ANGLES : SCAN_ANGLES;
      double horizon = pass < PASSES - 2 ? (est[order[0]] + 0.2) * (1.3 + pass * pass) : 1e9, limit = horizon;
      if(picky)
      {
         limit = fmin(limit, LEARN_HOLD_FIRE);
         if(fine || est[order[0]] >= limit) break;
      }
      /* only a good map can turn a guess into something better */
      if(found && (!mapGood || fine)) break;
      if(fine) done = 0;
      for(int o = 0; o < nv; ++o)
      {
         int v = order[o], nc = 0, near[MAX_PLAYERS], nn = 0;
         double frames = 0;
         if(fine && v % 2) continue;
         for(int g = 0; g < ng; ++g)
         {
            double f = fmin(MAX_FRAMES, learnFlight(goal[g], wait[v], v, limit) * FPS);
            /* gravity makes missiles faster, but not by that much on average */
            if(f < dist[g] / (1.5 * v + 5)) continue;
            near[nn++] = g;
            frames = fmax(frames, f);
         }
         if(!nn) continue;
         int pids[MAX_PLAYERS];
         for(int k = 0; k < nn; ++k) pids[k] = goal[near[k]];
         if(found == 1 && now() - start > 0.3) return 1;
         for(int i = 0; i < n; i += LANES)
         {
            if(i % (8 * LANES) == 0)
            {
               pump();
               if(aimGen != aim0 || posGens != gen0) return -1;
            }
            EACH a[l] = (i + l) * 360.0 / n;
            int skip = pass == 0;
            for(int k = 0; k < nn && skip; ++k)
               skip = fabs(remainder(a[LANES / 2] - dir[near[k]], 360)) > DIRECT_ANGLE;
            if(skip)
            {
               for(int k = 0; k < nn; ++k) EACH { d[k][i + l] = 1e9; t[k][i + l] = 0; }
               continue;
            }
            flyCoarse(&w, x, y, pids, nn, a, v, COARSE_STEPS, frames, dd, tt);
            for(int k = 0; k < nn; ++k)
            {
               memcpy(d[k] + i, dd + k * LANES, sizeof(double) * LANES);
               memcpy(t[k] + i, tt + k * LANES, sizeof(double) * LANES);
            }
         }
         for(int k = 0; k < nn; ++k)
            nc += findCands(d[k], t[k], n, pids[k], v, wait[v], cand + nc, MAX_CANDS - nc);
         qsort(cand, nc, sizeof *cand, byScore);
         for(int i = 0; i < nc && cand[i].s.score < limit; ++i)
         {
            Shot* s = &cand[i].s;
            int g = cand[i].tgt;
            if(s->score < done - 0.1) continue;      /* tried in an earlier pass */
            pump();
            if(aimGen != aim0 || posGens != gen0) return -1;
            if(refine(&w, g, s, cand[i].width) && verify(&w, g, s, GOOD_MISS, fine ? 2.5 : 1.0))
            {
               s->score = learnScore(g, wait[v], v, s->time / FPS);
               int sure = isSure(g, s);
               if(sure ? found < 2 || s->score < out->score : !found)
               {
                  *out = *s;
                  *tgt = g;
               }
               found = sure ? 2 : found ? found : 1;
               /* a guess does not end the search if there may be better */
               if(sure || !mapGood) limit = fmin(limit, s->score * WORTHWHILE);
            }
            if(found == 1 && now() - start > 0.3) return 1;
         }
      }
      if(pass > 0) done = horizon;     /* the first pass has skipped angles */
   }
   return found;
}

/* ==================================================== map estimation ==== */

/*
 * Worker processes search for maps in the background, each with the data known
 * when it was started. We keep a few of the latest results. The best one is
 * used for aiming; a shot is only trusted if the other good ones agree.
 */
#define MAX_WORKERS 4
#define POOL        6
#define GOOD_MAP    5.0     /* misfit of a usable map */
#define WORK_TIME   5.0

static struct { pid_t pid; int fd; } worker[MAX_WORKERS];
static int nWorkers;
static unsigned workerCount;
static Map pool[POOL];
static double poolMisfit[POOL];
static int nPool;
static World rival[POOL + 2];  /* alternative maps a trusted shot must hit in */
static int nRival;
static int framesFitted;

static void toWorld(const Map* m, World* w)
{
   *w = world;
   w->n = m->n;
   for(int i = 0; i < m->n; ++i)
   {
      w->x[i] = m->x[i];
      w->y[i] = m->y[i];
      w->r[i] = m->r[i];
      w->m[i] = m->r[i] * m->r[i] * m->r[i] / 10;
   }
}

static void stopWorkers(void)
{
   for(int i = 0; i < MAX_WORKERS; ++i)
   {
      if(!worker[i].pid) continue;
      kill(worker[i].pid, SIGKILL);
      waitpid(worker[i].pid, NULL, 0);
      close(worker[i].fd);
      worker[i].pid = 0;
   }
}

static void startWorker(int i)
{
   int fd[2];
   int fresh = nPool == 0 || (!mapGood && workerCount % 2) || workerCount % 6 == 0;
   ++workerCount;
   if(pipe(fd) < 0) return;
   pid_t parent = getpid(), pid = fork();
   if(pid < 0)
   {
      close(fd[0]);
      close(fd[1]);
      return;
   }
   if(pid == 0)
   {
      signal(SIGPIPE, SIG_DFL);
      alarm(120);              /* never outlive a crashed parent for long */
      close(fd[0]);
      if(nice(5) < 0) {}
      srand(time(NULL) * 31 + workerCount * 7919 + parent);
      mapFit(fresh, WORK_TIME);
      ssize_t n = write(fd[1], mapGet(), sizeof(Map));
      _exit(n != sizeof(Map));
   }
   close(fd[1]);
   worker[i].pid = pid;
   worker[i].fd = fd[0];
}

static void mapForget(void)
{
   stopWorkers();
   mapReset();
   viewClear();
   nPool = nRival = mapGood = framesFitted = 0;
   world.n = 0;
   rangingPause = 0;
   probes = rangingShots = 0;
}

static void worldChanged(void);

/* Rank the maps against all current data and use the best one. */
static void chooseMap(void)
{
   int wasGood = mapGood;
   for(int i = 0; i < nPool; ++i) poolMisfit[i] = mapMisfit(&pool[i]);
   for(int i = 1; i < nPool; ++i)
      for(int j = i; j > 0 && poolMisfit[j] < poolMisfit[j - 1]; --j)
      {
         Map m = pool[j]; pool[j] = pool[j - 1]; pool[j - 1] = m;
         double d = poolMisfit[j]; poolMisfit[j] = poolMisfit[j - 1]; poolMisfit[j - 1] = d;
      }
   mapSet(&pool[0]);
   toWorld(&pool[0], &world);
   mapGood = poolMisfit[0] < GOOD_MAP;
   nRival = 0;
   for(int i = 1; i < nPool; ++i)
      if(poolMisfit[i] < 1.5 * poolMisfit[0] + 1.5) toWorld(&pool[i], &rival[nRival++]);
   if(nRival < 2) mapGood = 0; /* not enough to compare with yet */
   for(int i = 0; i < 2; ++i)
   {
      Map m;
      mapSample(&m);
      toWorld(&m, &rival[nRival++]);
   }
   if(mapGood != wasGood)
      say(mapGood ? "map worked out: %d planets (misfit %.2f)"
                  : "map with %d planets needs correction (misfit %.2f)", world.n, poolMisfit[0]);
   worldChanged();
}

static void tendWorkers(void)
{
   if(havePlanets || !mapFrames()) return;
   int changed = 0;
   for(int i = 0; i < nWorkers; ++i)
   {
      if(worker[i].pid)
      {
         struct pollfd p = {worker[i].fd, POLLIN, 0};
         if(poll(&p, 1, 0) <= 0) continue;
         Map m;
         ssize_t n = read(worker[i].fd, &m, sizeof m);
         close(worker[i].fd);
         waitpid(worker[i].pid, NULL, 0);
         worker[i].pid = 0;
         if(n == sizeof m)
         {
            /* the pool is sorted: replace the worst */
            pool[nPool < POOL ? nPool++ : POOL - 1] = m;
            changed = 1;
         }
      }
      /* once the map is good, only new data makes more work useful */
      if(!mapGood || nPool < POOL || mapFrames() != framesFitted)
      {
         framesFitted = mapFrames();
         startWorker(i);
      }
   }
   if(changed) chooseMap();
}

/* Is a shot accurate, whichever of the plausible maps is right? */
static int isSure(int tgt, const Shot* s)
{
   if(havePlanets) return 1;
   if(!mapGood) return 0;
   for(int i = 0; i < nRival; ++i)
   {
      World* w = &rival[i];
      memcpy(w->known, world.known, sizeof w->known);
      memcpy(w->pos, world.pos, sizeof w->pos);
      w->self = world.self;
      if(fly(w, w->pos[w->self], tgt, s->angle, s->v, SEGMENT_STEPS, s->time * 1.1 + 5, NULL) > 2.0) return 0;
   }
   return 1;
}

/* =========================================================== network ==== */

static void connectTo(const char* host, const char* port)
{
   struct addrinfo hints = {0}, *ai, *p;
   int rv, err = 0, one = 1;
   hints.ai_socktype = SOCK_STREAM;
   if((rv = getaddrinfo(host, port, &hints, &ai)) != 0)
      die("cannot resolve %s: %s", host, gai_strerror(rv));
   for(p = ai; p; p = p->ai_next)
   {
      sock = socket(p->ai_family, p->ai_socktype, p->ai_protocol);
      if(sock < 0) { err = errno; continue; }
      if(connect(sock, p->ai_addr, p->ai_addrlen) == 0) break;
      err = errno;
      close(sock);
   }
   if(!p) die("cannot connect to %s port %s: %s", host, port, strerror(err));
   freeaddrinfo(ai);
   setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
}

/*
 * The server drops remote clients that send too much: 512 bytes of credit,
 * refilled by 1 every 3 frames. Track that and hold back when low. In busy
 * games this is what limits our rate of fire, so every byte counts.
 */
static int canSend(size_t len)
{
   double t = now();
   budget = fmin(512, budget + (t - budgetTime) * fps / 3 * 0.96);
   budgetTime = t;
   return budget - len > 64;
}

static void sendStr(const char* s)
{
   size_t len = strlen(s);
   budget -= len;
   lastSend = now();
   while(len)
   {
      ssize_t n = send(sock, s, len, MSG_NOSIGNAL);
      if(n < 0 && errno == EINTR) continue;
      if(n <= 0) die("send: %s", strerror(errno));
      s += n;
      len -= n;
   }
}

static void askEnergy(void)
{
   double t = now();
   if((energyAsked && t - energyAsked < 1) || !canSend(2)) return;
   sendStr("u\n");
   energyAsked = t;
}

/* What we should have by now. The server's answers may be a bit old. */
static double energyNow(void)
{
   return fmin(ENERGY_LIMIT, energy + (now() - energyTime) * ENERGY_RATE);
}

static void setEnergy(double e)
{
   energy = e;
   energyTime = now();
}

static uint32_t u32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
static double   f32(const uint8_t* p) { float v;    memcpy(&v, p, 4); return v; }
static double   f64(const uint8_t* p) { double v;   memcpy(&v, p, 8); return v; }

static void updateBounds(void)
{
   /* Everything seen lies on the battlefield, whatever its aspect ratio. */
   double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
   for(int i = 0; i < world.n; ++i)
   {
      x0 = fmin(x0, world.x[i]); x1 = fmax(x1, world.x[i]);
      y0 = fmin(y0, world.y[i]); y1 = fmax(y1, world.y[i]);
   }
   for(int i = 0; i < MAX_PLAYERS; ++i)
   {
      if(!world.known[i]) continue;
      x0 = fmin(x0, world.pos[i].x); x1 = fmax(x1, world.pos[i].x);
      y0 = fmin(y0, world.pos[i].y); y1 = fmax(y1, world.pos[i].y);
   }
   world.x0 = x0 - BOUNDS_MARGIN; world.x1 = x1 + BOUNDS_MARGIN;
   world.y0 = y0 - BOUNDS_MARGIN; world.y1 = y1 + BOUNDS_MARGIN;
}

static void worldChanged(void)
{
   ++worldGen;
   worldTime = now();
   updateBounds();
   for(int i = 0; i < MAX_PLAYERS; ++i) target[i].failed = 0;
}

/* We or the planets moved: all computed shots are void, as is one that was
 * sent but not launched yet (its target is simply still due a shot). */
static void aimChanged(void)
{
   ++aimGen;
   pending.used = 0;
   for(int i = 0; i < MAX_PLAYERS; ++i) target[i].solved = 0;
}

static double roundTime = -1e9;
static struct { int pid; Vec at; double time; } lastFin = {-1, {0, 0}, 0}; /* the last shot that ended */

/* no shots end while the server shows the scores between two rounds */
static int playing(void) { return now() - lastFin.time < 3.0; }

/* the rest of the players follow within the same frame */
static int freshRound(void) { return now() - roundTime < 1.0; }

static int score[2][MAX_PLAYERS]; /* kills and deaths in this round, as we saw them */
static void sayScore(void)
{
   for(int i = 0; i < MAX_PLAYERS; ++i)
      if(score[0][i] || score[1][i])
         say("score: player %d%s %d:%d", i, i == world.self ? " (us)" : "", score[0][i], score[1][i]);
}

static volatile sig_atomic_t stopping;
static void onStop(int sig) { (void)sig; stopping = 1; }

static void newRound(void)
{
   sayScore();
   memset(score, 0, sizeof score);
   roundTime = now();
   say("new round, new map");
   mapForget();
   learnRound();
   memset(threat, 0, sizeof threat);
   serverV = -1;               /* reset by the server */
   for(int i = 0; i < MAX_PLAYERS; ++i) target[i].shot = 0;
   memset(inflight, 0, sizeof inflight);
}

static void onPlayerPos(int pid, double x, double y)
{
   if(!havePlanets)
   {
      /* A player who gets killed is announced right after the debris or the
       * shot's end. A known player who moves without that is in a new round. */
      static int lastPid = -1;
      if(world.known[pid] && lastMsg != MSG_SHOTBEGIN && lastMsg != MSG_SHOTFIN && !freshRound())
      {
         newRound();
         if(lastMsg == MSG_PLAYERPOS && lastPid >= 0)
            mapAddFree(world.pos[lastPid].x, world.pos[lastPid].y);
      }
      lastPid = pid;
      mapAddFree(x, y);
   }
   if(world.known[pid])
   {
      /* The shot that kills a player is the last one to end before it moves.
       * Else it is a new round; no shots end in the break before that. */
      Vec p = world.pos[pid];
      if(lastFin.pid >= 0 && hypot(lastFin.at.x - p.x, lastFin.at.y - p.y) < PLAYER_SIZE + 1)
      {
         learnDeath(pid, lastFin.pid, world.self, now());
         ++score[1][pid];
         if(lastFin.pid != pid) ++score[0][lastFin.pid];
         if(pid == world.self) for(int i = 0; i < 64; ++i) ++inflight[i].deaths;
      }
      else learnMoved(pid, world.self, lastFin.time);
   }
   int byWhom = lastFin.pid;
   lastFin.pid = -1;
   learnSpawn(pid, now());
   world.known[pid] = 1;
   world.pos[pid] = (Vec){x, y};
   if(pid == world.self)
   {
      say("we are at (%.0f, %.0f)", x, y);
      if(selfSent) say(byWhom == world.self ? "that was us" : "somebody was faster than we");
      selfSent = 0;
      setEnergy(startEnergy);
      energyVague = startEnergy < 0;
      energyAsked = 0;
      sinceStart = 1;
      aimChanged();
   }
   else
   {
      say("player %d is at (%.0f, %.0f)", pid, x, y);
      target[pid].shot = target[pid].solved = 0;
      ++target[pid].posGen;
      ++posGens;
   }
   worldChanged();
}

static void onPlanets(const uint8_t* p, int n)
{
   havePlanets = 1;
   mapForget();
   world.n = n;
   for(int i = 0; i < n; ++i, p += 32)
   {
      world.x[i] = f64(p);
      world.y[i] = f64(p + 8);
      world.r[i] = f64(p + 16);
      world.m[i] = f64(p + 24);
   }
   say("new map with %d planets", n);
   learnRound();
   memset(threat, 0, sizeof threat);
   serverV = -1;
   roundTime = now();
   /* A new round moves everybody, and some of the new positions arrive before
    * the planets do: everyone is due a shot again. */
   for(int i = 0; i < MAX_PLAYERS; ++i) target[i].shot = 0;
   memset(inflight, 0, sizeof inflight);
   aimChanged();
   worldChanged();
}

static void onShotBegin(int pid, double angle, double v)
{
   learnShot(pid, v, now());
   if(world.known[pid]) viewShotBegin(pid, angle, v, world.pos[pid].x, world.pos[pid].y);
   if(pid != world.self)
   {
      for(int i = 0; i < 256; ++i)
         if(threat[i].used && threat[i].pid == pid) ++threat[i].begun;
      if(world.known[pid])
         threat[threatNext++ % 256] = (Threat){1, pid, angle, v, now(), world.pos[pid], 0, worldGen - 1, 0};
      return;
   }
   /* (our debris is announced before our new position, where we start afresh) */
   if(energy >= 0) setEnergy(energyNow() - v);
   sinceStart = 0;
   for(int i = 0; i < 64; ++i) ++inflight[i].begun;
   /* debris of our own wreck is reported as our shots too, hence the compare */
   if(!pending.used || angle != pending.angle) return;
   if(v != pending.v)
   {
      serverV = -1;            /* should not happen; try again */
      pending.used = 0;
      energyVague = 1;
      return;
   }
   if(target[pending.pid].posGen == pending.posGen) target[pending.pid].shot = 1;
   if(!pending.sure) ++nRanging, ++rangingShots;
   /* accurate shots arrive on time */
   pending.due = now() + (pending.sure ? pending.flight * 1.1 + 0.4 : pending.flight * 1.25 + 1.0);
   pending.begun = pending.deaths = 0;
   pending.launched = now();
   inflight[inflightNext++ % 64] = pending;
   pending.used = 0;
   for(int i = 0; i < MAX_PLAYERS; ++i) target[i].solved = 0;
   ++nFired;
}

static void onShotFin(int pid, double angle, double v, int n, double x, double y)
{
   lastFin.pid = pid;
   lastFin.at = (Vec){x, y};
   lastFin.time = now();
   if(pid != world.self)
   {
      for(int i = 0; i < 256; ++i)
         if(threat[i].used && threat[i].pid == pid && threat[i].angle == angle && threat[i].v == v)
         {
            threat[i].used = 0;
            break;
         }
      return;
   }
   for(int i = 0; i < 64; ++i)
   {
      Fired* f = &inflight[i];
      if(!f->used || f->angle != angle || f->v != v) continue;
      if(f->used == 2)
      {
         /* it was not lost at all, so there are more slots than we thought */
         f->used = 0;
         --nLost;
         if(f->begun >= slots) slots = f->begun + 1;
         return;
      }
      int hit = hypot(x - f->at.x, y - f->at.y) < PLAYER_SIZE + 1;
      f->used = 0;
      learnFate(f->deaths, 0);
      if(n > 60) fps += 0.2 * (fmin(60, (n - 1) / (now() - f->launched)) - fps); /* one point per frame */
      /* The server reports a shot's end before the new position of its victim,
       * so if the target has moved already, somebody else got it first. */
      int late = !hit && target[f->pid].posGen != f->posGen;
      if(!f->sure)
      {
         if(hit) ++nRangingHit;
         say("ranging shot at player %d %s", f->pid,
             hit ? "hit" : late ? "came too late, target was gone" : "missed");
      }
      else
      {
         ++*(hit ? &nHit : late ? &nLate : &nMiss);
         say("shot at player %d %s", f->pid,
             hit ? "hit" : late ? "came too late, target was gone" : "MISSED");
      }
      say("   [accurate shots: %d hit, %d too late, %d missed; ranging shots: %d, %d hit]",
          nHit, nLate, nMiss, nRanging, nRangingHit);
      if(hit) energyVague = 1, sinceStart = 0;
      if(!hit && !late && !havePlanets)
      {
         /* The map was not good enough. Its correction takes a moment, then
          * the target is still due an accurate shot. */
         target[f->pid].shot = 0;
         target[f->pid].solved = 0;
         rangingPause = now() + 1.5;
      }
      return;
   }
}

/*
 * The server keeps a limited number of missiles per player and silently reuses
 * their slots. When we die, our debris takes up slots, so dying repeatedly
 * deletes our shots in mid-flight. Such a shot never arrives and is never
 * reported as finished; its target is due a new one. We know the number of
 * slots, unless there are more than usual (then such shots do arrive), and
 * count the missiles launched. In any case we notice when a shot is overdue.
 */
static void findLostShots(void)
{
   for(int i = 0; i < 64; ++i)
   {
      Fired* f = &inflight[i];
      if(f->used != 1 || !f->begun || (f->begun < slots && now() < f->due)) continue;
      f->used = 2;
      ++nLost;
      if(f->sure && playing()) learnFate(f->deaths, 1);
      if(target[f->pid].posGen != f->posGen) continue;
      target[f->pid].shot = 0;
      say("shot at player %d was deleted by the server, replacing it  [%d lost]", f->pid, nLost);
   }
}

/* Handle one message; returns its size, or 0 if it is still incomplete. */
static size_t message(const uint8_t* p, size_t len)
{
   if(len < 8) return 0;
   uint32_t id = u32(p), pid = u32(p + 4), n;
   size_t size;

   if(id == MSG_PLANETPOS)
   {
      n = pid;                 /* this message has a count instead of a player */
      if(n > MAX_PLANETS) die("protocol error: %u planets", n);
      if(len < 12) return 0;
      if(u32(p + 8) != 32) die("protocol error: unexpected planet size %u", u32(p + 8));
      size = 12 + n * 32;
      if(len < size) return 0;
      onPlanets(p + 12, n);
      return size;
   }
   if(pid >= MAX_PLAYERS) die("protocol error: message %u for player %u", id, pid);

   switch(id)
   {
      case MSG_OWNID:
         world.self = pid;
         say("joined as player %u", pid);
         return 8;
      case MSG_PLAYERLEAVE:
         say("player %u left", pid);
         world.known[pid] = 0;
         learnLeave(pid);
         ++target[pid].posGen;
         ++posGens;
         target[pid].shot = target[pid].solved = 0;
         worldChanged();
         return 8;
      case MSG_PLAYERPOS:
         if(len < 16) return 0;
         onPlayerPos(pid, f32(p + 8), f32(p + 12));
         return 16;
      case MSG_SHOTBEGIN:
         if(len < 24) return 0;
         onShotBegin(pid, f64(p + 8), f64(p + 16));
         return 24;
      case MSG_SHOTFIN:
         if(len < 28) return 0;
         n = u32(p + 24);
         if(n < 1 || n > 100000) die("protocol error: shot with %u points", n);
         size = 28 + (size_t)n * 8;
         if(len < size) return 0;
         if(!havePlanets)
         {
            float* xy = malloc(n * 8);
            if(!xy) die("out of memory");
            memcpy(xy, p + 28, n * 8);
            mapAddPath(xy, n);
            free(xy);
         }
         viewShotFin(pid, f64(p + 8), f64(p + 16), p + 28, n);
         onShotFin(pid, f64(p + 8), f64(p + 16), n, f32(p + size - 8), f32(p + size - 4));
         return size;
      case MSG_GAMEMODE:
         return len < 12 ? 0 : 12;
      case MSG_OWN_ENERGY:
         if(len < 16) return 0;
         setEnergy(f64(p + 8));
         if(energyAsked && sinceStart && startEnergy < 0) startEnergy = energy;
         energyAsked = 0;
         energyVague = 0;
         return 16;
      default:
         die("protocol error: unknown message %u", id);
   }
   return 0;
}

static void updateView(void)
{
   ViewState s;
   memset(&s, 0, sizeof s);
   s.gen = worldGen;
   s.n = world.n;
   memcpy(s.x, world.x, sizeof s.x);
   memcpy(s.y, world.y, sizeof s.y);
   memcpy(s.r, world.r, sizeof s.r);
   memcpy(s.m, world.m, sizeof s.m);
   s.mapGiven = havePlanets;
   s.mapGood = mapGood;
   s.misfit = nPool ? poolMisfit[0] : -1;
   s.joined = synced;
   s.self = world.self;
   for(int i = 0; i < MAX_PLAYERS; ++i)
   {
      const Target* t = &target[i];
      s.known[i] = world.known[i];
      s.px[i] = world.pos[i].x;
      s.py[i] = world.pos[i].y;
      s.state[i] = t->shot ? VIEW_FIRED : t->failed ? VIEW_NOWAY
                 : t->solved && t->sure ? VIEW_AIMED : VIEW_AIMING;
   }
   s.energy = energy;
   s.hit = nHit;
   s.late = nLate;
   s.miss = nMiss;
   s.lost = nLost;
   s.ranging = nRanging;
   s.rangingHit = nRangingHit;
   viewUpdate(&s);
}

/* Read and handle everything the server has sent; never blocks. */
static void receive(void)
{
   for(;;)
   {
      if(incap - inlen < 65536)
      {
         incap = incap * 2 + 131072;
         if(!(inbuf = realloc(inbuf, incap))) die("out of memory");
      }
      ssize_t n = recv(sock, inbuf + inlen, incap - inlen, MSG_DONTWAIT);
      if(n < 0 && errno == EINTR) continue;
      if(n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
      if(n < 0) die("connection lost: %s", strerror(errno));
      if(n == 0)
         die(synced ? "the server closed the connection"
                    : "the server refused the connection (full, already connected from this "
                      "address, or reconnected within 10 s)");
      inlen += n;

      size_t used = 0, m;
      if(!synced)
      {
         /* Skip the telnet greeting. Binary data starts with MSG_OWNID, and
          * a byte of value 1 does not occur in the text. */
         uint8_t* start = memchr(inbuf, MSG_OWNID, inlen);
         used = start ? (size_t)(start - inbuf) : inlen;
         synced = start != NULL;
      }
      if(synced)
         while((m = message(inbuf + used, inlen - used)) > 0)
         {
            lastMsg = u32(inbuf + used);
            used += m;
         }
      memmove(inbuf, inbuf + used, inlen - used);
      inlen -= used;
   }
}

/* Keep up with the outside world; to be called often, also while aiming. */
static void pump(void)
{
   receive();
   if(viewing) updateView();
}

/* ============================================================ gunner ==== */

/* Tell the user from time to time what we have learned. */
static void report(void)
{
   static double last;
   if(!last) last = now();
   if(now() - last < 30 || !playing()) return;
   last = now();
   for(int i = 0; i < MAX_PLAYERS; ++i)
   {
      double life, worth, known;
      if(!world.known[i]) continue;
      learnSummary(i, last, &life, &worth, &known);
      if(i == world.self) say("learned: we live for %.1f s (%.0f%% observed)", life, 100 * known);
      else say("learned: others need %.1f s to kill player %d (%.0f%% observed), who is worth %.1f",
               life, i, 100 * known, worth);
   }
   say("learned: the server runs at %.0f fps", fps);
}

/*
 * A shot that is meant to tell us more about the map. The very first one goes
 * straight at the target; later ones go wherever we expect a long flight, as
 * short ones teach little (and would only be repeated).
 */
static int probe(int tgt, Shot* s)
{
   Vec a = world.pos[world.self], b = world.pos[tgt];
   s->v = 8;
   s->angle = atan2(a.y - b.y, b.x - a.x) * 180 / M_PI;
   s->time = 0;
   for(int i = 0; i < 30 && probes; ++i)
   {
      double angle = rand() % 360, v = 7 + rand() % 4;
      fly(&world, a, tgt, angle, v, COARSE_STEPS, MAX_FRAMES, NULL);
      if(flownFrames > s->time) *s = (Shot){0, angle, v, flownFrames};
   }
   ++probes;
   s->time = MAX_FRAMES;       /* the prediction is not reliable */
   s->score = s->v;
   return 1;
}

/* Returns 0 if it could not be sent. */
static int shootSelf(const char* why)
{
   char cmd[64];
   int len = selfShot.v == serverV ? 0 : snprintf(cmd, sizeof cmd, "v %s\n", selfShot.vText);
   snprintf(cmd + len, sizeof cmd - len, "%s\n", selfShot.angleText);
   if(!canSend(strlen(cmd))) return 0;
   sendStr(cmd);
   serverV = selfShot.v;
   pending.used = 0;
   selfSent = now();
   say("%s, shooting ourselves", why);
   return 1;
}

/* Starting afresh gives more energy than waiting for it. But our debris takes
 * missile slots, so we wait if it would delete a shot which is still under way. */
static void refill(void)
{
   if(selfSent && now() - selfSent < 1.0) return;
   if(pending.used || energyVague || energy < 0 || !(havePlanets || mapGood) || !playing()) return;
   if(energyNow() >= REFILL_BELOW || startEnergy < REFILL_BELOW + 5) return;
   int foes = 0;
   for(int i = 0; i < MAX_PLAYERS; ++i) foes += world.known[i] && i != world.self;
   if(!foes || foes > SELF_MAX_FOES) return;
   for(int i = 0; i < 64; ++i)
      if(inflight[i].used == 1 && now() < inflight[i].launched + inflight[i].flight + 0.1
         && inflight[i].begun + 1 + DEBRIS >= slots) return;
   canSend(0);                 /* update the allowance */
   if(budget < REFILL_BUDGET) return;
   if(selfShot.gen != worldGen) aimAtSelf();
   if(selfShot.ok && energyNow() >= selfShot.v) shootSelf("low on energy");
}

static void act(void)
{
   if(!synced || !world.known[world.self]) return;
   if(now() - lastSend > 60 && canSend(2)) sendStr("u\n"); /* idle clients get kicked */
   findLostShots();
   report();

   /* Are we about to be hit? Then we do it ourselves, just in time. */
   double hit = 0, spare = 0;
   int doomed = 0;
#ifndef NO_DODGE
   if(selfSent && now() - selfSent < 1.0) return;
   int foes = 0;
   for(int i = 0; i < MAX_PLAYERS; ++i) foes += world.known[i] && i != world.self;
   if(foes <= SELF_MAX_FOES && (havePlanets || mapGood) && energy >= 0 && (hit = nextHit()))
   {
      if(selfShot.gen != worldGen) aimAtSelf();
      spare = hit - now() - selfShot.time - SELF_MARGIN;
      /* (if it is too late for that, carry on as usual) */
      doomed = selfShot.ok && spare > -SELF_MARGIN / 2;
      if(doomed && spare <= 0 && energyNow() >= selfShot.v)
      {
         shootSelf("about to be hit");
         return;
      }
   }
#endif
   if(!doomed)
   {
      refill();
      if(selfSent && now() - selfSent < 1.0) return;
   }
   if(pending.used) return;               /* the server holds one shot at a time */
   if(energyVague) askEnergy();           /* the answer arrives while we aim */
   if(freshRound() && now() - worldTime < 0.02) return; /* let bursts settle */

   /* what to aim at depends on our energy (but do not wait forever) */
   if(energy < 0 && now() - energyAsked < 0.2) return;

   int ranging = -1, goal[MAX_PLAYERS], ng = 0, best = -1;
   for(int i = 0; i < 64; ++i) ranging += inflight[i].used == 1 && !inflight[i].sure;
   ranging = ranging > 0;      /* at most two ranging shots at a time */
   for(int i = 0; i < MAX_PLAYERS; ++i)
   {
      Target* t = &target[i];
      if(!world.known[i] || i == world.self || t->shot || t->failed) continue;
      /* somebody moved, possibly into the line of fire, or a better chance */
      if(t->solvedGen != worldGen) t->solved = 0;
      if(t->solved) best = i;
      goal[ng++] = i;
   }
   if(!ng) return;
   static double holdUntil;    /* no shot is worthwhile for now */
   static unsigned holdGen;
   int picky = (havePlanets || mapGood) && energy >= 0;
   if(picky && now() < holdUntil && holdGen == worldGen) return;
   if(best < 0)
   {
      unsigned gen = worldGen;
      double start = now();
      Shot s;
      int r, blind = !havePlanets && !mapGood;
      /* fire few ranging shots at a time, and learn from each */
      if(blind && (ranging || start < rangingPause)) return;
      if(blind && (mapFrames() <= 100 || rangingShots % 3 == 0)) r = probe(best = goal[0], &s);
      /* while the map is incomplete, slow shots teach us more */
      else r = solve(goal, ng, blind || energy < 0 ? 0 : energyNow(), picky, &best, &s);
      if(r < 0) return;
      if(r == 0 && picky)
      {
         holdUntil = now() + HOLD_TIME;
         holdGen = gen;
         return;
      }
      if(r == 0)
      {
         for(int i = 0; i < ng; ++i)
         {
            say("no way to hit player %d from here", goal[i]);
            target[goal[i]].failed = 1;
         }
         return;
      }
      target[best].digits = shorten(best, &s, r == 2);
      target[best].sol = s;
      target[best].solved = 1;
      target[best].solvedGen = gen;
      target[best].sure = r == 2;
      if(r == 2) say("aimed at player %d: angle %.4f, velocity %.0f, flight %.1f s (computed in %.3f s)",
          best, s.angle, s.v, s.time / FPS, now() - start);
      if(gen != worldGen) return;
   }
   if(!target[best].sure && (ranging || now() < rangingPause)) return;

   Shot* s = &target[best].sol;
   /* keep enough to shoot ourselves in time */
   if(doomed && energy >= 0 && energyNow() - s->v + ENERGY_RATE * fmax(0, spare) < selfShot.v) return;
   if(energy < 0 || energyNow() < s->v)
   {
      /* Not enough energy, or unknown: wait, but keep checking. */
      if(energy < 0 || now() - energyTime > 3) askEnergy();
      return;
   }

   char cmd[64];
   int len = s->v == serverV ? 0 : snprintf(cmd, sizeof cmd, "v %.0f\n", s->v);
   snprintf(cmd + len, sizeof cmd - len, "%.*f\n", target[best].digits, s->angle);
   if(!canSend(strlen(cmd))) return;
   /* remember the angle exactly as the server will parse it */
   pending = (Fired){1, best, target[best].posGen, atof(cmd + len), s->v,
                     world.pos[best], s->time / FPS, 0,
                     target[best].sure, 0, 0, 0};
   sendStr(cmd);
   serverV = s->v;
   say(target[best].sure ? "firing at player %d" : "firing a ranging shot at player %d", best);
}

int main(int argc, char** argv)
{
   const char* self = argv[0];
   if(argc > 1 && !strcmp(argv[1], "-w"))
   {
      viewing = 1;
      ++argv;
      --argc;
   }
   if(argc != 4)
   {
      fprintf(stderr, "Usage: %s [-w] <hostname> <port> <player name>\n"
                      "  -w  show the battlefield in a window\n", self);
      return 2;
   }
   const char* name = argv[3];
   if(!*name) die("the player name must not be empty");
   for(const char* c = name; *c; ++c)
      if(*c < 32 || *c > 126) die("the player name must be printable ASCII");
   if(strlen(name) > MAX_NAME)
      fprintf(stderr, "nwaim: the server cuts names to %d characters\n", MAX_NAME);

   if(viewing)
   {
      char title[256];
      snprintf(title, sizeof title, "nwaim: %.*s on %s", MAX_NAME, name, argv[1]);
      viewOpen(title);
   }

   srand(time(NULL) ^ getpid());
   nWorkers = sysconf(_SC_NPROCESSORS_ONLN) - 1;
   nWorkers = nWorkers < 1 ? 1 : nWorkers > MAX_WORKERS ? MAX_WORKERS : nWorkers;
   atexit(stopWorkers);

   connectTo(argv[1], argv[2]);
   budgetTime = now();

   char hello[64];
   snprintf(hello, sizeof hello, "n %.*s\nb 9\n", MAX_NAME, name);
   sendStr(hello);

   signal(SIGTERM, onStop);
   for(;;)
   {
      if(stopping) { sayScore(); return 0; }
      struct pollfd pfd = {sock, POLLIN, 0};
      poll(&pfd, 1, 2);
      pump();
      tendWorkers();
      act();
   }
}
