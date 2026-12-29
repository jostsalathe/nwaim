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
#define ENERGY_RATE    2.0     /* server default; only used to rank shots */
#define PLAYER_SIZE    4.0

/* ---- aiming parameters ---- */
#define BOUNDS_MARGIN  450.0   /* server voids shots 500 outside the battlefield */
#define MAX_FRAMES     900     /* longest flight considered (server limit: ~2000) */
#define COARSE_STEPS   3       /* integration steps per frame while scanning */
#define COARSE_DIST    80.0    /* a scanned path this close is worth refining */
#define REFINE_DIST    8.0     /* closer than that when zoomed in, or no hit */
#define GOOD_MISS      0.3     /* required distance from the target's centre */
#define START_ERROR    0.002   /* our position is only known as a float (~6e-5) */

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

typedef struct { double angle, v, time, score; } Shot;

typedef struct
{
   int shot;                   /* this position has had its shot */
   int solved, failed;
   int sure;                   /* the solution is accurate, not just a guess */
   unsigned solvedGen;         /* world generation the solution was checked in */
   unsigned posGen;            /* changes whenever this player moves */
   Shot sol;
} Target;

typedef struct
{
   int used, pid;
   unsigned posGen;            /* the target's posGen when we fired */
   double angle, v;
   Vec at;                     /* the target's position */
   double flight, due;         /* flight time in s; when it is overdue */
   int sure;                   /* not a ranging shot */
   int begun;                  /* our missiles launched since, debris included */
} Fired;

static World world;
static Target target[MAX_PLAYERS];
static int havePlanets;        /* the server told us */
static int lastMsg = -1;
static int probes, rangingShots; /* in this round */
static double rangingPause;    /* no ranging shots before this time */
static unsigned worldGen;      /* bumped on every change of the world */
static unsigned aimGen;        /* bumped when we or the planets move */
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
 * *frames is the time of the closest approach.
 */
static double fly(const World* w, Vec from, int tgt, double angle, double v, int steps, double* frames)
{
   double dt = 1.0 / steps, best = 1e9, bestT = 0;
   double x = from.x, y = from.y, ax, ay, nax, nay;
   double vx = v * cos(angle / 180.0 * M_PI);
   double vy = v * -sin(angle / 180.0 * M_PI);
   Vec goal = w->pos[tgt];
   int left = 0;

   gravity(w, x, y, &ax, &ay);
   flownFrames = 0;
   for(int i = 1; i <= MAX_FRAMES * steps; ++i)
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
#define EACH  for(int l = 0; l < LANES; ++l)

#define FLY_NAME flyCoarse
#define real     float
#define SQRT     sqrtf
#include "flymany.h"

#define FLY_NAME flyFine
#define real     double
#define SQRT     sqrt
#include "flymany.h"

/* Does the shot hit, even if our own position is slightly off? */
static int verify(const World* w, int tgt, Shot* s, double tolerance)
{
   static const Vec off[4] = {{START_ERROR, 0}, {-START_ERROR, 0}, {0, START_ERROR}, {0, -START_ERROR}};
   Vec me = w->pos[w->self];
   if(fly(w, me, tgt, s->angle, s->v, SEGMENT_STEPS, &s->time) > GOOD_MISS) return 0;
   for(int i = 0; i < 4; ++i)
   {
      Vec p = {me.x + off[i].x, me.y + off[i].y};
      if(fly(w, p, tgt, s->angle, s->v, SEGMENT_STEPS, NULL) > tolerance) return 0;
   }
   return 1;
}

/*
 * Zoom in on the best angle around a scanned candidate. Most candidates turn
 * out to pass the target at a distance; coarse flights are enough to see that.
 */
static int refine(const World* w, int tgt, Shot* s, double width)
{
   enum { COARSE_ROUNDS = 2 };
   double best = 1e9, x[LANES], y[LANES], a[LANES], d[LANES], t[LANES];
   double limit = fmin(MAX_FRAMES, s->time * 1.1 + 20);
   EACH { x[l] = w->pos[w->self].x; y[l] = w->pos[w->self].y; }
   for(int round = 0; round < 12; ++round)
   {
      int coarse = round < COARSE_ROUNDS;
      if(round == COARSE_ROUNDS)
      {
         if(best > REFINE_DIST) return 0;
         best = 1e9;           /* coarse distances are not comparable */
         width *= 4;           /* and their minimum is a bit off */
      }
      EACH a[l] = s->angle + width * (2 * l + 1 - LANES) / LANES;
      (coarse ? flyCoarse : flyFine)(w, x, y, tgt, a, s->v, coarse ? COARSE_STEPS : SEGMENT_STEPS, limit, d, t);
      EACH if(d[l] < best)
      {
         best = d[l];
         s->angle = a[l];
      }
      if(!coarse && best < GOOD_MISS / 10) return 1;
      if(round > COARSE_ROUNDS && best > REFINE_DIST) return 0;
      width *= 3.0 / LANES;
   }
   return best < GOOD_MISS;
}

static int byScore(const void* a, const void* b)
{
   double d = ((const Shot*)a)->score - ((const Shot*)b)->score;
   return (d > 0) - (d < 0);
}

static void pump(void);
static int isSure(int tgt, const Shot* s);
static int mapGood;            /* the best map explains what we have seen */

/*
 * Find the shot that hits soonest: cheap (energy takes time to recharge) and
 * with a short flight. Returns 2 = found, 1 = found, but only as accurate as
 * our incomplete map, 0 = nothing, -1 = situation changed.
 *
 * A shot's score is at least v / ENERGY_RATE, and grows with the flight. So we
 * look for good scores first, and once there is a solution, only for better
 * ones, which leaves few and short flights to compute.
 */
static int solve(int tgt, Shot* out)
{
   static const struct { double v0, v1, dv, horizon; int angles; double tolerance; } pass[] =
   {
      {4, 50, 1.0,  4,  720, 1.0},
      {4, 50, 1.0,  8,  720, 1.0},
      {4, 50, 1.0, 99,  720, 1.0},
      {6, 50, 2.0, 99, 3600, 2.5},
   };
   static double d[3600 + LANES], t[3600 + LANES];
   Shot cand[1800];
   int found = 0;
   double start = now(), done = 0;
   World w = world;
   unsigned aim0 = aimGen, pos0 = target[tgt].posGen;
   double x[LANES], y[LANES], a[LANES];
   EACH { x[l] = w.pos[w.self].x; y[l] = w.pos[w.self].y; }

   for(size_t k = 0; k < sizeof pass / sizeof *pass && found < 2; ++k)
   {
      /* only a good map can turn a guess into something better */
      if(found && (!mapGood || pass[k].angles != pass[0].angles)) break;
      int n = pass[k].angles;
      double step = 360.0 / n, limit = pass[k].horizon;   /* only better scores matter */
      if(n != pass[0].angles) done = 0;
      for(double v = pass[k].v0; v <= pass[k].v1 && v / ENERGY_RATE < limit; v += pass[k].dv)
      {
         if(found == 1 && now() - start > 0.3) return 1;
         double frames = fmin(MAX_FRAMES, (limit - v / ENERGY_RATE) * FPS);
         int nc = 0;
         for(int i = 0; i < n; i += LANES)
         {
            if(i % (8 * LANES) == 0)
            {
               pump();
               if(aimGen != aim0 || target[tgt].posGen != pos0) return -1;
            }
            EACH a[l] = (i + l) * step;
            flyCoarse(&w, x, y, tgt, a, v, COARSE_STEPS, frames, d + i, t + i);
         }
         for(int i = 0; i < n; ++i)
         {
            double score = v / ENERGY_RATE + t[i] / FPS;
            /* skip what an earlier pass has tried (not what it cut short) */
            if(d[i] < COARSE_DIST && score > done - 0.1
               && d[i] <= d[(i + 1) % n] && d[i] <= d[(i + n - 1) % n] && nc < 1800)
               cand[nc++] = (Shot){i * step, v, t[i], score};
         }
         qsort(cand, nc, sizeof *cand, byScore);
         for(int i = 0; i < nc && cand[i].score < limit; ++i)
         {
            Shot* s = &cand[i];
            pump();
            if(aimGen != aim0 || target[tgt].posGen != pos0) return -1;
            if(refine(&w, tgt, s, step) && verify(&w, tgt, s, pass[k].tolerance))
            {
               s->score = v / ENERGY_RATE + s->time / FPS;
               int sure = isSure(tgt, s);
               if(sure ? found < 2 || s->score < out->score : !found) *out = *s;
               found = sure ? 2 : found ? found : 1;
               /* a guess does not end the search if there may be better */
               if(sure || !mapGood) limit = fmin(limit, s->score);
            }
            if(found == 1 && now() - start > 0.3) return 1;
         }
      }
      done = pass[k].horizon;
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
      if(fly(w, w->pos[w->self], tgt, s->angle, s->v, SEGMENT_STEPS, NULL) > 2.0) return 0;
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
 * refilled with 20/s. Track that (pessimistically) and hold back when low.
 */
static int canSend(size_t len)
{
   double t = now();
   budget = fmin(512, budget + (t - budgetTime) * 15);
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
   energy = -1;
   for(int i = 0; i < MAX_PLAYERS; ++i) target[i].solved = 0;
}

static double roundTime = -1e9;

/* the rest of the players follow within the same frame */
static int freshRound(void) { return now() - roundTime < 1.0; }

static void newRound(void)
{
   roundTime = now();
   say("new round, new map");
   mapForget();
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
   world.known[pid] = 1;
   world.pos[pid] = (Vec){x, y};
   if(pid == world.self)
   {
      say("we are at (%.0f, %.0f)", x, y);
      aimChanged();
   }
   else
   {
      say("player %d is at (%.0f, %.0f)", pid, x, y);
      target[pid].shot = target[pid].solved = 0;
      ++target[pid].posGen;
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
   /* A new round moves everybody, and some of the new positions arrive before
    * the planets do: everyone is due a shot again. */
   for(int i = 0; i < MAX_PLAYERS; ++i) target[i].shot = 0;
   memset(inflight, 0, sizeof inflight);
   aimChanged();
   worldChanged();
}

static void onShotBegin(int pid, double angle, double v)
{
   if(world.known[pid]) viewShotBegin(pid, angle, v, world.pos[pid].x, world.pos[pid].y);
   if(pid != world.self) return;
   for(int i = 0; i < 64; ++i) ++inflight[i].begun;
   /* debris of our own wreck is reported as our shots too, hence the compare */
   if(!pending.used || angle != pending.angle || v != pending.v) return;
   if(target[pending.pid].posGen == pending.posGen) target[pending.pid].shot = 1;
   if(!pending.sure) ++nRanging, ++rangingShots;
   pending.due = now() + pending.flight * 1.25 + 1.0;
   pending.begun = 0;
   inflight[inflightNext++ % 64] = pending;
   pending.used = 0;
   energy = -1;
   ++nFired;
}

static void onShotFin(int pid, double angle, double v, double x, double y)
{
   if(pid != world.self) return;
   for(int i = 0; i < 64; ++i)
   {
      Fired* f = &inflight[i];
      if(!f->used || f->angle != angle || f->v != v) continue;
      int hit = hypot(x - f->at.x, y - f->at.y) < PLAYER_SIZE + 1;
      f->used = 0;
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
 * reported as finished; its target is due a new one.
 */
static void findLostShots(void)
{
   for(int i = 0; i < 64; ++i)
   {
      Fired* f = &inflight[i];
      if(!f->used || !f->begun || now() < f->due) continue;
      f->used = 0;
      ++nLost;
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
         ++target[pid].posGen;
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
         onShotFin(pid, f64(p + 8), f64(p + 16), f32(p + size - 8), f32(p + size - 4));
         return size;
      case MSG_GAMEMODE:
         return len < 12 ? 0 : 12;
      case MSG_OWN_ENERGY:
         if(len < 16) return 0;
         energy = f64(p + 8);
         energyTime = now();
         energyAsked = 0;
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
      fly(&world, a, tgt, angle, v, COARSE_STEPS, NULL);
      if(flownFrames > s->time) *s = (Shot){angle, v, flownFrames, 0};
   }
   ++probes;
   s->time = MAX_FRAMES;       /* the prediction is not reliable */
   s->score = s->v;
   return 1;
}

static void act(void)
{
   if(!synced || !world.known[world.self]) return;
   if(now() - lastSend > 60 && canSend(2)) sendStr("u\n"); /* idle clients get kicked */
   findLostShots();
   if(pending.used) return;               /* the server holds one shot at a time */
   if(energy < 0) askEnergy();            /* the answer arrives while we aim */
   if(now() - worldTime < 0.02) return;   /* let bursts (new round) settle */

   int best = -1, ranging = -1;
   for(int i = 0; i < 64; ++i) ranging += inflight[i].used && !inflight[i].sure;
   ranging = ranging > 0;      /* at most two ranging shots at a time */
   for(int i = 0; i < MAX_PLAYERS; ++i)
   {
      Target* t = &target[i];
      if(!world.known[i] || i == world.self || t->shot || t->failed) continue;
      if(t->solved && t->solvedGen != worldGen)
      {
         /* somebody else moved, possibly into the line of fire */
         t->solved = t->sure && verify(&world, i, &t->sol, 2.5) && isSure(i, &t->sol);
         t->solvedGen = worldGen;
      }
      if(!t->solved)
      {
         unsigned gen = worldGen;
         double start = now();
         /* fire few ranging shots at a time, and learn from each */
         if(!havePlanets && !mapGood && (ranging || start < rangingPause)) continue;
         int r = havePlanets || (mapFrames() > 100 && (mapGood || rangingShots % 3))
               ? solve(i, &t->sol) : probe(i, &t->sol);
         if(r < 0) return;
         if(r == 0)
         {
            say("no way to hit player %d from here", i);
            t->failed = 1;
            continue;
         }
         t->solved = 1;
         t->solvedGen = gen;
         t->sure = r == 2;
         if(t->sure) say("aimed at player %d: angle %.4f, velocity %.0f, flight %.1f s (computed in %.2f s)",
             i, t->sol.angle, t->sol.v, t->sol.time / FPS, now() - start);
         if(gen != worldGen) return;
      }
      if(!t->sure && (ranging || now() < rangingPause)) continue;
      if(best < 0 || t->sure > target[best].sure
         || (t->sure == target[best].sure && t->sol.score < target[best].sol.score)) best = i;
   }
   if(best < 0) return;

   Shot* s = &target[best].sol;
   if(energy < s->v)
   {
      /* Not enough energy, or unknown: ask when it should be there. */
      double wait = energy < 0 ? 0 : fmax(0.1, fmin(1, (s->v - energy) / ENERGY_RATE + 0.02));
      if(now() >= energyTime + wait) askEnergy();
      return;
   }

   char cmd[64];
   snprintf(cmd, sizeof cmd, "v %.0f\n%.10f\n", s->v, s->angle);
   if(!canSend(strlen(cmd))) return;
   /* remember the angle exactly as the server will parse it */
   pending = (Fired){1, best, target[best].posGen, atof(strchr(cmd, '\n') + 1), s->v,
                     world.pos[best], s->time / FPS, 0,
                     target[best].sure, 0};
   sendStr(cmd);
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

   for(;;)
   {
      struct pollfd pfd = {sock, POLLIN, 0};
      poll(&pfd, 1, 10);
      pump();
      tendWorkers();
      act();
   }
}
