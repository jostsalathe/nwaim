/*
 * view - live view of the battlefield in a window of its own (X11)
 *
 * The client puts what it knows into shared memory, the window's process draws
 * it. The client never waits for the window: a sequence number, odd during
 * changes, tells the window when a copy it took is unusable.
 *
 * The server reports a missile only when it starts and when it is finished. In
 * between, we show where it should be according to the map.
 */
#define _GNU_SOURCE
#include "view.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define MISSILES     128
#define TRAILS       64
#define TRAIL_POINTS 2048

typedef struct
{
   unsigned id;                /* 0: unused */
   int pid;
   double angle, v, x, y, start;
} Missile;

typedef struct
{
   int pid, n;                 /* n = 0: unused */
   double end;
   float xy[TRAIL_POINTS][2];
} Trail;

typedef struct
{
   ViewState s;
   Missile missile[MISSILES];
   Trail trail[TRAILS];
   unsigned nextTrail;         /* the oldest one */
} Scene;

typedef struct { unsigned seq; Scene scene; } Shared;

static Shared* shared;
static pid_t viewer;

static double now(void)
{
   struct timespec t;
   clock_gettime(CLOCK_MONOTONIC, &t);
   return t.tv_sec + t.tv_nsec * 1e-9;
}

/* ======================================================= client side ==== */

static Scene* beginChange(void)
{
   __atomic_store_n(&shared->seq, shared->seq + 1, __ATOMIC_RELAXED);
   __atomic_thread_fence(__ATOMIC_SEQ_CST);
   return &shared->scene;
}

static void endChange(void)
{
   __atomic_store_n(&shared->seq, shared->seq + 1, __ATOMIC_RELEASE);
}

void viewUpdate(const ViewState* s)
{
   if(!shared) return;
   if(waitpid(viewer, NULL, WNOHANG) != 0)
   {
      /* the window was closed */
      munmap(shared, sizeof *shared);
      shared = NULL;
      return;
   }
   if(!memcmp(s, &shared->scene.s, sizeof *s)) return;
   beginChange()->s = *s;
   endChange();
}

void viewShotBegin(int pid, double angle, double v, double x, double y)
{
   static unsigned id;
   if(!shared) return;
   if(++id == 0) ++id;
   beginChange()->missile[id % MISSILES] = (Missile){id, pid, angle, v, x, y, now()};
   endChange();
}

void viewShotFin(int pid, double angle, double v, const void* xy, int n)
{
   if(!shared) return;
   Scene* c = beginChange();
   for(int i = 0; i < MISSILES; ++i)
   {
      Missile* m = &c->missile[i];
      if(!m->id || m->pid != pid || m->angle != angle || m->v != v) continue;
      m->id = 0;
      break;
   }
   Trail* t = &c->trail[c->nextTrail++ % TRAILS];
   t->pid = pid;
   t->end = now();
   t->n = n < TRAIL_POINTS ? n : TRAIL_POINTS;
   for(int i = 0; i < t->n; ++i)
   {
      /* thin out paths that are too long, but keep both ends */
      size_t from = t->n < n ? (size_t)i * (n - 1) / (t->n - 1) : (size_t)i;
      memcpy(t->xy[i], (const char*)xy + from * sizeof t->xy[i], sizeof t->xy[i]);
   }
   endChange();
}

void viewClear(void)
{
   if(!shared) return;
   Scene* c = beginChange();
   for(int i = 0; i < MISSILES; ++i) c->missile[i].id = 0;
   for(int i = 0; i < TRAILS; ++i) c->trail[i].n = 0;
   endChange();
}

#ifdef NO_X11

void viewOpen(const char* title)
{
   (void)title;
   (void)viewer;
   fprintf(stderr, "nwaim: built without X11, there is no live view\n");
}

#else

/* ======================================================= window side ==== */

#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <poll.h>

#define AREA        2e6        /* of the battlefield, fixed in the server */
#define FPS         60.0
#define STEPS       10         /* integration steps per frame */
#define MAX_FLIGHT  2000       /* frames */
#define OUTSIDE     500.0      /* how far missiles may leave the battlefield */
#define PLAYER_SIZE 4.0
#define FADE        6.0        /* s until the path of a finished shot is dim */
#define BORDER      50.0       /* shown around the battlefield */

typedef struct { float x, y; } Point;

/* predicted flight of the missile in the same slot */
static struct { unsigned id, gen; int n; Point p[MAX_FLIGHT + 1]; } flight[MISSILES];

static Scene scene;
static double fieldW, fieldH;

static Display* dpy;
static Window win;
static Pixmap canvas;
static GC gc;
static XFontStruct* font;
static Visual* visual;
static int winW = 1200, winH = 740, barH;
static double scale, left, top;

enum { BACKGROUND = 0x0c0f16, FRAME = 0x2a3242, PLANET = 0x4a5a78, GUESS = 0x3a4358, TEXT = 0xc8d0dc,
       SELF = 0xffffff };
static const unsigned playerColor[VIEW_PLAYERS] =
{
   0xff5c5c, 0x5cd65c, 0x5c9cff, 0xffd24d, 0xe070ff, 0x4de0e0,
   0xff9a4d, 0xb0e04d, 0x9a8cff, 0xff80b8, 0x4dc896, 0xd0a878
};

/* Take a consistent copy of the scene; returns 1 if there was anything new. */
static int fetch(void)
{
   static Scene copy;
   static unsigned seen = -1;
   for(int i = 0; i < 100; ++i)
   {
      unsigned seq = __atomic_load_n(&shared->seq, __ATOMIC_ACQUIRE);
      if(seq == seen) return 0;
      if(seq & 1) continue;
      memcpy(&copy, &shared->scene, sizeof copy);
      __atomic_thread_fence(__ATOMIC_SEQ_CST);
      if(__atomic_load_n(&shared->seq, __ATOMIC_RELAXED) != seq) continue;
      scene = copy;
      seen = seq;
      return 1;
   }
   return 0;                   /* busy, try again next time */
}

/* The area is fixed, the aspect ratio is not, and we are not told: assume 16:9
 * until something is seen outside of that. */
static void findField(void)
{
   const ViewState* s = &scene.s;
   if(!fieldW)
   {
      fieldW = sqrt(AREA * 16 / 9);
      fieldH = AREA / fieldW;
   }
   for(int i = 0; i < VIEW_PLAYERS; ++i)
   {
      if(!s->known[i]) continue;
      if(s->px[i] > fieldW) { fieldW = s->px[i]; fieldH = AREA / fieldW; }
      if(s->py[i] > fieldH) { fieldH = s->py[i]; fieldW = AREA / fieldH; }
   }
}

static int gravity(double x, double y, double* ax, double* ay)
{
   const ViewState* s = &scene.s;
   int crash = 0;
   *ax = *ay = 0;
   for(int i = 0; i < s->n; ++i)
   {
      double dx = s->x[i] - x, dy = s->y[i] - y, l2 = dx * dx + dy * dy;
      double f = s->m[i] / (l2 * sqrt(l2) + 1e-9);
      *ax += dx * f;
      *ay += dy * f;
      crash |= l2 <= s->r[i] * s->r[i];
   }
   return crash;
}

static void predict(int slot)
{
   const ViewState* s = &scene.s;
   const Missile* m = &scene.missile[slot];
   double x = m->x, y = m->y, dt = 1.0 / STEPS, ax, ay, nx, ny;
   double vx = m->v * cos(m->angle / 180 * M_PI), vy = -m->v * sin(m->angle / 180 * M_PI);
   int n = 0, away = 0, end = 0;
   flight[slot].id = m->id;
   flight[slot].gen = s->gen;
   flight[slot].p[n++] = (Point){x, y};
   gravity(x, y, &ax, &ay);
   while(n <= MAX_FLIGHT && !end)
   {
      for(int i = 0; i < STEPS && !end; ++i)
      {
         x += vx * dt + ax * 0.5 * dt * dt;
         y += vy * dt + ay * 0.5 * dt * dt;
         end = gravity(x, y, &nx, &ny);
         vx += (ax + nx) * 0.5 * dt;
         vy += (ay + ny) * 0.5 * dt;
         ax = nx;
         ay = ny;
         away |= hypot(x - m->x, y - m->y) > 2 * PLAYER_SIZE;
         for(int k = 0; k < VIEW_PLAYERS && away; ++k)
            end |= s->known[k] && hypot(x - s->px[k], y - s->py[k]) < PLAYER_SIZE;
      }
      end |= x < -OUTSIDE || y < -OUTSIDE || x > fieldW + OUTSIDE || y > fieldH + OUTSIDE;
      flight[slot].p[n++] = (Point){x, y};
   }
   flight[slot].n = n;
}

/* ---- drawing ---- */

static unsigned long channel(unsigned v, unsigned long mask)
{
   return mask ? (unsigned long)(v / 255.0 * (mask / (mask & -mask)) + 0.5) * (mask & -mask) : 0;
}

/* Set the colour: rgb, faded into the background. */
static void ink(unsigned rgb, double strength)
{
   unsigned c[3];
   for(int i = 0; i < 3; ++i)
   {
      int a = rgb >> (16 - 8 * i) & 255, b = BACKGROUND >> (16 - 8 * i) & 255;
      c[i] = b + (a - b) * strength;
   }
   XSetForeground(dpy, gc, channel(c[0], visual->red_mask) | channel(c[1], visual->green_mask)
                           | channel(c[2], visual->blue_mask));
}

static short clip(double v) { return v < -16000 ? -16000 : v > 16000 ? 16000 : lrint(v); }
static short sx(double x) { return clip(left + x * scale); }
static short sy(double y) { return clip(top + y * scale); }

static void disc(double x, double y, double pixels, int filled)
{
   int d = lrint(2 * pixels);
   int px = sx(x) - d / 2, py = sy(y) - d / 2;
   if(filled) XFillArc(dpy, canvas, gc, px, py, d, d, 0, 360 * 64);
   else       XDrawArc(dpy, canvas, gc, px, py, d, d, 0, 360 * 64);
}

static void text(int x, int y, const char* s)
{
   XDrawString(dpy, canvas, gc, x, y, s, strlen(s));
}

static void path(const Point* p, int n)
{
   static XPoint q[MAX_FLIGHT + TRAIL_POINTS];
   if(n < 2) return;
   for(int i = 0; i < n; ++i) q[i] = (XPoint){sx(p[i].x), sy(p[i].y)};
   XDrawLines(dpy, canvas, gc, q, n, CoordModeOrigin);
}

static unsigned colorOf(int pid)
{
   return scene.s.joined && pid == scene.s.self ? SELF : playerColor[pid];
}

static void lineStyle(int dashed)
{
   XSetLineAttributes(dpy, gc, 1, dashed ? LineOnOffDash : LineSolid, CapButt, JoinRound);
}

static void drawBar(void)
{
   const ViewState* s = &scene.s;
   char b[256];
   int x = 8, lineH = font->ascent + font->descent + 3, y = 4 + font->ascent;
   ink(FRAME, 0.5);
   XFillRectangle(dpy, canvas, gc, 0, 0, winW, barH);
   ink(TEXT, 1);

   int n = s->joined ? snprintf(b, sizeof b, "player %d", s->self) : snprintf(b, sizeof b, "connecting");
   if(s->energy >= 0) n += snprintf(b + n, sizeof b - n, "   energy %.0f", s->energy);
   if(s->mapGiven)
      snprintf(b + n, sizeof b - n, "   map: %d planets, sent by the server", s->n);
   else if(s->misfit < 0)
      snprintf(b + n, sizeof b - n, "   map: unknown");
   else
      snprintf(b + n, sizeof b - n, "   map: %d planets, %s (misfit %.2f)", s->n,
               s->mapGood ? "worked out" : "still a guess", s->misfit);
   text(x, y, b);
   snprintf(b, sizeof b, "accurate shots: %d hit, %d too late, %d missed, %d lost   ranging shots: %d, %d hit",
            s->hit, s->late, s->miss, s->lost, s->ranging, s->rangingHit);
   text(x, y + lineH, b);
}

/* Returns 1 if the picture changes even if there is no news. */
static int draw(void)
{
   const ViewState* s = &scene.s;
   double t = now();
   int moving = 0, solid = s->mapGiven || s->mapGood;

   findField();
   barH = 2 * (font->ascent + font->descent + 3) + 6;
   scale = fmin(winW / (fieldW + 2 * BORDER), (winH - barH) / (fieldH + 2 * BORDER));
   if(scale < 0.01) scale = 0.01;
   left = (winW - fieldW * scale) / 2;
   top = barH + (winH - barH - fieldH * scale) / 2;

   ink(BACKGROUND, 1);
   XFillRectangle(dpy, canvas, gc, 0, 0, winW, winH);
   lineStyle(0);
   ink(FRAME, 1);
   XDrawRectangle(dpy, canvas, gc, sx(0), sy(0), lrint(fieldW * scale), lrint(fieldH * scale));

   /* planets: outlines as long as they are guesswork */
   ink(solid ? PLANET : GUESS, 1);
   lineStyle(!solid);
   for(int i = 0; i < s->n; ++i) disc(s->x[i], s->y[i], s->r[i] * scale, solid);
   lineStyle(0);

   /* paths of finished shots, oldest first */
   for(int i = 0; i < TRAILS; ++i)
   {
      const Trail* q = &scene.trail[(scene.nextTrail + i) % TRAILS];
      if(!q->n) continue;
      double age = (t - q->end) / FADE;
      if(age < 1) moving = 1;
      ink(colorOf(q->pid), 0.15 + 0.65 * fmax(0, 1 - age));
      path((const Point*)q->xy, q->n);
   }

   /* missiles in flight; they vanish when they should have ended, as the
    * server silently deletes some */
   for(int i = 0; i < MISSILES; ++i)
   {
      const Missile* m = &scene.missile[i];
      if(!m->id) continue;
      double f = fmax(0, (t - m->start) * FPS);
      if(f > MAX_FLIGHT) continue;
      if(flight[i].id != m->id || flight[i].gen != s->gen) predict(i);
      int k = f;
      if(k >= flight[i].n - 1) continue;
      moving = 1;
      const Point* p = flight[i].p;
      ink(colorOf(m->pid), 0.6);
      path(p, k + 1);
      if(solid)
      {
         ink(colorOf(m->pid), 0.35);
         lineStyle(1);
         path(p + k, flight[i].n - k);
         lineStyle(0);
      }
      ink(colorOf(m->pid), 1);
      disc(p[k].x + (p[k + 1].x - p[k].x) * (f - k), p[k].y + (p[k + 1].y - p[k].y) * (f - k), 3, solid);
   }

   for(int i = 0; i < VIEW_PLAYERS; ++i)
   {
      static const char* const state[] = {"aiming", "aimed", "fired", "no way"};
      char b[32];
      if(!s->known[i]) continue;
      int self = s->joined && i == s->self;
      double r = fmax(4, PLAYER_SIZE * scale);
      ink(colorOf(i), 1);
      disc(s->px[i], s->py[i], r, 1);
      if(self || s->state[i] == VIEW_AIMED) disc(s->px[i], s->py[i], r + 4, 0);
      if(self) snprintf(b, sizeof b, "%d (us)", i);
      else     snprintf(b, sizeof b, "%d %s", i, state[s->state[i]]);
      int w = XTextWidth(font, b, strlen(b)), x = sx(s->px[i]) + r + 7;
      if(x + w > winW) x = sx(s->px[i]) - r - 7 - w;
      text(x, sy(s->py[i]) + font->ascent / 2, b);
   }

   drawBar();
   XCopyArea(dpy, canvas, win, gc, 0, 0, winW, winH, 0, 0);
   XSync(dpy, False);          /* do not get ahead of the X server */
   return moving;
}

static void newCanvas(void)
{
   if(canvas) XFreePixmap(dpy, canvas);
   canvas = XCreatePixmap(dpy, win, winW, winH, DefaultDepth(dpy, DefaultScreen(dpy)));
}

static void run(const char* title, pid_t client)
{
   if(!(dpy = XOpenDisplay(NULL)))
   {
      fprintf(stderr, "nwaim: no live view: cannot open display \"%s\"\n", XDisplayName(NULL));
      return;
   }
   int screen = DefaultScreen(dpy);
   visual = DefaultVisual(dpy, screen);
   if(!(font = XLoadQueryFont(dpy, "9x15"))) font = XLoadQueryFont(dpy, "fixed");
   if(visual->class != TrueColor || !font)
   {
      fprintf(stderr, "nwaim: no live view: the display has no %s\n", font ? "true colours" : "fonts");
      return;
   }
   win = XCreateSimpleWindow(dpy, RootWindow(dpy, screen), 0, 0, winW, winH, 0, 0, 0);
   XSetWindowBackgroundPixmap(dpy, win, None);   /* no flicker */
   XStoreName(dpy, win, title);
   XClassHint class = {"nwaim", "nwaim"};
   XSetClassHint(dpy, win, &class);
   Atom closed = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
   XSetWMProtocols(dpy, win, &closed, 1);
   XSelectInput(dpy, win, ExposureMask | StructureNotifyMask | KeyPressMask);
   gc = XCreateGC(dpy, win, 0, NULL);
   XSetGraphicsExposures(dpy, gc, False);
   XSetFont(dpy, gc, font->fid);
   newCanvas();
   XMapWindow(dpy, win);

   int dirty = 1;
   while(getppid() == client)
   {
      while(XPending(dpy))
      {
         XEvent e;
         XNextEvent(dpy, &e);
         if(e.type == ClientMessage && (Atom)e.xclient.data.l[0] == closed) return;
         if(e.type == KeyPress)
         {
            KeySym k = XLookupKeysym(&e.xkey, 0);
            if(k == XK_q || k == XK_Escape) return;
         }
         if(e.type == Expose) dirty = 1;
         if(e.type == ConfigureNotify && (e.xconfigure.width != winW || e.xconfigure.height != winH))
         {
            winW = e.xconfigure.width;
            winH = e.xconfigure.height;
            newCanvas();
            dirty = 1;
         }
      }
      if(fetch()) dirty = 1;
      if(dirty) dirty = draw();
      struct pollfd p = {ConnectionNumber(dpy), POLLIN, 0};
      poll(&p, 1, 16);
   }
}

void viewOpen(const char* title)
{
   void* p = mmap(NULL, sizeof *shared, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
   if(p == MAP_FAILED)
   {
      perror("nwaim: no live view");
      return;
   }
   shared = p;
   shared->scene.s.misfit = shared->scene.s.energy = -1;
   pid_t client = getpid();
   viewer = fork();
   if(viewer == 0)
   {
      run(title, client);
      _exit(0);
   }
   if(viewer < 0)
   {
      perror("nwaim: no live view");
      munmap(shared, sizeof *shared);
      shared = NULL;
   }
}

#endif
