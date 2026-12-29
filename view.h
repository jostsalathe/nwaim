/*
 * view - live view of the battlefield in a window of its own (X11)
 */
#ifndef VIEW_H
#define VIEW_H

#define VIEW_PLAYERS 12
#define VIEW_PLANETS 64

enum { VIEW_AIMING, VIEW_AIMED, VIEW_FIRED, VIEW_NOWAY };

/* What the client knows. Clear it with memset before filling it in: it is
 * compared bytewise to find out whether anything has changed. */
typedef struct
{
   unsigned gen;               /* changes with planets and players */
   int n;
   double x[VIEW_PLANETS], y[VIEW_PLANETS], r[VIEW_PLANETS], m[VIEW_PLANETS];
   int mapGiven, mapGood;      /* sent by the server; worked out by us */
   double misfit;              /* < 0: no map yet */
   int joined, self;
   int known[VIEW_PLAYERS], state[VIEW_PLAYERS];
   double px[VIEW_PLAYERS], py[VIEW_PLAYERS];
   double energy;              /* < 0: unknown */
   int hit, late, miss, lost, ranging, rangingHit;
} ViewState;

/* Open the window. It is run by a process of its own, so that drawing and
 * aiming do not slow each other down. Call this before opening any sockets.
 * Without a window, all other functions do nothing. */
void viewOpen(const char* title);

void viewUpdate(const ViewState* s);
void viewShotBegin(int pid, double angle, double v, double x, double y);
void viewShotFin(int pid, double angle, double v, const void* xy, int n);
void viewClear(void);          /* new round: forget all shots */

#endif
