/*
 * learn - learn how the opponents behave, and what a shot at them is worth
 *
 * Players only move when they are killed. So a shot is wasted if somebody else
 * is faster, and how soon that is to be expected differs a lot: it depends on
 * who is playing, and on how long ago the target appeared (nobody is hit before
 * the others have aimed and their missiles have arrived). For every player, we
 * learn the rate of being killed as a function of the time since it appeared.
 * Players we know little about are assumed to be like the others.
 *
 * The same is learned about ourselves. Our debris takes the place of our older
 * missiles on the server, so the more often we die, the fewer long flights
 * arrive. How many get lost is learned from the fate of our shots.
 *
 * Old observations fade, so that we follow when players change their ways.
 *
 * Not all kills are worth the same: the leader of the round counts twice, and a
 * victim's energy is shared with its killer.
 *
 * Finally, energy is scarce. Most of it comes from being killed (we start again
 * with 20), so a shot must be compared with others that the same energy would
 * pay for. If a shot is slow, it is likely to be deleted or too late, and it is
 * better to save the energy until a target appears at a better place.
 */
#include <math.h>
#include <string.h>

#include "learn.h"

#define AGES         8
#define FADE         0.96      /* weight of older lives, per life */
#define POOL_FADE    0.99
#define PRIOR_RATE   0.08      /* deaths per second, before we know anything */
#define PRIOR_DEATHS 0.7       /* weight of what we assume, in deaths per age class */
#define STEP         0.25      /* s; resolution of the predictions */
#define STEPS        81
#define MIN_CHANCE   0.03
#define ENERGY_START 20.0      /* server defaults */
#define ENERGY_RATE  2.0
#define ENERGY_LIMIT 200.0
#define LEADER_BONUS 1.0       /* additional kills for killing the leader */
#define ENOUGH       60.0      /* more energy than this is of little use to us */
#define ENERGY_WORTH 0.03      /* kills per unit of energy */
#define ENERGY_COST  0.025     /* the same, when we decide about spending it */
#define TIME_COST    0.12      /* kills per second */
#define LONGEST_FLIGHT 16.0    /* s */

/* start of the age classes, in s */
static const double ageFrom[AGES + 1] = {0, 1, 2, 3, 4, 6, 9, 14, 1e9};

typedef struct { double deaths[AGES], time[AGES]; } Stats;

typedef struct
{
   int alive;
   double since;               /* at the current position */
   double energy, energyTime;
   double kills, deaths;       /* in this round, as far as we have seen */
   Stats s;
} Player;

static Player player[LEARN_PLAYERS];
static Stats all;              /* of all opponents, also those who have left */
static double fate[3][2] = {{0.1, 4.9}, {0.7, 4.3}, {4.7, 0.3}}; /* lost, arrived; by our deaths */

static double chance[LEARN_PLAYERS][STEPS]; /* of a hit, by time from now */
static double worth[LEARN_PLAYERS];  /* relative to the best target: <= 1 */
static double energyCost;            /* kills per unit of energy, given how much we have */

/* ======================================================= observations ==== */

static void addLife(Stats* s, double age, int died)
{
   for(int i = 0; i < AGES && age >= ageFrom[i]; ++i)
   {
      s->time[i] += fmin(age, ageFrom[i + 1]) - ageFrom[i];
      if(died && age < ageFrom[i + 1]) s->deaths[i] += 1;
   }
}

static void fade(Stats* s, double f)
{
   for(int i = 0; i < AGES; ++i)
   {
      s->deaths[i] *= f;
      s->time[i] *= f;
   }
}

/* If a life ended by our own doing, we only know that it would have been longer. */
static void endLife(int pid, int died, int isSelf, double t)
{
   Player* p = &player[pid];
   if(!p->alive) return;
   p->alive = 0;
   double age = fmax(0, t - p->since);
   fade(&p->s, FADE);
   addLife(&p->s, age, died);
   if(isSelf) return;
   fade(&all, POOL_FADE);
   addLife(&all, age, died);
}

static double energyOf(const Player* p, double t)
{
   return fmin(ENERGY_LIMIT, fmax(0, p->energy) + (t - p->energyTime) * ENERGY_RATE);
}

static int leader(void)
{
   int l = -1;
   for(int i = 0; i < LEARN_PLAYERS; ++i)
   {
      const Player* p = &player[i];
      if(!p->alive || p->kills + p->deaths == 0) continue;
      if(l < 0 || p->kills > player[l].kills || (p->kills == player[l].kills && p->deaths < player[l].deaths)) l = i;
   }
   return l;
}

void learnSpawn(int pid, double t)
{
   Player* p = &player[pid];
   p->alive = 1;
   p->since = p->energyTime = t;
   p->energy = ENERGY_START;
}

void learnDeath(int pid, int killer, int self, double t)
{
   Player *p = &player[pid], *k = &player[killer];
   if(killer != pid)
   {
      k->kills += pid == leader() ? 1 + LEADER_BONUS : 1;
      k->energy = energyOf(k, t) + energyOf(p, t) / 2;
      k->energyTime = t;
   }
   ++p->deaths;
   endLife(pid, killer != self || pid == self, pid == self, t);
}

void learnMoved(int pid, int self, double t)
{
   endLife(pid, 0, pid == self, t);
}

void learnLeave(int pid)
{
   memset(&player[pid], 0, sizeof player[pid]);
}

void learnRound(void)
{
   for(int i = 0; i < LEARN_PLAYERS; ++i) player[i].kills = player[i].deaths = 0;
}

void learnShot(int pid, double v, double t)
{
   Player* p = &player[pid];
   p->energy = energyOf(p, t) - v;
   p->energyTime = t;
}

void learnFate(int deaths, int lost)
{
   double* f = fate[deaths > 2 ? 2 : deaths];
   f[0] = f[0] * 0.98 + (lost != 0);
   f[1] = f[1] * 0.98 + (lost == 0);
}

/* ======================================================== predictions ==== */

/* Rates of being killed, by age class. */
static void rates(int pid, double t, double* rate)
{
   const Player* p = &player[pid];
   Stats s = p->s;
   if(p->alive) addLife(&s, fmax(0, t - p->since), 0); /* it has survived so far */
   for(int i = 0; i < AGES; ++i)
   {
      double r = (all.deaths[i] + PRIOR_DEATHS) / (all.time[i] + PRIOR_DEATHS / PRIOR_RATE);
      rate[i] = (s.deaths[i] + PRIOR_DEATHS) / (s.time[i] + PRIOR_DEATHS / r);
   }
}

/* The probability of being alive in k * STEP seconds, for somebody of this age. */
static void survival(const double* rate, double age, double* alive)
{
   int i = 0;
   alive[0] = 1;
   for(int k = 1; k < STEPS; ++k, age += STEP)
   {
      while(age + STEP / 2 >= ageFrom[i + 1]) ++i;
      alive[k] = alive[k - 1] * exp(-rate[i] * STEP);
   }
}

static double value(int pid, double have, double t)
{
   double gain = fmin(energyOf(&player[pid], t) / 2, fmax(0, ENOUGH - have));
   return 1 + (pid == leader() ? LEADER_BONUS : 0) + gain * ENERGY_WORTH;
}

void learnPlan(const int* goal, int ng, int self, double have, double t)
{
   double rate[AGES], first[STEPS], next[STEPS], arrive[STEPS], top = 0;

   /* the more we have, the less we miss it */
   energyCost = ENERGY_COST * fmin(1, 30 / (10 + have));

   /* Do our missiles stay in the game? It matters how often we die. */
   rates(self, t, rate);
   survival(rate, player[self].alive ? fmax(0, t - player[self].since) : 0, first);
   survival(rate, 0, next);
   for(int k = 0; k < STEPS; ++k)
   {
      double p[3] = {first[k], 0, 0};
      for(int i = 1; i <= k; ++i) p[1] += (first[i - 1] - first[i]) * next[k - i];
      p[2] = 1 - p[0] - p[1];
      arrive[k] = 0;
      for(int i = 0; i < 3; ++i) arrive[k] += p[i] * fate[i][1] / (fate[i][0] + fate[i][1]);
   }

   for(int g = 0; g < ng; ++g) top = fmax(top, worth[goal[g]] = value(goal[g], have, t));
   for(int g = 0; g < ng; ++g)
   {
      const Player* p = &player[goal[g]];
      double* c = chance[goal[g]];
      worth[goal[g]] /= top;
      rates(goal[g], t, rate);
      survival(rate, p->alive ? fmax(0, t - p->since) : 0, c);
      for(int k = 0; k < STEPS; ++k) c[k] = fmax(MIN_CHANCE, c[k] * arrive[k]);
   }
}

static double at(const double* table, double time)
{
   double x = fmax(0, time / STEP);
   int k = x;
   return k >= STEPS - 1 ? table[STEPS - 1] : table[k] + (table[k + 1] - table[k]) * (x - k);
}

double learnScore(int pid, double wait, double v, double flight)
{
   double net = at(chance[pid], wait + flight) * worth[pid] - energyCost * v - TIME_COST * (wait + flight);
   /* continue with a straight line where the reciprocal is of no use */
   return net > 0.1 ? 1 / net : 10 + (0.1 - net) * 100;
}

double learnFlight(int pid, double wait, double v, double limit)
{
   /* the score grows with the flight time */
   double lo = 0, hi = LONGEST_FLIGHT;
   for(int i = 0; i < 12; ++i)
   {
      double mid = (lo + hi) / 2;
      if(learnScore(pid, wait, v, mid) < limit) lo = mid;
      else hi = mid;
   }
   return hi;
}

void learnSummary(int pid, double t, double* life, double* worthOut, double* known)
{
   double rate[AGES], alive[STEPS], n = 0;
   rates(pid, t, rate);
   survival(rate, 0, alive);
   *life = 0;
   for(int k = 0; k < STEPS; ++k) *life += alive[k] * STEP;
   *life += alive[STEPS - 1] / rate[AGES - 1];
   *worthOut = value(pid, 0, t);
   for(int i = 0; i < AGES; ++i) n += player[pid].s.deaths[i];
   *known = n / (n + PRIOR_DEATHS * 3);
}
