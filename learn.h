/*
 * learn - learn how the opponents behave, and what a shot at them is worth
 */
#ifndef LEARN_H
#define LEARN_H

#define LEARN_PLAYERS 12

/* What happens in the game, at time t (in seconds). */
void learnSpawn(int pid, double t);                 /* is at a new position */
void learnDeath(int pid, int killer, int self, double t);
void learnMoved(int pid, int self, double t);       /* left its position alive, last seen at t */
void learnLeave(int pid);                           /* somebody else may get this number */
void learnRound(void);                              /* all scores start at 0 */
void learnShot(int pid, double v, double t);        /* has fired */
void learnFate(int deaths, int lost);               /* of our shot, if we died that often meanwhile */

/*
 * Prepare to rate shots at the ng targets in goal[], with the energy we have.
 * Then learnScore() tells how good a shot is, lower is better: it compares the
 * kills that can be expected with what else we could do with the energy and the
 * time. Fewer kills are expected if the target or our missile is unlikely to
 * live that long, or if other targets are worth more. wait is the time until we
 * can fire, and v the velocity, which is also the energy used.
 */
void learnPlan(const int* goal, int ng, int self, double have, double t);
double learnScore(int pid, double wait, double v, double flight);

/* Do not fire if the score is higher: save the energy for a better chance. */
#define LEARN_HOLD_FIRE 12.0

/* The longest flight that scores below limit. */
double learnFlight(int pid, double wait, double v, double limit);

/* For display: expected lifetime at a new position, without our doing; the
 * worth of a kill; how much of all that is observed instead of assumed (0..1) */
void learnSummary(int pid, double t, double* life, double* worth, double* known);

#endif
