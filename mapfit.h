/*
 * mapfit - reconstruct the planets of a NewtonWars map from missile paths
 */
#ifndef MAPFIT_H
#define MAPFIT_H

#define MAPFIT_MAX 40

typedef struct
{
   int n;
   double x[MAPFIT_MAX], y[MAPFIT_MAX], r[MAPFIT_MAX];
} Map;

void mapReset(void);

/* Add the path of a finished shot: n points (x, y), one per frame. */
void mapAddPath(const float* xy, int n);

/* Add a position known to be on the battlefield and outside of all planets. */
void mapAddFree(double x, double y);

/* Amount of path data collected so far. */
int mapFrames(void);

/* Search for the map that explains all paths, for about maxTime seconds at
 * most; from scratch if fresh, else starting with the current map. The result
 * becomes the current map. Returns its misfit. Uses rand(). */
double mapFit(int fresh, double maxTime);

const Map* mapGet(void);
void mapSet(const Map* m);

/* How badly a map explains the paths; below about 5 it is usable. */
double mapMisfit(const Map* m);

/* A random variation of the current map within its uncertainty. */
void mapSample(Map* out);

#endif
