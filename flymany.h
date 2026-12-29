/*
 * flymany.h - template: define FLY_NAME, real and SQRT before including this
 *
 * Like fly(), for LANES missiles at once, which the compiler turns into SIMD
 * code, and for ng targets at once. The missiles start at (x0, y0) with speed v
 * and are given up after maxFrames. For missile l and the target goal[g],
 * d[g * LANES + l] receives the closest distance, negative if the target was
 * passed on the other side, and t[...] its time.
 */
static void FLY_NAME(const World* w, const double* x0, const double* y0, const int* goal, int ng, const double* angle,
                     double v, int steps, double maxFrames, double* d, double* t)
{
   const real dt = (real)1 / steps;
   const real xMin = w->x0, xMax = w->x1, yMin = w->y0, yMax = w->y1;
   const real nearby = (PLAYER_SIZE + 2) * (PLAYER_SIZE + 2), away = (PLAYER_SIZE + 4) * (PLAYER_SIZE + 4);
   const real hit = PLAYER_SIZE * PLAYER_SIZE;
   real x[LANES], y[LANES], vx[LANES], vy[LANES], ax[LANES], ay[LANES];
   real best[MAX_PLAYERS][LANES], bestT[MAX_PLAYERS][LANES]; /* best is a squared distance */
   real side[MAX_PLAYERS][LANES];
   real on[LANES], left[LANES];         /* flags: still flying; has left us */
   real px[MAX_PLAYERS], py[MAX_PLAYERS];
   int np = 0, last = maxFrames * steps;

   for(int p = 0; p < MAX_PLAYERS; ++p)
   {
      int skip = !w->known[p] || p == w->self;
      for(int g = 0; g < ng; ++g) skip |= p == goal[g];
      if(skip) continue;
      px[np] = w->pos[p].x;
      py[np++] = w->pos[p].y;
   }
   const real sx = w->pos[w->self].x, sy = w->pos[w->self].y;
   EACH
   {
      x[l] = x0[l];
      y[l] = y0[l];
      vx[l] = v * cos(angle[l] / 180.0 * M_PI);
      vy[l] = v * -sin(angle[l] / 180.0 * M_PI);
      ax[l] = ay[l] = left[l] = 0;
      on[l] = 1;
   }
   for(int g = 0; g < ng; ++g)
      EACH
      {
         best[g][l] = 1e18;
         bestT[g][l] = side[g][l] = 0;
      }
   for(int i = 0; i <= last; ++i)
   {
      const real now = i * dt, h = i ? dt : 0;   /* step 0 just gets the acceleration */
      real nx[LANES], ny[LANES], nax[LANES] = {0}, nay[LANES] = {0}, ok[LANES], any = 0;
      EACH
      {
         nx[l] = x[l] + h * (vx[l] + ax[l] * (real)0.5 * h);
         ny[l] = y[l] + h * (vy[l] + ay[l] * (real)0.5 * h);
         ok[l] = 1;
      }
      for(int k = 0; k < w->n; ++k)
      {
         const real wx = w->x[k], wy = w->y[k], m = w->m[k], r2 = w->r[k] * w->r[k];
         EACH
         {
            real dx = wx - nx[l], dy = wy - ny[l], l2 = dx * dx + dy * dy;
            real f = m / (l2 * SQRT(l2));
            nax[l] += dx * f;
            nay[l] += dy * f;
            ok[l] = l2 <= r2 ? 0 : ok[l];
         }
      }
      EACH on[l] *= ok[l];
      EACH
      {
         vx[l] += (ax[l] + nax[l]) * (real)0.5 * h;
         vy[l] += (ay[l] + nay[l]) * (real)0.5 * h;
      }
      /* distance from the targets to the segment just flown */
      real e[LANES], c[LANES], off[LANES];
      EACH off[l] = (1 - on[l]) * (real)1e18;
      for(int g = 0; g < ng; ++g)
      {
         const real gx = w->pos[goal[g]].x, gy = w->pos[goal[g]].y;
         real *bg = best[g], *tg = bestT[g], *sg = side[g];
         EACH
         {
            real dx = nx[l] - x[l], dy = ny[l] - y[l], l2 = dx * dx + dy * dy + (real)1e-12;
            real s = ((gx - x[l]) * dx + (gy - y[l]) * dy) / l2;
            s = s < 0 ? 0 : s;
            s = s > 1 ? 1 : s;
            real ex = x[l] + s * dx - gx, ey = y[l] + s * dy - gy;
            e[l] = ex * ex + ey * ey + off[l];
            c[l] = dx * ey - dy * ex;
         }
         EACH tg[l] = e[l] < bg[l] ? now : tg[l];
         EACH sg[l] = e[l] < bg[l] ? c[l] : sg[l];
         EACH bg[l] = e[l] < bg[l] ? e[l] : bg[l];
         EACH ok[l] = bg[l] < hit ? 4 * hit : (real)1e17;
         EACH on[l] = e[l] > ok[l] ? 0 : on[l];
      }
      EACH on[l] = nx[l] < xMin ? 0 : on[l];
      EACH on[l] = nx[l] > xMax ? 0 : on[l];
      EACH on[l] = ny[l] < yMin ? 0 : on[l];
      EACH on[l] = ny[l] > yMax ? 0 : on[l];
      /* anybody else in the way (including ourselves) stops the missile */
      EACH
      {
         real qx = nx[l] - sx, qy = ny[l] - sy;
         e[l] = qx * qx + qy * qy;
         ok[l] = e[l] < nearby ? 1 - left[l] : 1;
      }
      EACH on[l] *= ok[l];
      EACH left[l] = e[l] > away ? 1 : left[l];
      for(int p = 0; p < np; ++p)
         EACH
         {
            real qx = nx[l] - px[p], qy = ny[l] - py[p];
            on[l] = qx * qx + qy * qy < nearby ? 0 : on[l];
         }
      EACH
      {
         x[l] = nx[l];
         y[l] = ny[l];
         ax[l] = nax[l];
         ay[l] = nay[l];
      }
      EACH any += on[l];
      if(!(any > 0)) break;
   }
   for(int g = 0; g < ng; ++g)
      EACH
      {
         d[g * LANES + l] = side[g][l] < 0 ? -sqrt(best[g][l]) : sqrt(best[g][l]);
         t[g * LANES + l] = bestT[g][l];
      }
}

#undef FLY_NAME
#undef real
#undef SQRT
