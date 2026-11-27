/*
 * Copyright (C) 2026 UCM
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, write to
 * the Free Software Foundation, 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 */

/** @file modules/slam/icp2d.c
 *  @brief Point-to-line ICP between two 2D lidar scans (see icp2d.h).
 */

#include "modules/slam/icp2d.h"

#include <math.h>
#include <string.h>

#if (ICP2D_HASH_SIZE & (ICP2D_HASH_SIZE - 1)) != 0
#error "ICP2D_HASH_SIZE must be a power of two"
#endif
#if ICP2D_MAX_POINTS > 32767
#error "ICP2D_MAX_POINTS must fit in an int16_t"
#endif

/** Most buckets visited by one search (rings of cells around the query) */
#define ICP2D_MAX_RINGS 2
#define ICP2D_MAX_VISITED ((2 * ICP2D_MAX_RINGS + 1) * (2 * ICP2D_MAX_RINGS + 1))

static float wrap_pi(float a)
{
  while (a > (float)M_PI) { a -= 2.f * (float)M_PI; }
  while (a <= -(float)M_PI) { a += 2.f * (float)M_PI; }
  return a;
}

struct Icp2dPose icp2d_pose_compose(const struct Icp2dPose *a, const struct Icp2dPose *b)
{
  float c = cosf(a->theta), s = sinf(a->theta);
  struct Icp2dPose r = { a->x + c * b->x - s * b->y, a->y + s * b->x + c * b->y, wrap_pi(a->theta + b->theta) };
  return r;
}

struct Icp2dPose icp2d_pose_between(const struct Icp2dPose *a, const struct Icp2dPose *b)
{
  float c = cosf(a->theta), s = sinf(a->theta);
  float dx = b->x - a->x, dy = b->y - a->y;
  struct Icp2dPose r = { c * dx + s * dy, -s * dx + c * dy, wrap_pi(b->theta - a->theta) };
  return r;
}

/*************** spatial hash ***************/

static inline int32_t cell_of(float v, float cell)
{
  return (int32_t)floorf(v / cell);
}

static inline uint16_t bucket_of(int32_t cx, int32_t cy)
{
  return (uint16_t)(((uint32_t)cx * 73856093u) ^ ((uint32_t)cy * 19349663u)) & (ICP2D_HASH_SIZE - 1);
}

/** Buckets of the (2 rings + 1)^2 cells around (x, y), without repetitions. @return how many */
static uint8_t buckets_around(const struct Icp2dScan *s, float x, float y, int8_t rings,
                              uint16_t visited[ICP2D_MAX_VISITED])
{
  int32_t cx = cell_of(x, s->cell), cy = cell_of(y, s->cell);
  uint8_t nv = 0;
  for (int8_t dx = -rings; dx <= rings; dx++) {
    for (int8_t dy = -rings; dy <= rings; dy++) {
      uint16_t b = bucket_of(cx + dx, cy + dy);
      bool seen = false;
      for (uint8_t k = 0; k < nv; k++) {
        if (visited[k] == b) { seen = true; break; }
      }
      if (!seen) { visited[nv++] = b; }
    }
  }
  return nv;
}

/** Rings of cells needed to cover a search radius */
static int8_t rings_for(const struct Icp2dScan *s, float radius)
{
  int32_t r = (int32_t)ceilf(radius / s->cell);
  if (r < 1) { r = 1; }
  if (r > ICP2D_MAX_RINGS) { r = ICP2D_MAX_RINGS; }
  return (int8_t)r;
}

/** Nearest point of the indexed scan s to (x, y) within radius. @return index or -1 */
static int16_t nearest(const struct Icp2dScan *s, float x, float y, float radius, float *dist2)
{
  uint16_t visited[ICP2D_MAX_VISITED];
  uint8_t nv = buckets_around(s, x, y, rings_for(s, radius), visited);
  float best = radius * radius;
  int16_t best_i = -1;
  for (uint8_t k = 0; k < nv; k++) {
    for (int16_t i = s->head[visited[k]]; i >= 0; i = s->next[i]) {
      float dx = s->x[i] - x, dy = s->y[i] - y;
      float d2 = dx * dx + dy * dy;
      if (d2 < best) { best = d2; best_i = i; }
    }
  }
  *dist2 = best;
  return best_i;
}

/*************** scans ***************/

void icp2d_scan_reset(struct Icp2dScan *s)
{
  s->n = 0;
  s->indexed = false;
  s->cell = 0.f;
}

uint16_t icp2d_scan_from_points(struct Icp2dScan *s, const float *x, const float *y, uint16_t n)
{
  icp2d_scan_reset(s);
  if (n > ICP2D_MAX_POINTS) { n = ICP2D_MAX_POINTS; }
  memcpy(s->x, x, n * sizeof(float));
  memcpy(s->y, y, n * sizeof(float));
  s->n = n;
  return n;
}

/** Voxel index of a coordinate, clamped to int16 (with 5 cm voxels, +-1.6 km) */
static inline int16_t voxel_key(float v, float voxel)
{
  float k = roundf(v / voxel);
  if (k > 32767.f) { k = 32767.f; }
  if (k < -32768.f) { k = -32768.f; }
  return (int16_t)k;
}

uint16_t icp2d_scan_from_ranges_mm(struct Icp2dScan *s, const uint16_t *ranges_mm, uint16_t nb,
                                   float angle_min, float angle_inc, float range_min, float range_max, float voxel)
{
  static int16_t vx[ICP2D_MAX_POINTS], vy[ICP2D_MAX_POINTS];   // voxel of each kept point
  icp2d_scan_reset(s);
  for (uint16_t i = 0; i < nb && s->n < ICP2D_MAX_POINTS; i++) {
    float r = ranges_mm[i] * 0.001f;
    if (!(r > range_min && r < range_max)) { continue; }
    float a = angle_min + angle_inc * (float)i;
    float px = r * cosf(a), py = r * sinf(a);
    if (voxel > 0.f) {
      // keep the first point of each voxel (as numpy.unique(return_index=True))
      int16_t kx = voxel_key(px, voxel), ky = voxel_key(py, voxel);
      bool dup = false;
      for (uint16_t j = 0; j < s->n; j++) {
        if (vx[j] == kx && vy[j] == ky) { dup = true; break; }
      }
      if (dup) { continue; }
      vx[s->n] = kx;
      vy[s->n] = ky;
    }
    s->x[s->n] = px;
    s->y[s->n] = py;
    s->n++;
  }
  return s->n;
}

/** Unit eigenvector of the smallest eigenvalue of [[a, b], [b, c]], and that eigenvalue */
static float smallest_eigen2(float a, float b, float c, float *ex, float *ey)
{
  float m = 0.5f * (a + c);
  float d = sqrtf(0.25f * (a - c) * (a - c) + b * b);
  float l = m - d;
  float vx, vy;
  if (fabsf(b) > 1e-12f) {
    // (A - l I) v = 0: two candidate vectors, take the better conditioned one
    float ux = l - c, uy = b;
    float wx = b, wy = l - a;
    if (ux * ux + uy * uy >= wx * wx + wy * wy) { vx = ux; vy = uy; } else { vx = wx; vy = wy; }
  } else if (a <= c) {
    vx = 1.f; vy = 0.f;
  } else {
    vx = 0.f; vy = 1.f;
  }
  float norm = sqrtf(vx * vx + vy * vy);
  if (ex != NULL) { *ex = vx / norm; *ey = vy / norm; }
  return l;
}

/** The (at most) k nearest points to point i within `rings` cells (itself included), sorted.
 *  Buckets also hold points of far cells with the same hash, so the distance is checked.
 *  @return how many were found */
static uint8_t knn(const struct Icp2dScan *s, uint16_t i, int8_t rings, int16_t idx[ICP2D_NORMAL_K])
{
  float d2[ICP2D_NORMAL_K];
  float radius2 = (rings * s->cell) * (rings * s->cell);
  uint8_t k = 0;
  uint16_t visited[ICP2D_MAX_VISITED];
  uint8_t nv = buckets_around(s, s->x[i], s->y[i], rings, visited);
  for (uint8_t b = 0; b < nv; b++) {
    for (int16_t j = s->head[visited[b]]; j >= 0; j = s->next[j]) {
      float dx = s->x[j] - s->x[i], dy = s->y[j] - s->y[i];
      float dd = dx * dx + dy * dy;
      if (dd >= radius2 || (k == ICP2D_NORMAL_K && dd >= d2[k - 1])) { continue; }
      // insertion in the sorted list of the k best
      uint8_t p = (k < ICP2D_NORMAL_K) ? k++ : (uint8_t)(k - 1);
      while (p > 0 && d2[p - 1] > dd) { d2[p] = d2[p - 1]; idx[p] = idx[p - 1]; p--; }
      d2[p] = dd;
      idx[p] = j;
    }
  }
  return k;
}

/** Normal of point i from its ICP2D_NORMAL_K nearest neighbours (itself included), searched within
 *  one cell and, for sparse points (far away, grazing walls), within ICP2D_MAX_RINGS cells */
static void normal_of(struct Icp2dScan *s, uint16_t i)
{
  int16_t idx[ICP2D_NORMAL_K];
  uint8_t k = knn(s, i, 1, idx);
  if (k < ICP2D_NORMAL_K) { k = knn(s, i, ICP2D_MAX_RINGS, idx); }
  s->nx[i] = 0.f;
  s->ny[i] = 0.f;
  if (k < 2) { return; }
  float mx = 0.f, my = 0.f;
  for (uint8_t q = 0; q < k; q++) { mx += s->x[idx[q]]; my += s->y[idx[q]]; }
  mx /= k;
  my /= k;
  float sxx = 0.f, sxy = 0.f, syy = 0.f;
  for (uint8_t q = 0; q < k; q++) {
    float dx = s->x[idx[q]] - mx, dy = s->y[idx[q]] - my;
    sxx += dx * dx;
    sxy += dx * dy;
    syy += dy * dy;
  }
  smallest_eigen2(sxx, sxy, syy, &s->nx[i], &s->ny[i]);
}

void icp2d_scan_index(struct Icp2dScan *s, float cell)
{
  s->cell = cell;
  for (uint16_t b = 0; b < ICP2D_HASH_SIZE; b++) { s->head[b] = -1; }
  for (uint16_t i = 0; i < s->n; i++) {
    uint16_t b = bucket_of(cell_of(s->x[i], cell), cell_of(s->y[i], cell));
    s->next[i] = s->head[b];
    s->head[b] = (int16_t)i;
  }
  if (s->n < ICP2D_NORMAL_K) {
    // too few points for normals (as compute_normals)
    for (uint16_t i = 0; i < s->n; i++) { s->nx[i] = 0.f; s->ny[i] = 0.f; }
  } else {
    for (uint16_t i = 0; i < s->n; i++) { normal_of(s, i); }
  }
  s->indexed = true;
}

/*************** matching ***************/

/** Eigen decomposition of a symmetric 3x3 matrix (cyclic Jacobi): A = V diag(w) V^T */
static void jacobi3(float A[3][3], float V[3][3], float w[3])
{
  for (uint8_t i = 0; i < 3; i++) {
    for (uint8_t j = 0; j < 3; j++) { V[i][j] = (i == j) ? 1.f : 0.f; }
  }
  for (uint8_t sweep = 0; sweep < 12; sweep++) {
    float off = fabsf(A[0][1]) + fabsf(A[0][2]) + fabsf(A[1][2]);
    if (off < 1e-20f) { break; }
    for (uint8_t p = 0; p < 2; p++) {
      for (uint8_t q = p + 1; q < 3; q++) {
        if (fabsf(A[p][q]) < 1e-30f) { continue; }
        float theta = 0.5f * (A[q][q] - A[p][p]) / A[p][q];
        float t = copysignf(1.f, theta) / (fabsf(theta) + sqrtf(theta * theta + 1.f));
        float c = 1.f / sqrtf(t * t + 1.f), s = t * c;
        for (uint8_t k = 0; k < 3; k++) {   // A <- A J
          float akp = A[k][p], akq = A[k][q];
          A[k][p] = c * akp - s * akq;
          A[k][q] = s * akp + c * akq;
        }
        for (uint8_t k = 0; k < 3; k++) {   // A <- J^T A
          float apk = A[p][k], aqk = A[q][k];
          A[p][k] = c * apk - s * aqk;
          A[q][k] = s * apk + c * aqk;
        }
        for (uint8_t k = 0; k < 3; k++) {   // V <- V J
          float vkp = V[k][p], vkq = V[k][q];
          V[k][p] = c * vkp - s * vkq;
          V[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }
  for (uint8_t i = 0; i < 3; i++) { w[i] = A[i][i]; }
}

/** Least squares solution of H d = g (H = A^T A), minimum norm if H is singular (as numpy lstsq) */
static void solve_normal_equations(float H[3][3], const float g[3], float d[3])
{
  float V[3][3], w[3];
  jacobi3(H, V, w);
  float wmax = fmaxf(fmaxf(w[0], w[1]), w[2]);
  d[0] = d[1] = d[2] = 0.f;
  for (uint8_t i = 0; i < 3; i++) {
    if (w[i] <= 1e-6f * wmax || w[i] <= 0.f) { continue; }
    float proj = (V[0][i] * g[0] + V[1][i] * g[1] + V[2][i] * g[2]) / w[i];
    for (uint8_t k = 0; k < 3; k++) { d[k] += proj * V[k][i]; }
  }
}

bool icp2d_match(const struct Icp2dScan *source, const struct Icp2dScan *target,
                 const struct Icp2dPose *guess, const struct Icp2dConfig *config,
                 struct Icp2dResult *result)
{
  if (!target->indexed) { return false; }
  struct Icp2dPose T = *guess;
  uint16_t it = 0, ncorr = 0;

  for (it = 0; it < config->max_iterations; ) {
    float c = cosf(T.theta), s = sinf(T.theta);
    float H[3][3] = {{0.f}}, g[3] = {0.f};
    ncorr = 0;
    for (uint16_t i = 0; i < source->n; i++) {
      float px = T.x + c * source->x[i] - s * source->y[i];
      float py = T.y + s * source->x[i] + c * source->y[i];
      float d2;
      int16_t j = nearest(target, px, py, config->max_correspondence_dist, &d2);
      if (j < 0) { continue; }
      ncorr++;
      float nx = target->nx[j], ny = target->ny[j];
      float a[3] = { nx, ny, px * ny - py * nx };
      float r = nx * (target->x[j] - px) + ny * (target->y[j] - py);
      for (uint8_t u = 0; u < 3; u++) {
        g[u] += a[u] * r;
        for (uint8_t v = u; v < 3; v++) { H[u][v] += a[u] * a[v]; }
      }
    }
    if (ncorr < config->min_correspondences) { return false; }
    H[1][0] = H[0][1];
    H[2][0] = H[0][2];
    H[2][1] = H[1][2];
    float d[3];
    solve_normal_equations(H, g, d);
    // T <- dT * T (the increment is expressed in the target frame)
    struct Icp2dPose dT = { d[0], d[1], d[2] };
    T = icp2d_pose_compose(&dT, &T);
    it++;
    if (sqrtf(d[0] * d[0] + d[1] * d[1]) < config->convergence_eps && fabsf(d[2]) < config->convergence_eps) {
      break;
    }
  }

  // quality of the final fit
  float c = cosf(T.theta), s = sinf(T.theta);
  uint16_t nin = 0;
  float sum_r2 = 0.f, sxx = 0.f, sxy = 0.f, syy = 0.f;
  for (uint16_t i = 0; i < source->n; i++) {
    float px = T.x + c * source->x[i] - s * source->y[i];
    float py = T.y + s * source->x[i] + c * source->y[i];
    float d2;
    int16_t j = nearest(target, px, py, config->inlier_dist, &d2);
    if (j < 0) { continue; }
    nin++;
    float nx = target->nx[j], ny = target->ny[j];
    float r = nx * (px - target->x[j]) + ny * (py - target->y[j]);
    sum_r2 += r * r;
    sxx += nx * nx;
    sxy += nx * ny;
    syy += ny * ny;
  }
  result->pose = T;
  result->iterations = it;
  result->correspondences = ncorr;
  result->inlier_ratio = source->n > 0 ? (float)nin / (float)source->n : 0.f;
  if (nin > 0) {
    result->rmse = sqrtf(sum_r2 / nin);
    result->conditioning = smallest_eigen2(sxx / nin, sxy / nin, syy / nin, NULL, NULL);
  } else {
    result->rmse = INFINITY;
    result->conditioning = 0.f;
  }
  return true;
}
