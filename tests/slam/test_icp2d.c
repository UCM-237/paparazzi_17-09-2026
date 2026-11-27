/*
 * Host test of the 2D point-to-line ICP (sw/airborne/modules/slam/icp2d):
 *  - SE(2) compose/between;
 *  - scan from polar ranges: range filter, angles, voxel downsampling;
 *  - normals of points on straight walls;
 *  - match of ray-cast scans of known worlds from known poses: recovers the
 *    relative pose from a perturbed guess, with the expected quality measures
 *    (inliers, RMSE, conditioning), and flags a corridor as ill conditioned;
 *  - failure with too few correspondences.
 * Built and run by tests/slam/run_tests.sh.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "modules/slam/icp2d.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define DEG (M_PI / 180.)
#define NB_BINS 360

/*************** synthetic worlds ***************/

struct Segment { double x0, y0, x1, y1; };

/** Rectangular room 8 x 6 m with a pillar and a box (well constrained) */
static const struct Segment room[] = {
  {-4, -3, 4, -3}, {4, -3, 4, 3}, {4, 3, -4, 3}, {-4, 3, -4, -3},
  {1.0, 1.0, 1.4, 1.0}, {1.4, 1.0, 1.4, 1.4}, {1.4, 1.4, 1.0, 1.4}, {1.0, 1.4, 1.0, 1.0},
  {-2.5, -1.5, -1.5, -1.5}, {-1.5, -1.5, -1.5, -2.2},
};

/** Long corridor 2 m wide: the translation along it is undetermined */
static const struct Segment corridor[] = {
  {-50, -1, 50, -1}, {-50, 1, 50, 1},
};

static unsigned int rng = 12345;
static double noise(double sigma)
{
  // sum of uniforms ~ gaussian, deterministic
  double u = 0.;
  for (int k = 0; k < 12; k++) { rng = rng * 1103515245u + 12345u; u += ((rng >> 8) & 0xffff) / 65536.; }
  return sigma * (u - 6.);
}

/** Ranges [mm] seen from pose (x, y, th): bin i at angle i deg (counter-clockwise), 0 = no return */
static void ray_cast(const struct Segment *w, int nw, double x, double y, double th, double max_range,
                     double sigma, uint16_t ranges[NB_BINS])
{
  for (int i = 0; i < NB_BINS; i++) {
    double a = th + i * DEG, dx = cos(a), dy = sin(a);
    double best = INFINITY;
    for (int k = 0; k < nw; k++) {
      double ex = w[k].x1 - w[k].x0, ey = w[k].y1 - w[k].y0;
      double den = dx * ey - dy * ex;
      if (fabs(den) < 1e-12) { continue; }
      double fx = w[k].x0 - x, fy = w[k].y0 - y;
      double t = (fx * ey - fy * ex) / den;   // along the ray
      double u = (fx * dy - fy * dx) / den;   // along the segment
      if (t > 0 && u >= 0 && u <= 1 && t < best) { best = t; }
    }
    if (best < max_range) {
      double r = best + noise(sigma);
      ranges[i] = (uint16_t)lround(r * 1000.);
    } else {
      ranges[i] = 0;
    }
  }
}

static const struct Icp2dConfig cfg = ICP2D_CONFIG_DEFAULT;
static struct Icp2dScan target, source;

/** Scans of world w from poses A (target) and B (source), match from guess = truth * perturbation */
static bool match_case(const struct Segment *w, int nw, struct Icp2dPose A, struct Icp2dPose B,
                       struct Icp2dPose perturb, double sigma, struct Icp2dResult *res, struct Icp2dPose *truth)
{
  uint16_t ra[NB_BINS], rb[NB_BINS];
  ray_cast(w, nw, A.x, A.y, A.theta, 12., sigma, ra);
  ray_cast(w, nw, B.x, B.y, B.theta, 12., sigma, rb);
  icp2d_scan_from_ranges_mm(&target, ra, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  icp2d_scan_from_ranges_mm(&source, rb, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  icp2d_scan_index(&target, cfg.max_correspondence_dist);
  *truth = icp2d_pose_between(&A, &B);
  struct Icp2dPose guess = icp2d_pose_compose(truth, &perturb);
  return icp2d_match(&source, &target, &guess, &cfg, res);
}

/*************** tests ***************/

static void test_pose(void)
{
  struct Icp2dPose a = {1.f, -2.f, 0.7f}, b = {0.3f, 0.5f, -2.9f};
  struct Icp2dPose ab = icp2d_pose_compose(&a, &b);
  struct Icp2dPose back = icp2d_pose_between(&a, &ab);
  CHECK(fabsf(back.x - b.x) < 1e-5f && fabsf(back.y - b.y) < 1e-5f && fabsf(back.theta - b.theta) < 1e-5f,
        "between(a, a*b) = (%f %f %f)", back.x, back.y, back.theta);
  CHECK(ab.theta > -(float)M_PI && ab.theta <= (float)M_PI, "angle not wrapped: %f", ab.theta);
}

static void test_scan_from_ranges(void)
{
  uint16_t r[8] = {1000, 0, 2000, 30, 13000, 1000, 1000, 1000};
  // bins 0, 2, 5, 6, 7 valid (0 = no return, 30 mm < range_min, 13 m > range_max)
  uint16_t n = icp2d_scan_from_ranges_mm(&source, r, 8, 0.f, (float)(90. * DEG), 0.05f, 12.f, 0.f);
  CHECK(n == 5, "%d points, expected 5", n);
  CHECK(fabsf(source.x[0] - 1.f) < 1e-6f && fabsf(source.y[0]) < 1e-6f, "bin 0 at (%f %f)", source.x[0], source.y[0]);
  CHECK(fabsf(source.x[1] + 2.f) < 1e-5f && fabsf(source.y[1]) < 1e-5f, "bin 2 at (%f %f)", source.x[1], source.y[1]);
  // bins 5 and 7 hit the same place as bins 1 and 3 would, bin 6 is at (-1, 0)
  CHECK(fabsf(source.x[3] + 1.f) < 1e-5f, "bin 6 at (%f %f)", source.x[3], source.y[3]);

  // voxel: 1 deg bins on a 1 m circle are 17 mm apart, so 5 cm voxels keep roughly a third
  uint16_t c[NB_BINS];
  for (int i = 0; i < NB_BINS; i++) { c[i] = 1000; }
  uint16_t all = icp2d_scan_from_ranges_mm(&source, c, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.f);
  uint16_t vox = icp2d_scan_from_ranges_mm(&source, c, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  CHECK(all == NB_BINS, "%d points without voxel", all);
  CHECK(vox > 90 && vox < 160, "%d points with 5 cm voxels", vox);
  CHECK(fabsf(source.x[0] - 1.f) < 1e-6f, "voxel did not keep the first point");
  for (int i = 0; i < vox; i++) {
    for (int j = i + 1; j < vox; j++) {
      if (lroundf(source.x[i] / 0.05f) == lroundf(source.x[j] / 0.05f) &&
          lroundf(source.y[i] / 0.05f) == lroundf(source.y[j] / 0.05f)) {
        CHECK(0, "points %d and %d in the same voxel", i, j);
        return;
      }
    }
  }
}

static void test_normals(void)
{
  // wall x = 2 seen from the origin: normals must be (+-1, 0)
  float x[40], y[40];
  for (int i = 0; i < 40; i++) { x[i] = 2.f; y[i] = -1.f + 0.05f * i; }
  icp2d_scan_from_points(&target, x, y, 40);
  icp2d_scan_index(&target, 0.5f);
  int ok = 0;
  for (int i = 0; i < 40; i++) {
    if (fabsf(fabsf(target.nx[i]) - 1.f) < 1e-4f && fabsf(target.ny[i]) < 1e-2f) { ok++; }
  }
  CHECK(ok == 40, "%d of 40 normals perpendicular to the wall", ok);

  // corridor, noiseless: far points on grazing walls are sparse, and the buckets of the hash also
  // hold far points with the same hash, which must not be taken as neighbours (regression: they
  // tilted the normals of sparse points). Every estimated normal must be perpendicular to the walls.
  uint16_t r[NB_BINS];
  ray_cast(corridor, 2, 0., 0., 0., 12., 0., r);
  icp2d_scan_from_ranges_mm(&target, r, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  icp2d_scan_index(&target, 0.5f);
  int bad = 0, tested = 0;
  for (int i = 0; i < target.n; i++) {
    if (target.nx[i] == 0.f && target.ny[i] == 0.f) { continue; }  // too sparse for a normal
    tested++;
    if (fabsf(target.nx[i]) > sinf((float)(2. * DEG))) { bad++; }
  }
  CHECK(tested > 150 && bad == 0, "%d of %d wall normals not perpendicular to the walls", bad, tested);

  // fewer points than ICP2D_NORMAL_K: zero normals
  icp2d_scan_from_points(&target, x, y, 3);
  icp2d_scan_index(&target, 0.5f);
  CHECK(target.nx[0] == 0.f && target.ny[0] == 0.f, "normal with 3 points");
}

static void test_match_room(void)
{
  struct Icp2dResult res;
  struct Icp2dPose truth;
  // keyframe-like motions (0.3 m, 0.2 rad) and dead-reckoning-like errors of the guess
  const struct { struct Icp2dPose A, B, perturb; } cases[] = {
    {{0.0f, 0.0f, 0.0f},  {0.3f, 0.0f, 0.0f},  {0.05f, -0.03f, 0.02f}},
    {{-1.0f, 0.5f, 0.6f}, {-0.8f, 0.7f, 0.8f}, {-0.10f, 0.08f, -0.05f}},
    {{2.0f, -1.0f, 2.5f}, {1.8f, -0.8f, 2.6f}, {0.20f, 0.00f, 0.10f}},
    {{0.5f, 2.0f, -1.2f}, {0.6f, 1.7f, -1.4f}, {0.00f, -0.15f, -0.12f}},
  };
  for (unsigned k = 0; k < sizeof(cases) / sizeof(cases[0]); k++) {
    bool ok = match_case(room, sizeof(room) / sizeof(room[0]), cases[k].A, cases[k].B, cases[k].perturb,
                         0.01, &res, &truth);
    CHECK(ok, "case %u: match failed", k);
    if (!ok) { continue; }
    struct Icp2dPose err = icp2d_pose_between(&truth, &res.pose);
    float et = hypotf(err.x, err.y), ea = fabsf(err.theta);
    printf("  room %u: error %.1f mm %.2f deg, %d it, inliers %.2f, rmse %.1f mm, conditioning %.2f\n",
           k, et * 1e3f, ea / (float)DEG, res.iterations, res.inlier_ratio, res.rmse * 1e3f, res.conditioning);
    CHECK(et < 0.02f && ea < (float)(0.3 * DEG), "case %u: error %.3f m %.2f deg", k, et, ea / (float)DEG);
    CHECK(res.inlier_ratio > 0.8f, "case %u: inlier ratio %.2f", k, res.inlier_ratio);
    CHECK(res.rmse < 0.02f, "case %u: rmse %.3f", k, res.rmse);
    CHECK(res.conditioning > 0.1f, "case %u: conditioning %.3f", k, res.conditioning);
    // (with some noise draws it oscillates between correspondences until max_iterations, as the
    // Python version: no check on the number of iterations)
  }

  // without noise the fit is exact
  bool ok = match_case(room, sizeof(room) / sizeof(room[0]), cases[1].A, cases[1].B, cases[1].perturb, 0.,
                       &res, &truth);
  struct Icp2dPose err = icp2d_pose_between(&truth, &res.pose);
  CHECK(ok && hypotf(err.x, err.y) < 5e-3f && fabsf(err.theta) < (float)(0.1 * DEG),
        "noiseless: error %.4f m %.3f deg", hypotf(err.x, err.y), fabsf(err.theta) / (float)DEG);
}

static void test_match_corridor(void)
{
  struct Icp2dResult res;
  struct Icp2dPose truth;
  struct Icp2dPose A = {0.f, 0.f, 0.f}, B = {0.3f, 0.1f, 0.05f}, perturb = {0.f, 0.1f, 0.05f};
  bool ok = match_case(corridor, 2, A, B, perturb, 0.01, &res, &truth);
  CHECK(ok, "corridor: match failed");
  struct Icp2dPose err = icp2d_pose_between(&truth, &res.pose);
  printf("  corridor: error across %.1f mm, %.2f deg, conditioning %.3f\n",
         fabsf(err.y) * 1e3f, fabsf(err.theta) / (float)DEG, res.conditioning);
  // across the corridor and the rotation are observable, along it is not
  CHECK(fabsf(err.y) < 0.02f && fabsf(err.theta) < (float)(0.5 * DEG), "corridor: error across %.3f m, %.2f deg",
        err.y, err.theta / (float)DEG);
  CHECK(res.conditioning < 0.02f, "corridor: conditioning %.3f, expected ~0", res.conditioning);
}

/** Indexing and matching by small steps give exactly the result of the one-call functions */
static void test_incremental(void)
{
  uint16_t ra[NB_BINS], rb[NB_BINS];
  ray_cast(room, sizeof(room) / sizeof(room[0]), -1.0, 0.5, 0.6, 12., 0.01, ra);
  ray_cast(room, sizeof(room) / sizeof(room[0]), -0.8, 0.7, 0.8, 12., 0.01, rb);
  static struct Icp2dScan t1, t2;
  icp2d_scan_from_ranges_mm(&t1, ra, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  icp2d_scan_from_ranges_mm(&source, rb, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  t2 = t1;
  icp2d_scan_index(&t1, cfg.max_correspondence_dist);
  icp2d_scan_index_start(&t2, cfg.max_correspondence_dist);
  int steps = 0;
  while (!icp2d_scan_index_step(&t2, 7)) { steps++; }
  CHECK(steps == (t2.n - 1) / 7, "%d index steps for %d points", steps, t2.n);
  CHECK(memcmp(t1.nx, t2.nx, sizeof(t1.nx)) == 0 && memcmp(t1.ny, t2.ny, sizeof(t1.ny)) == 0,
        "incremental normals differ");

  struct Icp2dPose guess = {0.15f, 0.25f, 0.15f};
  struct Icp2dResult whole, part;
  bool ok_whole = icp2d_match(&source, &t1, &guess, &cfg, &whole);
  for (uint16_t budget = 1; budget <= 7; budget += 6) {
    struct Icp2dMatch m;
    icp2d_match_start(&m, &source, &t2, &guess, &cfg);
    int calls = 1;
    while (!icp2d_match_step(&m, budget)) { calls++; }
    bool ok_part = icp2d_match_result(&m, &part);
    CHECK(ok_whole && ok_part && memcmp(&whole, &part, sizeof(whole)) == 0,
          "budget %d: incremental match differs", budget);
    // one call per budget points, plus the pass ends
    CHECK(calls >= (whole.iterations + 1) * source.n / budget, "budget %d: only %d calls", budget, calls);
  }
}

static void test_match_failures(void)
{
  struct Icp2dResult res;
  float x[5] = {1, 1, 1, 1, 1}, y[5] = {0, 0.1f, 0.2f, 0.3f, 0.4f};
  icp2d_scan_from_points(&target, x, y, 5);
  icp2d_scan_from_points(&source, x, y, 5);
  struct Icp2dPose guess = {0, 0, 0};
  CHECK(!icp2d_match(&source, &target, &guess, &cfg, &res), "target not indexed accepted");
  icp2d_scan_index(&target, 0.5f);
  CHECK(!icp2d_match(&source, &target, &guess, &cfg, &res), "5 correspondences accepted (minimum %d)",
        cfg.min_correspondences);
  // scans far apart: no correspondences
  struct Icp2dScan far;
  uint16_t ra[NB_BINS];
  ray_cast(room, sizeof(room) / sizeof(room[0]), 0, 0, 0, 12., 0., ra);
  icp2d_scan_from_ranges_mm(&far, ra, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  icp2d_scan_from_ranges_mm(&target, ra, NB_BINS, 0.f, (float)DEG, 0.05f, 12.f, 0.05f);
  icp2d_scan_index(&target, 0.5f);
  struct Icp2dPose away = {30.f, 30.f, 0.f};
  CHECK(!icp2d_match(&far, &target, &away, &cfg, &res), "match accepted with no overlap");
}

int main(void)
{
  test_pose();
  test_scan_from_ranges();
  test_normals();
  test_match_room();
  test_match_corridor();
  test_incremental();
  test_match_failures();
  printf("sizeof(struct Icp2dScan) = %zu bytes\n", sizeof(struct Icp2dScan));
  if (failures == 0) {
    printf("PASS test_icp2d (%d checks)\n", checks);
    return 0;
  }
  printf("FAILED test_icp2d: %d of %d checks\n", failures, checks);
  return 1;
}
