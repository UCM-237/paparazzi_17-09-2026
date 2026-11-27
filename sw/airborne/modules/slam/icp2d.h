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

/** @file modules/slam/icp2d.h
 *  @brief Point-to-line ICP between two 2D lidar scans, for a microcontroller.
 *
 *  Same algorithm and quality measures as the offline SLAM of pprz-rover-slam
 *  (graphslam_gnss.core.scan_matching):
 *   - scan: polar ranges -> points, voxel downsampling, normals from the
 *     k nearest neighbours (smallest eigenvector of their covariance);
 *   - match: Gauss-Newton on sum(((R p + t - q) . n)^2), q the nearest target
 *     point within max_correspondence_dist, until the increment is below
 *     convergence_eps;
 *   - quality: inlier ratio, point-to-line RMSE of the inliers and
 *     conditioning of the translation (smallest eigenvalue of mean n n^T).
 *
 *  The nearest neighbour searches use a spatial hash of square cells instead of
 *  a k-d tree: exact within the search radius, no allocation, O(n) to build.
 *  Everything is single precision (Cortex-M4F FPU) and static: a scan takes
 *  about 7 kB with the default sizes. No dependency on the rest of paparazzi,
 *  so it is also built on a PC for tests and validation.
 *
 *  Indexing and matching are also incremental (_start, then _step with a budget
 *  of points until it returns true), so that a bare metal main loop can spread
 *  the work over its event calls; icp2d_scan_index and icp2d_match are loops
 *  over them, so both paths run the same code.
 */

#ifndef ICP2D_H
#define ICP2D_H

#include <stdbool.h>
#include <stdint.h>

/** Maximum points of a scan (RPLIDAR: 360 bins) */
#ifndef ICP2D_MAX_POINTS
#define ICP2D_MAX_POINTS 360
#endif

/** Buckets of the spatial hash (power of two) */
#ifndef ICP2D_HASH_SIZE
#define ICP2D_HASH_SIZE 256
#endif

/** Neighbours used for each normal (including the point itself) */
#ifndef ICP2D_NORMAL_K
#define ICP2D_NORMAL_K 5
#endif

/** SE(2) pose or transformation */
struct Icp2dPose {
  float x;      ///< [m]
  float y;      ///< [m]
  float theta;  ///< [rad]
};

struct Icp2dConfig {
  uint16_t max_iterations;
  float max_correspondence_dist;  ///< [m], correspondences farther away are ignored
  float convergence_eps;          ///< stop when |dt| and |dtheta| are below
  uint16_t min_correspondences;   ///< fail with fewer correspondences in an iteration
  float inlier_dist;              ///< [m], distance for a point to count as inlier
};

/** Defaults of graphslam_gnss.core.scan_matching.ICPConfig */
#define ICP2D_CONFIG_DEFAULT { 30, 0.5f, 1e-5f, 10, 0.1f }

struct Icp2dResult {
  struct Icp2dPose pose;   ///< pose of the source scan in the target frame
  float inlier_ratio;      ///< fraction of source points within inlier_dist of the target
  float rmse;              ///< [m], point-to-line RMS error of the inliers (INFINITY if none)
  float conditioning;      ///< 0 = translation undetermined in some direction, 0.5 = well constrained
  uint16_t iterations;     ///< Gauss-Newton iterations done
  uint16_t correspondences;///< correspondences in the last iteration
};

/** A scan: points and, once indexed, normals and spatial hash */
struct Icp2dScan {
  uint16_t n;                       ///< number of points
  uint16_t normals_done;            ///< normals computed so far (incremental indexing)
  bool indexed;                     ///< hash and normals built (needed to be a target)
  float cell;                       ///< [m], hash cell size
  float x[ICP2D_MAX_POINTS];
  float y[ICP2D_MAX_POINTS];
  float nx[ICP2D_MAX_POINTS];       ///< unit normal, (0, 0) if it could not be estimated
  float ny[ICP2D_MAX_POINTS];
  int16_t next[ICP2D_MAX_POINTS];   ///< next point in the same bucket, -1 at the end
  int16_t head[ICP2D_HASH_SIZE];    ///< first point of each bucket, -1 if empty
};

/** Empty scan */
extern void icp2d_scan_reset(struct Icp2dScan *s);

/** Fill a scan from polar ranges, as graphslam_gnss.core.scan_matching.laser_to_pointcloud.
 *  Range i is at angle angle_min + i * angle_inc (counter-clockwise, x forward);
 *  ranges outside (range_min, range_max) are dropped (0 = no return).
 *  With voxel > 0 only the first point of each voxel x voxel cell is kept.
 *  @return number of points */
extern uint16_t icp2d_scan_from_ranges_mm(struct Icp2dScan *s, const uint16_t *ranges_mm, uint16_t nb,
    float angle_min, float angle_inc, float range_min, float range_max, float voxel);

/** Fill a scan from cartesian points (at most ICP2D_MAX_POINTS are kept). @return number of points */
extern uint16_t icp2d_scan_from_points(struct Icp2dScan *s, const float *x, const float *y, uint16_t n);

/** Build the spatial hash (cells of `cell` m) and the normals, so that the scan can be a target.
 *  `cell` must be at least the largest search distance (max_correspondence_dist, inlier_dist). */
extern void icp2d_scan_index(struct Icp2dScan *s, float cell);

/** Incremental icp2d_scan_index: hash now, then the normals by steps of at most `budget` points.
 *  @return true when the scan is indexed */
extern void icp2d_scan_index_start(struct Icp2dScan *s, float cell);
extern bool icp2d_scan_index_step(struct Icp2dScan *s, uint16_t budget);

/** State of an incremental match */
struct Icp2dMatch {
  const struct Icp2dScan *source;
  const struct Icp2dScan *target;
  struct Icp2dConfig config;
  struct Icp2dPose T;         ///< current estimate
  float c, s;                 ///< cos, sin of T.theta for the current pass
  uint8_t phase;
  uint16_t iterations;
  uint16_t correspondences;   ///< of the last Gauss-Newton pass
  uint16_t next;              ///< next source point of the current pass
  uint16_t count;             ///< correspondences or inliers of the current pass
  float H[6];                 ///< normal equations, upper triangle (00 01 02 11 12 22)
  float g[3];
  float sum_r2, sxx, sxy, syy;
  struct Icp2dResult result;
};

/** Incremental icp2d_match: start, then step by at most `budget` source points per call until it
 *  returns true; the result (if the match succeeded) is in icp2d_match_result */
extern void icp2d_match_start(struct Icp2dMatch *m, const struct Icp2dScan *source,
                              const struct Icp2dScan *target, const struct Icp2dPose *guess,
                              const struct Icp2dConfig *config);
extern bool icp2d_match_step(struct Icp2dMatch *m, uint16_t budget);
extern bool icp2d_match_result(const struct Icp2dMatch *m, struct Icp2dResult *result);

/** Match `source` against the indexed `target`, starting from `guess`.
 *  @return false if there are not enough correspondences (result not valid) */
extern bool icp2d_match(const struct Icp2dScan *source, const struct Icp2dScan *target,
                        const struct Icp2dPose *guess, const struct Icp2dConfig *config,
                        struct Icp2dResult *result);

/** a * b (b expressed in the frame of a) */
extern struct Icp2dPose icp2d_pose_compose(const struct Icp2dPose *a, const struct Icp2dPose *b);

/** a^-1 * b (b expressed in the frame of a) */
extern struct Icp2dPose icp2d_pose_between(const struct Icp2dPose *a, const struct Icp2dPose *b);

#endif /* ICP2D_H */
