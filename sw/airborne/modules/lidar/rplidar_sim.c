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

/** @file modules/lidar/rplidar_sim.c
 *  @brief Simulated RPLIDAR C1 for NPS (see rplidar_sim.h).
 */

#include "modules/lidar/rplidar_sim.h"
#include "modules/lidar/rplidar.h"
#include "mcu_periph/sys_time.h"
#include "nps_fdm.h"

#include <glib.h>
#include <libxml/parser.h>
#include <libxml/tree.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/** World file, relative to $PAPARAZZI_HOME unless absolute */
#ifndef RPLIDAR_SIM_WORLD
#define RPLIDAR_SIM_WORLD "conf/simulator/rplidar/ucm_test.xml"
#endif

/** Revolution frequency [Hz] (C1: 8-12, typical 10) */
#ifndef RPLIDAR_SIM_SCAN_FREQ
#define RPLIDAR_SIM_SCAN_FREQ 10.f
#endif

/** Samples per second (C1: 5000) */
#ifndef RPLIDAR_SIM_SAMPLE_RATE
#define RPLIDAR_SIM_SAMPLE_RATE 5000.f
#endif

/** Maximum range [m] (C1: 12 m on white targets) */
#ifndef RPLIDAR_SIM_MAX_RANGE
#define RPLIDAR_SIM_MAX_RANGE 12.f
#endif

/** Standard deviation of the distance noise [m] */
#ifndef RPLIDAR_SIM_NOISE
#define RPLIDAR_SIM_NOISE 0.01f
#endif

#define SIM_MIN_RANGE   0.05   // m, closer is no return, like the device
#define SIM_QUALITY     47     // typical quality of a valid C1 point
#define SIM_MAX_BACKLOG 0.2    // s of samples generated at most per call

struct Circle { double x, y, r; };
struct Segment { double x1, y1, x2, y2; };

static struct {
  // device state
  bool scanning;
  uint8_t desc_idx;          ///< descriptor bytes already sent
  double angle;              ///< current device angle [deg]
  double t_sample;           ///< time of the last generated sample [s]
  // world
  char path[1024];
  time_t mtime;
  double t_check;
  struct Circle *circles;
  int nb_circles;
  struct Segment *segments;
  int nb_segments;
} sim;

/*************** World file ***************/

static double prop_d(xmlNodePtr n, const char *name, bool *ok)
{
  xmlChar *v = xmlGetProp(n, (const xmlChar *)name);
  if (v == NULL) {
    *ok = false;
    return 0.;
  }
  double d = g_ascii_strtod((const char *)v, NULL);
  xmlFree(v);
  return d;
}

static void add_segment(double x1, double y1, double x2, double y2)
{
  sim.segments = realloc(sim.segments, (sim.nb_segments + 1) * sizeof(struct Segment));
  sim.segments[sim.nb_segments++] = (struct Segment) { x1, y1, x2, y2 };
}

static void add_circle(double x, double y, double r)
{
  sim.circles = realloc(sim.circles, (sim.nb_circles + 1) * sizeof(struct Circle));
  sim.circles[sim.nb_circles++] = (struct Circle) { x, y, r };
}

static void add_polygon(xmlNodePtr poly)
{
  bool closed = true;
  xmlChar *c = xmlGetProp(poly, (const xmlChar *)"closed");
  if (c != NULL) {
    closed = !(xmlStrcasecmp(c, (const xmlChar *)"false") == 0 || xmlStrcmp(c, (const xmlChar *)"0") == 0);
    xmlFree(c);
  }
  double fx = 0, fy = 0, px = 0, py = 0;
  int n = 0;
  for (xmlNodePtr p = poly->children; p != NULL; p = p->next) {
    if (p->type != XML_ELEMENT_NODE || xmlStrcmp(p->name, (const xmlChar *)"point") != 0) {
      continue;
    }
    bool ok = true;
    double x = prop_d(p, "x", &ok), y = prop_d(p, "y", &ok);
    if (!ok) {
      fprintf(stderr, "RPLIDAR sim: <point> without x or y, ignored\n");
      continue;
    }
    if (n == 0) {
      fx = x; fy = y;
    } else {
      add_segment(px, py, x, y);
    }
    px = x; py = y;
    n++;
  }
  if (closed && n > 2) {
    add_segment(px, py, fx, fy);
  }
}

static void free_world(void)
{
  free(sim.circles);
  free(sim.segments);
  sim.circles = NULL;
  sim.segments = NULL;
  sim.nb_circles = sim.nb_segments = 0;
}

static void load_world(void)
{
  free_world();
  xmlDocPtr doc = xmlReadFile(sim.path, NULL, XML_PARSE_NONET);
  if (doc == NULL) {
    fprintf(stderr, "RPLIDAR sim: cannot read world file %s, no obstacles\n", sim.path);
    return;
  }
  xmlNodePtr root = xmlDocGetRootElement(doc);
  for (xmlNodePtr n = root ? root->children : NULL; n != NULL; n = n->next) {
    if (n->type != XML_ELEMENT_NODE) {
      continue;
    }
    bool ok = true;
    if (xmlStrcmp(n->name, (const xmlChar *)"circle") == 0) {
      double x = prop_d(n, "x", &ok), y = prop_d(n, "y", &ok), r = prop_d(n, "r", &ok);
      if (ok && r > 0.) {
        add_circle(x, y, r);
      } else {
        fprintf(stderr, "RPLIDAR sim: <circle> needs x, y and r > 0, ignored (line %d)\n", n->line);
      }
    } else if (xmlStrcmp(n->name, (const xmlChar *)"segment") == 0) {
      double x1 = prop_d(n, "x1", &ok), y1 = prop_d(n, "y1", &ok);
      double x2 = prop_d(n, "x2", &ok), y2 = prop_d(n, "y2", &ok);
      if (ok) {
        add_segment(x1, y1, x2, y2);
      } else {
        fprintf(stderr, "RPLIDAR sim: <segment> needs x1, y1, x2, y2, ignored (line %d)\n", n->line);
      }
    } else if (xmlStrcmp(n->name, (const xmlChar *)"polygon") == 0) {
      add_polygon(n);
    } else {
      fprintf(stderr, "RPLIDAR sim: unknown element <%s> ignored (line %d)\n", (const char *)n->name, n->line);
    }
  }
  xmlFreeDoc(doc);
  printf("RPLIDAR sim: %d circles and %d segments from %s\n", sim.nb_circles, sim.nb_segments, sim.path);
  fflush(stdout);
}

/** Reload the world when the file changes */
static void check_world(double now)
{
  if (now - sim.t_check < 1.0 && sim.t_check != 0.) {
    return;
  }
  sim.t_check = now;
  struct stat st;
  time_t mtime = (stat(sim.path, &st) == 0) ? st.st_mtime : 0;
  if (mtime != sim.mtime) {
    sim.mtime = mtime;
    load_world();
  }
}

/*************** Ray casting ***************/

/** Distance along the unit ray (ox,oy)+t(ux,uy) to the nearest obstacle, or -1 */
static double cast_ray(double ox, double oy, double ux, double uy)
{
  double best = -1.;
  for (int i = 0; i < sim.nb_circles; i++) {
    const struct Circle *c = &sim.circles[i];
    double fx = ox - c->x, fy = oy - c->y;
    double b = fx * ux + fy * uy;
    double disc = b * b - (fx * fx + fy * fy - c->r * c->r);
    if (disc < 0.) {
      continue;
    }
    double s = sqrt(disc);
    double t = -b - s;
    if (t < 0.) {
      t = -b + s;   // lidar inside the circle
    }
    if (t >= 0. && (best < 0. || t < best)) {
      best = t;
    }
  }
  for (int i = 0; i < sim.nb_segments; i++) {
    const struct Segment *g = &sim.segments[i];
    double ex = g->x2 - g->x1, ey = g->y2 - g->y1;
    double den = ux * ey - uy * ex;
    if (fabs(den) < 1e-12) {
      continue;     // parallel
    }
    double wx = g->x1 - ox, wy = g->y1 - oy;
    double t = (wx * ey - wy * ex) / den;
    double s = (wx * uy - wy * ux) / den;
    if (t >= 0. && s >= 0. && s <= 1. && (best < 0. || t < best)) {
      best = t;
    }
  }
  return best;
}

static double gauss(void)
{
  double u1 = (rand() + 1.) / (RAND_MAX + 2.);
  double u2 = (rand() + 1.) / (RAND_MAX + 2.);
  return sqrt(-2. * log(u1)) * cos(2. * M_PI * u2);
}

/** Distance [m] measured at device angle a_dev [deg], 0 if no return */
static double measure(double a_dev)
{
  // device angle -> body angle, as the driver does in reverse
  double a_body = (RPLIDAR_MIRROR ? -a_dev : a_dev) + RPLIDAR_MOUNT_ANGLE;
  double heading = fdm.ltp_to_body_eulers.psi + a_body * M_PI / 180.;
  // ltpprz is NED from the flight plan origin; the world is ENU
  double ox = fdm.ltpprz_pos.y, oy = fdm.ltpprz_pos.x;
  double d = cast_ray(ox, oy, sin(heading), cos(heading));
  if (d < 0.) {
    return 0.;
  }
  d += RPLIDAR_SIM_NOISE * gauss();
  if (d < SIM_MIN_RANGE || d > RPLIDAR_SIM_MAX_RANGE) {
    return 0.;
  }
  return d;
}

/*************** Device ***************/

void rplidar_sim_init(void)
{
  memset(&sim, 0, sizeof(sim));
  const char *w = getenv("RPLIDAR_SIM_WORLD");
  if (w == NULL || w[0] == '\0') {
    w = RPLIDAR_SIM_WORLD;
  }
  const char *home = getenv("PAPARAZZI_HOME");
  if (w[0] == '/' || home == NULL) {
    snprintf(sim.path, sizeof(sim.path), "%s", w);
  } else {
    snprintf(sim.path, sizeof(sim.path), "%s/%s", home, w);
  }
  sim.mtime = -1;
  srand(1234);
}

void rplidar_sim_command(uint8_t cmd)
{
  switch (cmd) {
    case RPLIDAR_CMD_SCAN:
      sim.scanning = true;
      sim.desc_idx = 0;
      sim.angle = 0.;
      sim.t_sample = get_sys_time_float();
      break;
    case RPLIDAR_CMD_STOP:
    case RPLIDAR_CMD_RESET:
      sim.scanning = false;
      break;
    default:
      break;
  }
}

uint16_t rplidar_sim_read(uint8_t *buf, uint16_t max)
{
  if (!sim.scanning) {
    return 0;
  }
  double now = get_sys_time_float();
  check_world(now);

  uint16_t n = 0;
  while (sim.desc_idx < RPLIDAR_DESCRIPTOR_LEN && n < max) {
    buf[n++] = rplidar_scan_descriptor[sim.desc_idx++];
  }

  const double dt = 1. / RPLIDAR_SIM_SAMPLE_RATE;
  const double dangle = 360. * RPLIDAR_SIM_SCAN_FREQ / RPLIDAR_SIM_SAMPLE_RATE;
  if (now - sim.t_sample > SIM_MAX_BACKLOG) {
    sim.t_sample = now - SIM_MAX_BACKLOG;
  }
  while (n + RPLIDAR_NODE_LEN <= max && sim.t_sample + dt <= now) {
    sim.t_sample += dt;
    struct RplidarNode node = { 0 };
    sim.angle += dangle;
    if (sim.angle >= 360.) {
      sim.angle -= 360.;
      node.start = true;
    }
    double d = measure(sim.angle);
    node.angle_q6 = (uint16_t)(sim.angle * 64.) % (360 * 64);
    node.distance_q2 = (uint16_t)(d * 4000. + 0.5);
    node.quality = (d > 0.) ? SIM_QUALITY : 0;
    rplidar_encode_node(&node, &buf[n]);
    n += RPLIDAR_NODE_LEN;
  }
  return n;
}
