/*
 * Host test of the RPLIDAR module (sw/airborne/modules/lidar):
 *  - protocol: node encode/decode, descriptor, resynchronisation after garbage;
 *  - whole chain in SITL: driver start sequence -> simulated C1 -> bytes ->
 *    parser -> revolution bins/sectors, against distances known from the
 *    geometry of tests/lidar/test_world.xml;
 *  - restart after the lidar stops sending.
 * Built and run by tests/lidar/run_tests.sh (several mount configurations).
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "modules/lidar/rplidar.h"
#include "modules/lidar/rplidar_sim.h"
#include "nps_fdm.h"

double test_time = 0.;
struct NpsFdm fdm;

static int failures = 0;
static int checks = 0;

#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/*************** protocol ***************/

static void test_protocol(void)
{
  struct RplidarParser p;
  memset(&p, 0, sizeof(p));
  struct RplidarNode in, out;
  uint8_t b[RPLIDAR_NODE_LEN];

  // round trip over the whole angle and distance range
  rplidar_parser_reset(&p);
  for (uint8_t i = 0; i < RPLIDAR_DESCRIPTOR_LEN; i++) {
    CHECK(!rplidar_parse_byte(&p, rplidar_scan_descriptor[i], &out), "descriptor byte %d gave a node", i);
  }
  CHECK(p.state == RPLIDAR_PARSE_NODES, "descriptor not recognised");
  int ok = 0, n = 0;
  for (uint32_t a = 0; a < 360 * 64; a += 97) {
    in.angle_q6 = a;
    in.distance_q2 = (uint16_t)((a * 7) % 48000);
    in.quality = a % 64;
    in.start = (a % 5) == 0;
    rplidar_encode_node(&in, b);
    bool got = false;
    for (int k = 0; k < RPLIDAR_NODE_LEN; k++) {
      got = rplidar_parse_byte(&p, b[k], &out);
    }
    n++;
    if (got && out.angle_q6 == in.angle_q6 && out.distance_q2 == in.distance_q2 &&
        out.quality == in.quality && out.start == in.start) {
      ok++;
    }
  }
  CHECK(ok == n, "round trip: %d of %d nodes", ok, n);
  CHECK(p.sync_errors == 0, "round trip: %u sync errors", p.sync_errors);

  // garbage before the descriptor, and a corrupted node in the stream
  rplidar_parser_reset(&p);
  p.sync_errors = 0;
  const uint8_t garbage[] = { 0x00, 0xA5, 0xA5, 0x5A, 0x01, 0xFF, 0xA5, 0x5A, 0x05, 0x00 };
  for (size_t k = 0; k < sizeof(garbage); k++) {
    rplidar_parse_byte(&p, garbage[k], &out);
  }
  CHECK(p.state == RPLIDAR_PARSE_DESCRIPTOR, "garbage taken as descriptor");
  for (uint8_t i = 0; i < RPLIDAR_DESCRIPTOR_LEN; i++) {
    rplidar_parse_byte(&p, rplidar_scan_descriptor[i], &out);
  }
  int decoded = 0, good = 0;
  for (int i = 0; i < 20; i++) {
    in.angle_q6 = (uint16_t)(i * 1000);
    in.distance_q2 = (uint16_t)(4000 + i);
    in.quality = 47;
    in.start = (i == 0);
    rplidar_encode_node(&in, b);
    if (i == 5) {
      // node 5 loses its last two bytes and gets a byte with S == !S
      b[3] = 0x00;
      for (int k = 0; k < 3; k++) {
        if (rplidar_parse_byte(&p, b[k], &out)) { decoded++; }
      }
      continue;
    }
    for (int k = 0; k < RPLIDAR_NODE_LEN; k++) {
      if (rplidar_parse_byte(&p, b[k], &out)) {
        decoded++;
        if (out.distance_q2 == in.distance_q2 && out.angle_q6 == in.angle_q6) {
          good++;
        }
      }
    }
  }
  // the broken node costs at most the two nodes around it
  CHECK(good >= 17, "after a corrupted node: %d good nodes of 19", good);
  CHECK(p.sync_errors > 0, "corruption not counted");

  uint8_t req[2];
  CHECK(rplidar_build_request(RPLIDAR_CMD_SCAN, req) == 2 && req[0] == 0xA5 && req[1] == 0x20, "SCAN request");
}

/*************** whole chain ***************/

static void run(double seconds)
{
  const double dt = 0.001;
  static int step = 0;
  for (double t = 0.; t < seconds; t += dt) {
    test_time += dt;
    rplidar_event();
    if (++step % 100 == 0) {
      rplidar_periodic();
    }
  }
}

/** Expected sector distance [m], 0 = no return */
static void check_sector(float body_deg, float expected, const char *what)
{
  uint16_t i = (uint16_t)(body_deg * RPLIDAR_NB_SECTORS / 360.f + 0.5f) % RPLIDAR_NB_SECTORS;
  float got = rplidar.scan.sectors[i] / 1000.f;
  if (expected == 0.f) {
    CHECK(got == 0.f, "%s (sector %u): expected no return, got %.3f m", what, i, got);
  } else {
    // noise 1 cm, minimum of ~14 points per sector: a few cm low at most
    CHECK(fabsf(got - expected) < 0.05f, "%s (sector %u): expected %.3f m, got %.3f m", what, i, expected, got);
  }
}

static void set_pose(double east, double north, double heading_deg)
{
  fdm.ltpprz_pos.x = north;
  fdm.ltpprz_pos.y = east;
  fdm.ltp_to_body_eulers.psi = heading_deg * M_PI / 180.;
}

static void test_chain(void)
{
  rplidar_init();
  set_pose(0., 0., 90.);   // at the origin, facing east
  run(2.0);

  CHECK(rplidar.status == RPLIDAR_SCANNING, "status %d after 2 s", rplidar.status);
  CHECK(rplidar.nb_revs >= 15, "%u revolutions in 2 s", rplidar.nb_revs);
  CHECK(fabsf(rplidar.scan_freq - 10.f) < 0.5f, "scan frequency %.2f Hz", rplidar.scan_freq);
  CHECK(rplidar.parser.sync_errors == 0, "%u sync errors", rplidar.parser.sync_errors);
  CHECK(rplidar.restarts == 0, "%u restarts", rplidar.restarts);

  check_sector(0.f, 2.7f, "front = post at 2.7 m");
  check_sector(270.f, 5.0f, "left = north wall at 5 m");
  check_sector(180.f, 6.0f, "back = west wall at 6 m");
  check_sector(90.f, 0.f, "right = open south");
  float d = rplidar_min_distance(-20.f, 20.f);
  CHECK(fabsf(d - 2.7f) < 0.05f, "min distance in [-20, 20] deg: %.3f m", d);
  CHECK(rplidar_min_distance(80.f, 100.f) < 0.f, "min distance to the open side should be -1");

  // second pose: the bins follow the rover
  set_pose(1., 2., 0.);    // facing north
  run(0.5);
  check_sector(0.f, 3.0f, "front = north wall at 3 m");
  check_sector(270.f, 7.0f, "left = west wall at 7 m");
  check_sector(180.f, 0.f, "back = open south");

  // lidar stops sending (cable, brown-out): the driver restarts the scan
  uint32_t revs = rplidar.nb_revs;
  rplidar_sim_command(RPLIDAR_CMD_STOP);
  run(2.0);
  CHECK(rplidar.restarts >= 1, "no restart after the lidar stopped");
  CHECK(rplidar.status == RPLIDAR_SCANNING, "status %d after the restart", rplidar.status);
  CHECK(rplidar.nb_revs > revs + 5, "revolutions did not resume (%u -> %u)", revs, rplidar.nb_revs);
}

int main(void)
{
  test_protocol();
  test_chain();
  printf("%s: %d checks, %d failures (mount %.0f deg, mirror %d)\n", failures ? "FAIL" : "PASS",
         checks, failures, (double)RPLIDAR_MOUNT_ANGLE, (int)RPLIDAR_MIRROR);
  return failures ? 1 : 0;
}
