/* Host stub: only the pose fields used by rplidar_sim.c */
#ifndef NPS_FDM_H
#define NPS_FDM_H
struct NpsFdm {
  struct { double x, y, z; } ltpprz_pos;              /* NED from the flight plan origin */
  struct { double phi, theta, psi; } ltp_to_body_eulers;
};
extern struct NpsFdm fdm;
#endif
