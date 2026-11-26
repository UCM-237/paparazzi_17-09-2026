/* Host stub: the test drives the time */
#ifndef SYS_TIME_H
#define SYS_TIME_H
#include <stdint.h>
extern double test_time;
static inline float get_sys_time_float(void) { return (float)test_time; }
static inline uint32_t get_sys_time_msec(void) { return (uint32_t)(test_time * 1000. + 0.5); }
#endif
