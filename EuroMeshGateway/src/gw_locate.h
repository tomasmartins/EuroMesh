/*
 * gw_locate.h — Position estimate from RSSI ranges.  Pure math, no I/O.
 *
 * RSSI ranging is commonly wrong by a factor of 2-3: every result is an
 * estimate.
 */

#ifndef GW_LOCATE_H
#define GW_LOCATE_H

#include <stdbool.h>
#include <stdint.h>

#define GW_LOCATE_MAX_ANCHORS  9U       /* ourselves + 8 reporters */
#define GW_LOCATE_REF_DBM      (-25.0)  /* RSSI at 1 m             */
#define GW_LOCATE_PATH_N       3.0      /* path-loss exponent      */
#define GW_LOCATE_MIN_M        1.0
#define GW_LOCATE_MAX_M        20000.0

typedef struct {
    double lat_deg;
    double lon_deg;
    double dist_m;
} gw_anchor_t;

typedef enum {
    GW_LOC_WITHIN, /* 1 anchor: within radius of it           */
    GW_LOC_AREA,   /* 2 anchors, or geometry too poor to solve */
    GW_LOC_FIX,    /* 3 or more anchors                        */
} gw_loc_quality_t;

typedef struct {
    double           lat_deg;
    double           lon_deg;
    double           radius_m;
    gw_loc_quality_t quality;
} gw_estimate_t;

/* Log-distance path-loss model, clamped to 1..20000 m. */
double gw_locate_distance(double rssi_dbm, double ref_dbm, double path_n);

/* False if n is 0.  Only the first GW_LOCATE_MAX_ANCHORS are used. */
bool gw_locate_solve(const gw_anchor_t *a, uint8_t n, gw_estimate_t *out);

#endif /* GW_LOCATE_H */
