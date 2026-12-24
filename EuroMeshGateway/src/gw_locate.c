/*
 * gw_locate.c — Works in a local flat plane (equirectangular, metres) around
 * the first anchor.
 */

#include <math.h>

#include "gw_locate.h"

#define M_PER_DEG        (6371000.0 * 3.14159265358979323846 / 180.0)
#define DEG_TO_RAD       (3.14159265358979323846 / 180.0)
#define MAX_ITERATIONS   20
/* Anchors are collinear if their narrow axis is this small (squared ratio). */
#define COLLINEAR_RATIO  1e-3

double gw_locate_distance(double rssi_dbm, double ref_dbm, double path_n)
{
    double d = pow(10.0, (ref_dbm - rssi_dbm) / (10.0 * path_n));

    if (!(d >= GW_LOCATE_MIN_M)) {
        return GW_LOCATE_MIN_M;
    }
    return d > GW_LOCATE_MAX_M ? GW_LOCATE_MAX_M : d;
}

static double wrap_deg(double d)
{
    if (d > 180.0) {
        return d - 360.0;
    }
    return d < -180.0 ? d + 360.0 : d;
}

/* Weighted sum of squared range errors at (x, y). */
static double cost(const double *ax, const double *ay, const double *d,
                   uint8_t n, double x, double y)
{
    double  sum = 0.0;
    uint8_t i;

    for (i = 0U; i < n; i++) {
        double r = hypot(x - ax[i], y - ay[i]) - d[i];
        sum += r * r / (d[i] * d[i]);
    }
    return sum;
}

/* Weighted Gauss-Newton from (*x, *y).  False if the system is singular. */
static bool gauss_newton(const double *ax, const double *ay, const double *d,
                         uint8_t n, double *x, double *y)
{
    int iter;

    for (iter = 0; iter < MAX_ITERATIONS; iter++) {
        double  hxx = 0.0, hxy = 0.0, hyy = 0.0, gx = 0.0, gy = 0.0;
        double  det, sx, sy, before, scale = 1.0;
        uint8_t i;

        for (i = 0U; i < n; i++) {
            double dx = *x - ax[i], dy = *y - ay[i];
            double r  = hypot(dx, dy);
            double w  = 1.0 / (d[i] * d[i]);

            if (r < 1e-6) {
                continue; /* no direction on top of an anchor */
            }
            dx /= r;
            dy /= r;
            hxx += w * dx * dx;
            hxy += w * dx * dy;
            hyy += w * dy * dy;
            gx  += w * dx * (r - d[i]);
            gy  += w * dy * (r - d[i]);
        }
        det = hxx * hyy - hxy * hxy;
        if (!(det > 1e-9 * (hxx + hyy) * (hxx + hyy))) {
            return false;
        }
        sx = (hyy * gx - hxy * gy) / det;
        sy = (hxx * gy - hxy * gx) / det;

        /* Halve the step until it improves. */
        before = cost(ax, ay, d, n, *x, *y);
        while (scale > 0.01
               && cost(ax, ay, d, n, *x - scale * sx, *y - scale * sy)
                  > before) {
            scale *= 0.5;
        }
        if (scale <= 0.01) {
            break;
        }
        *x -= scale * sx;
        *y -= scale * sy;
        if (hypot(scale * sx, scale * sy) < 0.01) {
            break;
        }
    }
    return true;
}

bool gw_locate_solve(const gw_anchor_t *a, uint8_t n, gw_estimate_t *out)
{
    double  ax[GW_LOCATE_MAX_ANCHORS], ay[GW_LOCATE_MAX_ANCHORS];
    double  d[GW_LOCATE_MAX_ANCHORS];
    double  cos_lat, x = 0.0, y = 0.0;
    uint8_t i;

    if (n == 0U) {
        return false;
    }
    if (n > GW_LOCATE_MAX_ANCHORS) {
        n = GW_LOCATE_MAX_ANCHORS;
    }

    cos_lat = cos(a[0].lat_deg * DEG_TO_RAD);
    if (cos_lat < 1e-6) {
        cos_lat = 1e-6;
    }
    for (i = 0U; i < n; i++) {
        ax[i] = wrap_deg(a[i].lon_deg - a[0].lon_deg) * M_PER_DEG * cos_lat;
        ay[i] = (a[i].lat_deg - a[0].lat_deg) * M_PER_DEG;
        d[i]  = a[i].dist_m > GW_LOCATE_MIN_M ? a[i].dist_m : GW_LOCATE_MIN_M;
    }

    if (n == 1U) {
        out->quality  = GW_LOC_WITHIN;
        out->radius_m = d[0];
    } else if (n == 2U) {
        double w0 = 1.0 / d[0], w1 = 1.0 / d[1];

        x = (w0 * ax[0] + w1 * ax[1]) / (w0 + w1);
        y = (w0 * ay[0] + w1 * ay[1]) / (w0 + w1);
        out->quality  = GW_LOC_AREA;
        out->radius_m = d[0] < d[1] ? d[0] : d[1];
    } else {
        double  mx = 0.0, my = 0.0, cx = 0.0, cy = 0.0, wsum = 0.0;
        double  sxx = 0.0, sxy = 0.0, syy = 0.0, span = 0.0;
        double  tr, det, sq = 0.0;
        uint8_t k;

        for (i = 0U; i < n; i++) {
            double w = 1.0 / (d[i] * d[i]);

            mx   += ax[i] / n;
            my   += ay[i] / n;
            cx   += w * ax[i];
            cy   += w * ay[i];
            wsum += w;
            for (k = 0U; k < i; k++) {
                double s = hypot(ax[i] - ax[k], ay[i] - ay[k]);
                span = s > span ? s : span;
            }
        }
        cx /= wsum;
        cy /= wsum;
        for (i = 0U; i < n; i++) {
            sxx += (ax[i] - mx) * (ax[i] - mx);
            sxy += (ax[i] - mx) * (ay[i] - my);
            syy += (ay[i] - my) * (ay[i] - my);
        }
        tr  = sxx + syy;
        det = sxx * syy - sxy * sxy;

        /* det / tr^2 approximates the ratio of the two eigenvalues. */
        x = cx;
        y = cy;
        out->quality = GW_LOC_AREA;
        if (det > COLLINEAR_RATIO * tr * tr
            && gauss_newton(ax, ay, d, n, &x, &y)
            && hypot(x - mx, y - my) <= 2.0 * span) {
            out->quality = GW_LOC_FIX;
        } else {
            x = cx; /* singular, collinear or diverged */
            y = cy;
        }
        for (i = 0U; i < n; i++) {
            double r = hypot(x - ax[i], y - ay[i]) - d[i];
            sq += r * r;
        }
        out->radius_m = sqrt(sq / n);
    }

    out->lat_deg = a[0].lat_deg + y / M_PER_DEG;
    out->lon_deg = wrap_deg(a[0].lon_deg + x / (M_PER_DEG * cos_lat));
    return true;
}
