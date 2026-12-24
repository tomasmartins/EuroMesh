/*
 * test_locate.c — gw_locate (pure math) and gw_heard (tables).
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "emesh_node_caps.h"
#include "emesh_packet_types.h"
#include "gw_heard.h"
#include "gw_locate.h"

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
    exit(1); } } while (0)

#define M_PER_DEG  111194.9266
#define LAT0       38.72    /* Lisbon */
#define LON0       (-9.14)

static double cos0(void)
{
    return cos(LAT0 * 3.14159265358979323846 / 180.0);
}

/* A point x metres east and y metres north of the origin. */
static gw_anchor_t at(double x, double y, double dist)
{
    gw_anchor_t a;

    a.lat_deg = LAT0 + y / M_PER_DEG;
    a.lon_deg = LON0 + x / (M_PER_DEG * cos0());
    a.dist_m  = dist;
    return a;
}

/* Metres from the estimate to (x, y). */
static double err(const gw_estimate_t *e, double x, double y)
{
    gw_anchor_t p = at(x, y, 0.0);

    return hypot((e->lon_deg - p.lon_deg) * M_PER_DEG * cos0(),
                 (e->lat_deg - p.lat_deg) * M_PER_DEG);
}

static void test_exact(void)
{
    static const double ap[4][2] = { {0, 0}, {900, 50}, {200, 800}, {850, 900} };
    static const double tp[3][2] = { {400, 300}, {100, 600}, {700, 750} };
    gw_anchor_t   a[4];
    gw_estimate_t e;
    int           t, i, n;

    for (n = 3; n <= 4; n++) {
        for (t = 0; t < 3; t++) {
            for (i = 0; i < n; i++) {
                a[i] = at(ap[i][0], ap[i][1], hypot(tp[t][0] - ap[i][0],
                                                    tp[t][1] - ap[i][1]));
            }
            CHECK(gw_locate_solve(a, (uint8_t)n, &e));
            CHECK(e.quality == GW_LOC_FIX);
            CHECK(err(&e, tp[t][0], tp[t][1]) < 2.0);
            CHECK(e.radius_m < 2.0);
        }
    }
}

static void test_noise(void)
{
    static const double ap[4][2] = { {0, 0}, {900, 50}, {200, 800}, {850, 900} };
    double span = hypot(850, 900); /* largest anchor separation or more */
    int    run;

    srand(1);
    for (run = 0; run < 2000; run++) {
        gw_anchor_t   a[4];
        gw_estimate_t e;
        double        tx = rand() % 900, ty = rand() % 900;
        int           n = 3 + run % 2, i;

        for (i = 0; i < n; i++) {
            double k = 0.7 + 0.6 * ((double)rand() / RAND_MAX);
            a[i] = at(ap[i][0], ap[i][1],
                      k * hypot(tx - ap[i][0], ty - ap[i][1]));
        }
        CHECK(gw_locate_solve(a, (uint8_t)n, &e));
        CHECK(isfinite(e.lat_deg) && isfinite(e.lon_deg)
              && isfinite(e.radius_m));
        CHECK(err(&e, 450, 450) <= 2.0 * span);
    }
}

static void test_degenerate(void)
{
    gw_anchor_t   a[3];
    gw_estimate_t e;

    CHECK(!gw_locate_solve(a, 0U, &e));

    a[0] = at(0, 0, 300);
    CHECK(gw_locate_solve(a, 1U, &e));
    CHECK(e.quality == GW_LOC_WITHIN && err(&e, 0, 0) < 0.1);
    CHECK(fabs(e.radius_m - 300.0) < 0.1);

    a[1] = at(1000, 0, 700);
    CHECK(gw_locate_solve(a, 2U, &e));
    CHECK(e.quality == GW_LOC_AREA && err(&e, 300, 0) < 1.0);
    CHECK(fabs(e.radius_m - 300.0) < 0.1);

    /* Collinear. */
    a[2] = at(2000, 0, 1600);
    CHECK(gw_locate_solve(a, 3U, &e));
    CHECK(e.quality == GW_LOC_AREA && isfinite(e.radius_m));
    CHECK(err(&e, 1000, 0) <= 1000.0);

    /* Coincident. */
    a[1] = a[0];
    a[2] = a[0];
    CHECK(gw_locate_solve(a, 3U, &e));
    CHECK(e.quality == GW_LOC_AREA && err(&e, 0, 0) < 0.1);
    CHECK(gw_locate_solve(a, 2U, &e));
    CHECK(err(&e, 0, 0) < 0.1);
}

static void test_distance(void)
{
    CHECK(fabs(gw_locate_distance(-55, -25, 3.0) - 10.0) < 1e-9);
    CHECK(gw_locate_distance(0, -25, 3.0) == 1.0);
    CHECK(gw_locate_distance(-300, -25, 3.0) == 20000.0);
}

static void observe(gw_heard_t *h, uint8_t type, uint8_t ttl, uint32_t src,
                    float rssi, uint64_t now)
{
    emesh_frame_header_t hdr;

    memset(&hdr, 0, sizeof(hdr));
    hdr.type = type;
    hdr.ttl = ttl;
    hdr.src_id = src;
    gw_heard_observe(h, &hdr, rssi, 7.0f, now);
}

static void test_heard(void)
{
    gw_heard_t       h;
    nb_adv_payload_t adv;
    gw_heard_obs_t   obs[GW_HEARD_REPORTERS];
    uint32_t         ids[GW_HEARD_MAX];
    uint32_t         i;

    gw_heard_init(&h, 1U);

    /* Ourselves: never listed. */
    observe(&h, EMESH_PACKET_TYPE_DATA, 7, 1U, -50, 1000);
    CHECK(gw_heard_build_adv(&h, 1000, &adv) == 0U);

    /* Forwarded frames neither add nor change anything. */
    observe(&h, EMESH_PACKET_TYPE_DATA, 6, 2U, -50, 1000);
    CHECK(gw_heard_find(&h, 2U, 1000) == NULL);
    observe(&h, EMESH_PACKET_TYPE_DATA, 7, 2U, -80, 1000);
    observe(&h, EMESH_PACKET_TYPE_DATA, 6, 2U, -20, 2000);
    CHECK(gw_heard_find(&h, 2U, 2000)->rssi_dbm == -80.0f);
    observe(&h, EMESH_PACKET_TYPE_DATA, 7, 2U, -60, 3000);
    CHECK(gw_heard_find(&h, 2U, 3000)->rssi_dbm == -75.0f);
    observe(&h, EMESH_PACKET_TYPE_BEACON, 1, 3U, -90, 4000);
    CHECK(gw_heard_find(&h, 3U, 4000) != NULL);

    /* Age. */
    CHECK(gw_heard_find(&h, 2U, 3000 + GW_HEARD_AGE_MS) == NULL);

    /* Non-gateways first, most recent first, at most 8. */
    gw_heard_init(&h, 1U);
    for (i = 0; i < 20; i++) {
        observe(&h, EMESH_PACKET_TYPE_DATA, 7, 100U + i, -80, 1000 + i);
    }
    observe(&h, EMESH_PACKET_TYPE_BEACON, 7, 50U, -70, 2000);
    gw_heard_set_info(&h, 50U, EMESH_NODE_TIER_GATEWAY, 0U);
    CHECK(gw_heard_build_adv(&h, 2000, &adv) == 8U);
    for (i = 0; i < 8; i++) {
        CHECK(adv.entries[i].node_id == 119U - i);
    }
    CHECK(gw_heard_targets(&h, 2000, ids, GW_HEARD_MAX) == 15U);

    /* Reports: replaced per reporter, aged, positions kept. */
    gw_heard_init(&h, 1U);
    memset(&adv, 0, sizeof(adv));
    adv.entry_count = 2U;
    adv.entries[0].node_id = 7U;
    adv.entries[0].rssi_dbm = -90;
    adv.entries[1].node_id = 1U; /* us: not a target */
    gw_heard_set_position(&h, 9U, 38.7, -9.1, 500);
    gw_heard_set_position(&h, 8U, 99.0, 0.0, 500); /* out of range */
    gw_heard_report(&h, 9U, &adv, 1000);
    gw_heard_report(&h, 8U, &adv, 1000);
    CHECK(gw_heard_targets(&h, 1000, ids, GW_HEARD_MAX) == 1U && ids[0] == 7U);
    CHECK(gw_heard_reports(&h, 7U, 1000, obs, GW_HEARD_REPORTERS) == 2U);
    CHECK(obs[0].reporter == 9U && obs[0].has_pos && obs[0].rssi_dbm == -90);
    CHECK(obs[1].reporter == 8U && !obs[1].has_pos);
    adv.entry_count = 0U;
    gw_heard_report(&h, 8U, &adv, 2000);
    CHECK(gw_heard_reports(&h, 7U, 2000, obs, GW_HEARD_REPORTERS) == 1U);
    CHECK(gw_heard_reports(&h, 7U, 1000 + GW_HEARD_AGE_MS, obs,
                           GW_HEARD_REPORTERS) == 0U);
}

int main(void)
{
    test_exact();
    test_noise();
    test_degenerate();
    test_distance();
    test_heard();
    printf("test_locate: ok\n");
    return 0;
}
