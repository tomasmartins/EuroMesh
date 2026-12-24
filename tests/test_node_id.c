/*
 * test_node_id.c — Node ID sources, using a fake /proc and /sys tree.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "emesh_node_caps.h"

#define ROOT "build/idroot"

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
    exit(1); } } while (0)

static const char *const FILES[] = {
    "/proc/cpuinfo", "/proc/device-tree/serial-number",
    "/sys/class/net/end0/address", "/sys/class/net/eth0/address",
    "/sys/class/net/wlan0/address",
};

/* Create (or with NULL remove) a file below ROOT. */
static void put(const char *path, const char *text)
{
    char  full[256];
    char *p;
    FILE *f;

    snprintf(full, sizeof(full), "%s%s", ROOT, path);
    if (text == NULL) {
        (void)remove(full);
        return;
    }
    for (p = strchr(full, '/'); p != NULL; p = strchr(p + 1, '/')) {
        *p = '\0';
        (void)mkdir(full, 0700);
        *p = '/';
    }
    f = fopen(full, "w");
    CHECK(f != NULL);
    fputs(text, f);
    fclose(f);
}

static uint32_t get(void) { return emesh_node_id_from(ROOT); }

int main(void)
{
    size_t i;

    for (i = 0; i < sizeof(FILES) / sizeof(FILES[0]); i++) {
        put(FILES[i], NULL);
    }
    unsetenv("EUROMESH_NODE_ID");

    /* Nothing at all: process ID, never 0 or broadcast. */
    CHECK(get() == (uint32_t)getpid());

    put(FILES[4], "02:00:00:00:00:03\n");
    CHECK(get() == (0x00000003U ^ 0x0200U));
    put(FILES[3], "02:00:00:00:00:02\n");
    CHECK(get() == (0x00000002U ^ 0x0200U));
    put(FILES[2], "00:00:00:00:00:00\n");              /* all zero: skipped */
    CHECK(get() == (0x00000002U ^ 0x0200U));
    put(FILES[2], "02:00:00:00:00:01\n");
    CHECK(get() == (0x00000001U ^ 0x0200U));

    put(FILES[1], "a9a6ef6f7047c9ae");
    CHECK(get() == 0xD9E126C1U);
    put(FILES[1], "0000000100000001");                 /* folds to 0        */
    CHECK(get() == (0x00000001U ^ 0x0200U));
    put(FILES[1], "00000000ffffffff");                 /* broadcast         */
    CHECK(get() == (0x00000001U ^ 0x0200U));
    put(FILES[1], "not-a-serial");
    CHECK(get() == (0x00000001U ^ 0x0200U));
    put(FILES[1], "a9a6ef6f7047c9ae");

    put(FILES[0], "processor\t: 0\nSerial\t\t: 0000000000000000\n");
    CHECK(get() == 0xD9E126C1U);
    put(FILES[0], "processor\t: 0\nSerial\t\t: 10000000abcdef01\n");
    CHECK(get() == (0x10000000U ^ 0xabcdef01U));

    setenv("EUROMESH_NODE_ID", "0x1234abcd", 1);
    CHECK(get() == 0x1234abcdU);
    setenv("EUROMESH_NODE_ID", "ffffffff", 1);          /* rejected          */
    CHECK(get() == (0x10000000U ^ 0xabcdef01U));
    setenv("EUROMESH_NODE_ID", "zz", 1);
    CHECK(get() == (0x10000000U ^ 0xabcdef01U));

    printf("test_node_id: ok\n");
    return 0;
}
