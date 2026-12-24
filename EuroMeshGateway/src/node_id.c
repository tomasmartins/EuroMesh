/*
 * node_id.c — Stable 32-bit node ID for Linux gateways.
 *
 * Sources, first usable one wins:
 *   1. environment EUROMESH_NODE_ID (hex)
 *   2. "Serial" in /proc/cpuinfo          (Raspberry Pi)
 *   3. /proc/device-tree/serial-number    (other ARM boards)
 *   4. MAC address of end0, eth0 or wlan0
 *   5. process ID (changes at every start; a warning is printed)
 *
 * 64-bit values are folded to 32 bits with XOR.  A result of 0 or 0xFFFFFFFF
 * (broadcast) is rejected and the next source is tried.  /etc/machine-id is
 * not used because cloned SD card images share it.
 */

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "emesh_node_caps.h"

/*
 * Parse a hex number (colons skipped, ends at white space or end of string)
 * and fold it into *id.  Returns false if it is not a usable ID.
 */
static bool id_from_hex(const char *s, uint32_t *id)
{
    char               digits[17];
    size_t             n = 0U;
    unsigned long long v;
    uint32_t           folded;

    while (*s == ' ' || *s == '\t') {
        s++;
    }
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
    }
    for (; *s != '\0' && !isspace((unsigned char)*s); s++) {
        if (*s == ':') {
            continue;
        }
        if (!isxdigit((unsigned char)*s) || n >= sizeof(digits) - 1U) {
            return false;
        }
        digits[n++] = *s;
    }
    if (n == 0U) {
        return false;
    }
    digits[n] = '\0';

    v      = strtoull(digits, NULL, 16);
    folded = (uint32_t)(v ^ (v >> 32));
    if (folded == 0U || folded == EMESH_DEST_BROADCAST) {
        return false;
    }
    *id = folded;
    return true;
}

/* First line of root+path; if key is given, the first line starting with it. */
static bool read_line(const char *root, const char *path, const char *key,
                      char *line, int size)
{
    char  full[512];
    FILE *f;
    bool  found = false;

    if (snprintf(full, sizeof(full), "%s%s", root, path) >= (int)sizeof(full)) {
        return false;
    }
    f = fopen(full, "r");
    if (f == NULL) {
        return false;
    }
    while (fgets(line, size, f) != NULL) {
        if (key == NULL || strncmp(line, key, strlen(key)) == 0) {
            found = true;
            break;
        }
    }
    fclose(f);
    return found;
}

uint32_t emesh_node_id_from(const char *root)
{
    static const char *const macs[] = {
        "/sys/class/net/end0/address",
        "/sys/class/net/eth0/address",
        "/sys/class/net/wlan0/address",
    };
    char        line[256];
    const char *env = getenv("EUROMESH_NODE_ID");
    uint32_t    id;
    size_t      i;

    if (env != NULL) {
        if (id_from_hex(env, &id)) {
            return id;
        }
        fprintf(stderr, "[ID] Invalid EUROMESH_NODE_ID=%s — ignoring it\n",
                env);
    }

    if (read_line(root, "/proc/cpuinfo", "Serial", line, (int)sizeof(line))) {
        const char *colon = strchr(line, ':');
        if (colon != NULL && id_from_hex(colon + 1, &id)) {
            return id;
        }
    }

    if (read_line(root, "/proc/device-tree/serial-number", NULL,
                  line, (int)sizeof(line))
        && id_from_hex(line, &id)) {
        return id;
    }

    for (i = 0U; i < sizeof(macs) / sizeof(macs[0]); i++) {
        if (read_line(root, macs[i], NULL, line, (int)sizeof(line))
            && id_from_hex(line, &id)) {
            return id;
        }
    }

    id = (uint32_t)getpid();
    fprintf(stderr,
            "[ID] WARNING: no hardware serial or MAC address found. Using the "
            "process ID 0x%08X, which CHANGES AT EVERY START.\n"
            "[ID] WARNING: set EUROMESH_NODE_ID to a unique hex value.\n",
            id);
    return id;
}

uint32_t emesh_get_node_id(void)
{
    return emesh_node_id_from("");
}
