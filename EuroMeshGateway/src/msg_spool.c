/*
 * msg_spool.c — see msg_spool.h.
 */

#include "msg_spool.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#define STAMP_LEN  19U   /* <sec10><nsec9> */

static void path_in(const msg_spool_t *s, const char *name, char *out,
                    size_t cap)
{
    (void)snprintf(out, cap, "%s/%s", s->dir, name);
}

bool msg_spool_init(msg_spool_t *s)
{
    const char *env  = getenv("EMESH_MSG_DIR");
    const char *home = getenv("HOME");
    char        outbox[600];
    int         n;

    if (env != NULL && env[0] != '\0') {
        n = snprintf(s->dir, sizeof(s->dir), "%s", env);
    } else if (home != NULL && home[0] != '\0') {
        n = snprintf(s->dir, sizeof(s->dir), "%s/.emesh-msg", home);
    } else {
        return false;
    }
    if (n < 0 || (size_t)n >= sizeof(s->dir)) {
        return false;
    }
    (void)umask(077);
    path_in(s, "outbox", outbox, sizeof(outbox));
    if ((mkdir(s->dir, 0700) != 0 && errno != EEXIST)
        || (mkdir(outbox, 0700) != 0 && errno != EEXIST)) {
        return false;
    }
    return true;
}

int msg_spool_lock(const msg_spool_t *s)
{
    char         path[600];
    struct flock lk;
    int          fd;

    path_in(s, "radio.lock", path, sizeof(path));
    fd = open(path, O_RDWR | O_CREAT, 0600);
    if (fd < 0) {
        return -2;
    }
    memset(&lk, 0, sizeof(lk));
    lk.l_type   = F_WRLCK;
    lk.l_whence = SEEK_SET;
    if (fcntl(fd, F_SETLK, &lk) != 0) {
        int held = errno == EACCES || errno == EAGAIN;

        (void)close(fd);
        return held ? -1 : -2;
    }
    return fd;
}

static bool hex8(const char *s, uint32_t *out)
{
    uint32_t v = 0U;
    unsigned i;

    for (i = 0U; i < 8U; i++) {
        char c = s[i];

        if (c >= '0' && c <= '9')      v = (v << 4) | (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') v = (v << 4) | (uint32_t)(c - 'a' + 10);
        else return false;
    }
    *out = v;
    return true;
}

/* Exact match of one of the queue name forms. */
static bool parse_name(const char *name, uint32_t *dest, char *kind)
{
    size_t len = strlen(name);

    if (len < STAMP_LEN || strspn(name, "0123456789") != STAMP_LEN) {
        return false;
    }
    if (len == STAMP_LEN) {
        *dest = EMESH_DEST_BROADCAST;
        *kind = 't';
        return true;
    }
    if (len != STAMP_LEN + 11U || name[STAMP_LEN] != '-'
        || !hex8(name + STAMP_LEN + 1U, dest) || name[STAMP_LEN + 9U] != '-') {
        return false;
    }
    *kind = name[STAMP_LEN + 10U];
    return *dest != 0U && (*kind == 't' ||
                           (*kind == 'c' && *dest != EMESH_DEST_BROADCAST));
}

bool msg_spool_put(const msg_spool_t *s, uint32_t dest, char kind,
                   const uint8_t *data, size_t len, char name[GW_MSG_NAME_MAX])
{
    char            tmp[700], path[700];
    struct timespec t;
    int             fd;
    bool            ok;

    if (len == 0U || len > EMESH_CHAT_MAX_TEXT
        || clock_gettime(CLOCK_REALTIME, &t) != 0) {
        return false;
    }
    if (dest == EMESH_DEST_BROADCAST && kind == 't') {
        (void)snprintf(name, GW_MSG_NAME_MAX, "%010ld%09ld",
                       (long)t.tv_sec, t.tv_nsec);
    } else {
        (void)snprintf(name, GW_MSG_NAME_MAX, "%010ld%09ld-%08lx-%c",
                       (long)t.tv_sec, t.tv_nsec, (unsigned long)dest, kind);
    }
    (void)snprintf(tmp, sizeof(tmp), "%s/outbox/.%ld", s->dir, (long)getpid());
    (void)snprintf(path, sizeof(path), "%s/outbox/%s", s->dir, name);
    fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) {
        return false;
    }
    ok = write(fd, data, len) == (ssize_t)len;
    ok = close(fd) == 0 && ok;
    if (!ok || rename(tmp, path) != 0) {
        (void)unlink(tmp);
        return false;
    }
    return true;
}

/* A regular file of 1..cap bytes, not reached through a symlink. */
static size_t read_regular(const char *path, uint8_t *buf, size_t cap)
{
    struct stat before, st;
    ssize_t     n = 0;
    int         fd;

    if (lstat(path, &before) != 0 || !S_ISREG(before.st_mode)) {
        return 0U;
    }
    fd = open(path, O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        return 0U;
    }
    if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_ino == before.st_ino
        && st.st_dev == before.st_dev && st.st_size > 0
        && (size_t)st.st_size <= cap) {
        n = read(fd, buf, (size_t)st.st_size);
    }
    (void)close(fd);
    return n > 0 ? (size_t)n : 0U;
}

bool msg_spool_take(const msg_spool_t *s, msg_spool_item_t *item)
{
    char           dir[600], path[700], best[GW_MSG_NAME_MAX];
    struct dirent *e;
    DIR           *d;

    path_in(s, "outbox", dir, sizeof(dir));
    best[0] = '\0';
    d = opendir(dir);
    if (d == NULL) {
        return false;
    }
    while ((e = readdir(d)) != NULL) {
        struct stat st;
        uint32_t    dest;
        char        kind;

        if (!parse_name(e->d_name, &dest, &kind)
            || (best[0] != '\0' && strcmp(e->d_name, best) >= 0)) {
            continue;
        }
        (void)snprintf(path, sizeof(path), "%s/%.*s", dir,
                       (int)GW_MSG_NAME_MAX - 1, e->d_name);
        /* Skipped files stay, but must not block the queue. */
        if (lstat(path, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size <= 0
            || st.st_size > (off_t)EMESH_CHAT_MAX_TEXT) {
            continue;
        }
        (void)snprintf(best, sizeof(best), "%.*s", (int)sizeof(best) - 1,
                       e->d_name);
    }
    (void)closedir(d);
    if (best[0] == '\0' || !parse_name(best, &item->dest, &item->kind)) {
        return false;
    }
    (void)snprintf(path, sizeof(path), "%s/%s", dir, best);
    item->len = read_regular(path, item->data, sizeof(item->data));
    /* If it cannot be removed it would be sent for ever. */
    if (unlink(path) != 0 || item->len == 0U) {
        return false;
    }
    (void)snprintf(item->name, sizeof(item->name), "%s", best);
    return true;
}

void msg_spool_feed(const msg_spool_t *s, gw_msg_t *m, uint64_t now_ms)
{
    static msg_spool_item_t item;
    bool                    ok;

    if (!m->have_key || !gw_msg_idle(m) || !msg_spool_take(s, &item)) {
        return;
    }
    if (item.kind == 'c') {
        ok = item.len - 1U <= EMESH_CMD_MAX_DATA
             && gw_msg_send_cmd(m, item.dest, item.data[0], item.data + 1,
                                (uint8_t)(item.len - 1U), item.name, now_ms);
    } else {
        ok = gw_msg_send_text(m, item.dest, item.data, item.len, item.name,
                              now_ms);
    }
    if (!ok) {
        char line[GW_MSG_NAME_MAX + 32U];

        (void)snprintf(line, sizeof(line), "%s FAILED (not sent)", item.name);
        (void)msg_spool_log(s, "status.log", line);
    }
}

bool msg_spool_log(const msg_spool_t *s, const char *file, const char *line)
{
    char  path[600];
    FILE *f;
    bool  ok;

    path_in(s, file, path, sizeof(path));
    f = fopen(path, "a");
    if (f == NULL) {
        perror(path);
        return false;
    }
    ok = fprintf(f, "%s\n", line) > 0;
    return fclose(f) == 0 && ok;
}

void msg_spool_key_path(const msg_spool_t *s, char *out, size_t cap)
{
    const char *env = getenv("EUROMESH_KEY_FILE");

    if (env != NULL && env[0] != '\0') {
        (void)snprintf(out, cap, "%s", env);
    } else {
        path_in(s, "key", out, cap);
    }
}

msg_key_result_t msg_spool_load_key(const msg_spool_t *s, uint8_t key[32])
{
    char             path[600], text[128];
    struct stat      st;
    msg_key_result_t res = MSG_KEY_BAD;
    ssize_t          n;
    int              fd;

    msg_spool_key_path(s, path, sizeof(path));
    fd = open(path, O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        return errno == ENOENT ? MSG_KEY_ABSENT : MSG_KEY_BAD;
    }
    if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode)) {
        if ((st.st_mode & 077) != 0) {
            res = MSG_KEY_UNSAFE;
        } else {
            n = read(fd, text, sizeof(text) - 1U);
            if (n > 0) {
                text[n] = '\0';
                if (strlen(text) == (size_t)n && emesh_key_parse_hex(text, key)) {
                    res = MSG_KEY_OK;
                }
            }
        }
    }
    (void)close(fd);
    memset(text, 0, sizeof(text));
    return res;
}

bool msg_spool_random(uint8_t *buf, size_t len)
{
    int  fd = open("/dev/urandom", O_RDONLY);
    bool ok;

    if (fd < 0) {
        return false;
    }
    ok = read(fd, buf, len) == (ssize_t)len;
    (void)close(fd);
    return ok;
}

bool msg_spool_keygen(const msg_spool_t *s,
                      bool (*rnd)(uint8_t *buf, size_t len))
{
    static const char hex[] = "0123456789abcdef";
    char              path[600], text[65];
    uint8_t           key[32];
    unsigned          i;
    bool              ok;
    int               fd;

    msg_spool_key_path(s, path, sizeof(path));
    fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0600);
    if (fd < 0) {
        return false;
    }
    ok = rnd(key, sizeof(key));
    for (i = 0U; ok && i < sizeof(key); i++) {
        text[2U * i]      = hex[key[i] >> 4];
        text[2U * i + 1U] = hex[key[i] & 0x0FU];
    }
    text[64] = '\n';
    ok = ok && write(fd, text, sizeof(text)) == (ssize_t)sizeof(text);
    ok = close(fd) == 0 && ok;
    if (!ok) {
        (void)unlink(path);
        errno = EIO;
    }
    memset(key, 0, sizeof(key));
    memset(text, 0, sizeof(text));
    return ok;
}
