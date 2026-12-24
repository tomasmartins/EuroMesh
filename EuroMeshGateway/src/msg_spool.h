/*
 * msg_spool.h — Files shared by the gateway and the emesh-msg tool.
 *
 * In $EMESH_MSG_DIR (default $HOME/.emesh-msg):
 *   outbox/     one file per queued item
 *   inbox.log   one line per received message
 *   status.log  what became of sent messages and commands
 *   key         64 hex characters, mode 0600 ($EUROMESH_KEY_FILE overrides)
 *   radio.lock  held by whoever owns the radio
 *
 * Queue names: <sec10><nsec9>                      broadcast text
 *              <sec10><nsec9>-<dest8hex>-t         text to dest
 *              <sec10><nsec9>-<dest8hex>-c         command [cmd][args]
 */

#ifndef MSG_SPOOL_H
#define MSG_SPOOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gw_msg.h"

typedef struct {
    char dir[512];
} msg_spool_t;

typedef struct {
    char     name[GW_MSG_NAME_MAX];
    uint32_t dest;
    char     kind;                      /* 't' or 'c' */
    size_t   len;
    uint8_t  data[EMESH_CHAT_MAX_TEXT];
} msg_spool_item_t;

typedef enum {
    MSG_KEY_OK,
    MSG_KEY_ABSENT,
    MSG_KEY_UNSAFE,   /* readable by group or others */
    MSG_KEY_BAD,      /* not 64 hex characters, or unreadable */
} msg_key_result_t;

/* Sets umask 077 and creates the directories.  False if that is impossible. */
bool msg_spool_init(msg_spool_t *s);

/* Take radio.lock.  Returns the fd to keep open, -1 if held, -2 on error. */
int msg_spool_lock(const msg_spool_t *s);

bool msg_spool_put(const msg_spool_t *s, uint32_t dest, char kind,
                   const uint8_t *data, size_t len, char name[GW_MSG_NAME_MAX]);

/* Remove and return the oldest valid queued item.  False if there is none. */
bool msg_spool_take(const msg_spool_t *s, msg_spool_item_t *item);

/* Hand the next queued item to m if it is idle. */
void msg_spool_feed(const msg_spool_t *s, gw_msg_t *m, uint64_t now_ms);

/* Append a line to inbox.log / status.log. */
bool msg_spool_log(const msg_spool_t *s, const char *file, const char *line);

void msg_spool_key_path(const msg_spool_t *s, char *out, size_t cap);
msg_key_result_t msg_spool_load_key(const msg_spool_t *s, uint8_t key[32]);

/* Create the key file from rnd().  Never overwrites (errno EEXIST). */
bool msg_spool_keygen(const msg_spool_t *s,
                      bool (*rnd)(uint8_t *buf, size_t len));

/* len bytes from /dev/urandom. */
bool msg_spool_random(uint8_t *buf, size_t len);

#endif /* MSG_SPOOL_H */
