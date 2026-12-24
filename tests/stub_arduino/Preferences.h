#ifndef STUB_PREFERENCES_H
#define STUB_PREFERENCES_H
#include <stddef.h>
#include <stdint.h>
struct Preferences {
    bool     begin(const char *name, bool readOnly = false);
    bool     isKey(const char *key);
    bool     remove(const char *key);
    uint32_t getUInt(const char *key, uint32_t def = 0);
    size_t   putUInt(const char *key, uint32_t v);
    size_t   getBytesLength(const char *key);
    size_t   getBytes(const char *key, void *buf, size_t len);
    size_t   putBytes(const char *key, const void *buf, size_t len);
};
#endif
