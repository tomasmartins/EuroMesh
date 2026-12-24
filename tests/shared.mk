# Shared protocol library (canonical copies in EuroMeshGateway/src)

SHARED_DIR  := $(ROOT)/EuroMeshGateway/src
SHARED_SRCS := $(addprefix $(SHARED_DIR)/, emesh_frame.c ack_packet.c \
                 neighbour_adv.c dedup.c emesh_airtime.c emesh_crypto.c \
                 emesh_secure.c emesh_app.c)
SHARED_HDRS := $(wildcard $(SHARED_DIR)/*.h)

# Cross-check against OpenSSL's ChaCha20-Poly1305 when it is available.
HAVE_LIBCRYPTO := $(shell printf '\043include <openssl/evp.h>\nint main(void){return 0;}\n' | \
                    $(CC) -x c - -o /dev/null -lcrypto 2>/dev/null && echo yes)
ifeq ($(HAVE_LIBCRYPTO),yes)
CRYPTO_CFLAGS := -DHAVE_LIBCRYPTO
CRYPTO_LIBS   := -lcrypto
endif

$(BUILD)/test_shared: test_shared.c $(SHARED_SRCS) $(SHARED_HDRS) | $(BUILD)
	$(CC) $(CFLAGS) -I$(SHARED_DIR) $< $(SHARED_SRCS) -o $@

$(BUILD)/test_crypto: test_crypto.c $(SHARED_SRCS) $(SHARED_HDRS) | $(BUILD)
	$(CC) $(CFLAGS) $(CRYPTO_CFLAGS) -I$(SHARED_DIR) $< $(SHARED_SRCS) -o $@ $(CRYPTO_LIBS)

.PHONY: check-sync check-shared check-crypto

check-sync:
	sh check_sync.sh

check-shared: $(BUILD)/test_shared
	./$<

check-crypto: $(BUILD)/test_crypto
	./$<

CHECKS += check-sync check-shared check-crypto
