# Messaging: gw_msg and msg_spool on a fake link, in temporary directories.

MSG_DIR  := $(ROOT)/EuroMeshGateway/src
MSG_SRCS := $(addprefix $(MSG_DIR)/, gw_msg.c msg_spool.c emesh_frame.c \
              ack_packet.c emesh_airtime.c emesh_crypto.c emesh_secure.c \
              emesh_app.c)

$(BUILD)/test_msg: test_msg.c $(MSG_SRCS) $(wildcard $(MSG_DIR)/*.h) | $(BUILD)
	$(CC) $(CFLAGS) -D_XOPEN_SOURCE=600 -I$(MSG_DIR) test_msg.c $(MSG_SRCS) -o $@

.PHONY: check-msg

check-msg: $(BUILD)/test_msg
	./$<

CHECKS += check-msg
