# Watch (EuroMeshNode): registration state machine and main.cpp syntax.
# The real firmware build needs PlatformIO and is not covered here.

NODE_DIR  := $(ROOT)/EuroMeshNode/src
NODE_GW   := $(ROOT)/EuroMeshGateway/src
NODE_SRCS := $(NODE_DIR)/node_reg.c $(NODE_DIR)/emesh_frame.c

CXX ?= g++

# gw_registration.c is the gateway's codec, for the interoperability tests.
$(BUILD)/test_node_reg: test_node_reg.c $(NODE_SRCS) $(NODE_GW)/gw_registration.c \
                        $(wildcard $(NODE_DIR)/*.h) $(NODE_GW)/gw_registration.h | $(BUILD)
	$(CC) $(CFLAGS) -I$(NODE_DIR) -idirafter $(NODE_GW) $< $(NODE_SRCS) \
	    $(NODE_GW)/gw_registration.c -o $@

.PHONY: check-node-reg check-node-syntax

check-node-reg: $(BUILD)/test_node_reg
	./$<

check-node-syntax:
	$(CXX) -fsyntax-only -std=gnu++17 -Wall -Wextra -Werror \
	    -Istub_arduino -I$(NODE_DIR) $(NODE_DIR)/main.cpp

CHECKS += check-node-reg check-node-syntax

# node_app against the gateway's gw_msg.
NODE_APP_SRCS := $(addprefix $(NODE_DIR)/, node_app.c emesh_frame.c \
                   ack_packet.c emesh_crypto.c emesh_secure.c emesh_app.c)

$(BUILD)/test_node_app: test_node_app.c $(NODE_APP_SRCS) $(NODE_GW)/gw_msg.c \
                        $(wildcard $(NODE_DIR)/*.h) $(NODE_GW)/gw_msg.h | $(BUILD)
	$(CC) $(CFLAGS) -I$(NODE_DIR) -idirafter $(NODE_GW) $< $(NODE_APP_SRCS) \
	    $(NODE_GW)/gw_msg.c -o $@

.PHONY: check-node-app

check-node-app: $(BUILD)/test_node_app
	./$<

CHECKS += check-node-app
