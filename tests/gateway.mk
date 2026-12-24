# Gateway core: the real gateway sources on a fake libloragw and clock.
# Never links the real library; lgw_hal.c's GPIO reset is renamed away.

GW_DIR   := $(ROOT)/EuroMeshGateway
GW_INC   := -I$(GW_DIR)/src -I$(GW_DIR)/libloragw/inc -I.
GW_FLAGS := $(CFLAGS) -D_XOPEN_SOURCE=600 $(GW_INC)
GW_OBJ   := $(BUILD)/gw
GW_SRCS  := gateway_main emesh_frame beacon_packet gw_registration \
            gw_upstream gw_lora_peers location_adv time_twoway lgw_hal \
            ack_packet neighbour_adv dedup emesh_airtime emesh_crypto \
            emesh_secure emesh_app node_id gw_heard gw_locate \
            gw_msg msg_spool
GW_OBJS  := $(addprefix $(GW_OBJ)/, $(addsuffix .o, $(GW_SRCS))) \
            $(GW_OBJ)/fake_lgw_hal.o
GW_HDRS  := $(wildcard $(GW_DIR)/src/*.h) fake_lgw_hal.h
GW_WRAP  := -Wl,--wrap=clock_gettime,--wrap=usleep,--wrap=time,--wrap=adjtimex

$(GW_DIR)/libloragw/inc/config.h:
	$(MAKE) -C $(GW_DIR) libloragw/inc/config.h

$(GW_OBJ): | $(BUILD)
	mkdir -p $@

$(GW_OBJ)/gateway_main.o: GW_EXTRA := -Dmain=gateway_main
$(GW_OBJ)/lgw_hal.o: GW_EXTRA := -Dsystem=fake_system

$(GW_OBJ)/%.o: $(GW_DIR)/src/%.c $(GW_HDRS) $(GW_DIR)/libloragw/inc/config.h | $(GW_OBJ)
	$(CC) $(GW_FLAGS) $(GW_EXTRA) -c $< -o $@

$(GW_OBJ)/fake_lgw_hal.o: fake_lgw_hal.c $(GW_HDRS) $(GW_DIR)/libloragw/inc/config.h | $(GW_OBJ)
	$(CC) $(GW_FLAGS) -c $< -o $@

$(BUILD)/test_gateway: test_gateway.c $(GW_OBJS)
	$(CC) $(GW_FLAGS) -pthread $(GW_WRAP) $< $(GW_OBJS) -lm -o $@

$(BUILD)/test_node_id: test_node_id.c $(GW_DIR)/src/node_id.c $(GW_HDRS) | $(BUILD)
	$(CC) $(GW_FLAGS) test_node_id.c $(GW_DIR)/src/node_id.c -o $@

.PHONY: check-gateway check-node-id

check-gateway: $(BUILD)/test_gateway
	./$<

check-node-id: $(BUILD)/test_node_id
	./$<

CHECKS += check-node-id check-gateway
