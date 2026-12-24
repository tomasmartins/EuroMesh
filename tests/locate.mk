# Gateway location: heard table and position math, no radio.

LOC_DIR  := $(ROOT)/EuroMeshGateway/src
LOC_SRCS := $(LOC_DIR)/gw_heard.c $(LOC_DIR)/gw_locate.c

$(BUILD)/test_locate: test_locate.c $(LOC_SRCS) $(wildcard $(LOC_DIR)/*.h) | $(BUILD)
	$(CC) $(CFLAGS) -I$(LOC_DIR) test_locate.c $(LOC_SRCS) -lm -o $@

.PHONY: check-locate

check-locate: $(BUILD)/test_locate
	./$<

CHECKS += check-locate
