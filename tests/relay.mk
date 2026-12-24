# Relay firmware, built for the host against a fake HAL and radio.

RELAY_DIR  := $(ROOT)/EuroMeshRelay/src
# sx1276.c and gps_pps.c are replaced by fake_sx1276.c
RELAY_SRCS := $(filter-out %/sx1276.c %/gps_pps.c %/main.c, \
                $(wildcard $(RELAY_DIR)/*.c))
RELAY_HDRS := $(wildcard $(RELAY_DIR)/*.h) stub_stm32/stm32f4xx_hal.h fake_sx1276.h
# main.c reads the STM32 UID from a fixed address; the test maps it.
RELAY_CFLAGS := $(CFLAGS) -D_DEFAULT_SOURCE -Werror=overflow \
                -Istub_stm32 -I$(RELAY_DIR) -I.

$(BUILD)/relay_main.o: $(RELAY_DIR)/main.c $(RELAY_HDRS) | $(BUILD)
	$(CC) $(RELAY_CFLAGS) -Dmain=relay_main -c $< -o $@

$(BUILD)/test_relay: test_relay.c fake_sx1276.c $(BUILD)/relay_main.o $(RELAY_SRCS) $(RELAY_HDRS) | $(BUILD)
	$(CC) $(RELAY_CFLAGS) test_relay.c fake_sx1276.c $(BUILD)/relay_main.o $(RELAY_SRCS) -o $@

.PHONY: check-relay

check-relay: $(BUILD)/test_relay
	./$<

CHECKS += check-relay
