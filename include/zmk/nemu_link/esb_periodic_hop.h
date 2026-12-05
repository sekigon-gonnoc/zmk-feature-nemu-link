#pragma once

#include <stdbool.h>
#include <stdint.h>

struct esb_payload;
void nemu_link_esb_set_shared_pipe(bool enabled);
int nemu_link_esb_read_rx_payload(struct esb_payload *payload, uint8_t *channel);
bool nemu_link_esb_prx_idle(void);
bool nemu_link_radio_hop_enabled(void);
bool nemu_link_radio_hop_clock_paused(void);
bool nemu_link_radio_hop_drop_rx(void);
uint8_t nemu_link_radio_hop_ack_phase(void);
void nemu_link_radio_hop_tx_reference(void);
void nemu_link_radio_hop_ack_received(uint8_t phase);
