#pragma once

#include <stdbool.h>
#include <stdint.h>

struct nemu_link_packet_stats {
    uint32_t tx_success;
    uint32_t tx_failure;
    uint32_t disconnects;
    uint32_t rssi_samples;
    int64_t rssi_sum;
    int8_t rssi_min_dbm;
    int8_t rssi_max_dbm;
    bool have_rssi;
};

void nemu_link_packet_stats_tx(bool success);
void nemu_link_packet_stats_reset(void);
void nemu_link_packet_stats_rx(uint8_t channel, int8_t rssi_dbm);
void nemu_link_packet_stats_channel_tx(uint8_t channel, bool success);
void nemu_link_packet_stats_disconnect(void);
void nemu_link_packet_stats_snapshot(struct nemu_link_packet_stats *stats);
void nemu_link_packet_stats_channel_snapshot(uint8_t channel, struct nemu_link_packet_stats *stats);
