#pragma once

#include <stdint.h>

#define NEMU_LINK_HOP_PERIOD_MS 50U
#define NEMU_LINK_HOP_PHASE_COUNT 256U

static inline uint8_t periodic_hop_phase(uint32_t now, uint32_t boundary, uint32_t period) {
    if ((int32_t)(now - boundary) >= 0) {
        /* The old channel still owns a transaction crossing the boundary. */
        return UINT8_MAX;
    }
    return (uint8_t)((period - (boundary - now)) * NEMU_LINK_HOP_PHASE_COUNT / period);
}

static inline uint32_t periodic_hop_remaining(uint8_t phase, uint32_t period) {
    /* Use the midpoint of the quantization interval. */
    return period - ((2U * phase + 1U) * period / (2U * NEMU_LINK_HOP_PHASE_COUNT));
}

static inline uint8_t periodic_hop_index(uint32_t now, uint32_t boundary, uint32_t period,
                                         uint8_t index, uint8_t count) {
    if ((int32_t)(now - boundary) >= 0) {
        index = (uint8_t)((index + 1U + (now - boundary) / period) % count);
    }
    return index;
}

static inline uint32_t periodic_hop_boundary(uint32_t now, uint32_t boundary, uint32_t period) {
    if ((int32_t)(now - boundary) >= 0) {
        boundary += (1U + (now - boundary) / period) * period;
    }
    return boundary;
}
