#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include <zmk/nemu_link/key_record.h>
#include <zmk/nemu_link/packet_stats.h>

struct rssi_stats {
    int64_t sum;
    uint32_t samples;
    int8_t minimum;
    int8_t maximum;
    bool have_sample;
};

struct channel_stats {
    struct rssi_stats rssi;
    atomic_t tx_success;
    atomic_t tx_failure;
};

static atomic_t tx_success;
static atomic_t tx_failure;
static atomic_t disconnects;
static struct k_spinlock rssi_lock;
static struct rssi_stats rssi;

/* Nemu-link accepts only even channel numbers, including channel 0. */
static struct channel_stats channels[NEMU_LINK_RADIO_CHANNEL_MAX / 2 + 1];

static struct channel_stats *find_channel(uint8_t channel) {
    return channel <= NEMU_LINK_RADIO_CHANNEL_MAX && !(channel & 1U) ? &channels[channel / 2]
                                                                     : NULL;
}

void nemu_link_packet_stats_tx(bool success) { atomic_inc(success ? &tx_success : &tx_failure); }

void nemu_link_packet_stats_reset(void) {
    atomic_set(&tx_success, 0);
    atomic_set(&tx_failure, 0);
    atomic_set(&disconnects, 0);
    for (size_t i = 0; i < ARRAY_SIZE(channels); i++) {
        atomic_set(&channels[i].tx_success, 0);
        atomic_set(&channels[i].tx_failure, 0);
    }

    k_spinlock_key_t key = k_spin_lock(&rssi_lock);
    rssi = (struct rssi_stats){0};
    for (size_t i = 0; i < ARRAY_SIZE(channels); i++) {
        channels[i].rssi = (struct rssi_stats){0};
    }
    k_spin_unlock(&rssi_lock, key);
}

void nemu_link_packet_stats_channel_tx(uint8_t channel, bool success) {
    struct channel_stats *stats = find_channel(channel);
    if (stats) {
        /* Called from the RADIO IRQ for PRX ACK retirement. */
        atomic_inc(success ? &stats->tx_success : &stats->tx_failure);
    }
}

static void rssi_record(struct rssi_stats *stats, int8_t dbm) {
    if (!stats->have_sample) {
        stats->minimum = dbm;
        stats->maximum = dbm;
        stats->have_sample = true;
    } else {
        stats->minimum = MIN(stats->minimum, dbm);
        stats->maximum = MAX(stats->maximum, dbm);
    }
    stats->sum += dbm;
    stats->samples++;
}

void nemu_link_packet_stats_rx(uint8_t channel, int8_t rssi_dbm) {
    struct channel_stats *stats = find_channel(channel);
    k_spinlock_key_t key = k_spin_lock(&rssi_lock);
    rssi_record(&rssi, rssi_dbm);
    if (stats) {
        rssi_record(&stats->rssi, rssi_dbm);
    }
    k_spin_unlock(&rssi_lock, key);
}

void nemu_link_packet_stats_disconnect(void) { atomic_inc(&disconnects); }

static void rssi_snapshot(const struct rssi_stats *rssi, struct nemu_link_packet_stats *stats) {
    k_spinlock_key_t key = k_spin_lock(&rssi_lock);
    stats->rssi_samples = rssi->samples;
    stats->rssi_sum = rssi->sum;
    stats->rssi_min_dbm = rssi->minimum;
    stats->rssi_max_dbm = rssi->maximum;
    stats->have_rssi = rssi->have_sample;
    k_spin_unlock(&rssi_lock, key);
}

void nemu_link_packet_stats_snapshot(struct nemu_link_packet_stats *stats) {
    if (!stats) {
        return;
    }
    *stats = (struct nemu_link_packet_stats){
        .tx_success = atomic_get(&tx_success),
        .tx_failure = atomic_get(&tx_failure),
        .disconnects = atomic_get(&disconnects),
    };
    rssi_snapshot(&rssi, stats);
}

void nemu_link_packet_stats_channel_snapshot(uint8_t channel,
                                             struct nemu_link_packet_stats *stats) {
    if (!stats) {
        return;
    }
    *stats = (struct nemu_link_packet_stats){0};
    struct channel_stats *data = find_channel(channel);
    if (data) {
        stats->tx_success = atomic_get(&data->tx_success);
        stats->tx_failure = atomic_get(&data->tx_failure);
        rssi_snapshot(&data->rssi, stats);
    }
}
