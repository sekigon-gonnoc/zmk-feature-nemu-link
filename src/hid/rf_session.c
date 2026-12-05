#include <errno.h>
#include <string.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zmk/nemu_link/control.h>
#include <zmk/nemu_link/hid_feature_report.h>
#include <zmk/nemu_link/key_provision.h>
#include "../radio/radio.h"
#include "../radio/radio_hw.h"

#define RF_CHANNELS 40
#define RF_MAX_ROUNDS 16
#define RF_SLOT_MS 50
#define RF_PACKETS_PER_SLOT 16
#define RF_PREAMBLE_MS 250
#define RF_MODE_STARTUP_BUDGET_MS 500

struct rf_packet {
    uint8_t magic[2];
    uint32_t session_id;
    uint8_t phase;
    uint8_t type;
    uint8_t round;
    uint8_t slot;
    uint8_t sequence;
    uint8_t channel;
    uint16_t countdown_ms;
    uint8_t pattern[8];
} __packed;

static void rf_work_handler(struct k_work *work);

struct rf_session {
    struct k_mutex lock;
    struct k_work work;
    uint8_t state;
    uint8_t command;
    uint8_t error;
    uint8_t phase;
    uint8_t direction;
    uint8_t leg;
    uint8_t peer_id;
    uint8_t rounds;
    uint8_t survey_rounds;
    uint8_t mask[5];
    uint8_t phase_mask[5];
    uint16_t slot_ms;
    uint32_t id;
    uint32_t duration_ms;
    uint32_t deadline_ms;
    uint32_t started_ms;
    uint32_t prepared_ms;
    uint32_t completed_windows;
    uint16_t completed_slots;
    uint8_t current_round;
    uint8_t current_channel;
    uint8_t progress_flags;
    uint16_t read_page;
    bool local_tx;
    bool cancelled;
    bool mode_reserved;
    bool restore_ble;
    bool radio_owned;
    int cancel_error;
    uint8_t tx_count[RF_CHANNELS][RF_MAX_ROUNDS];
    uint8_t rx_count[RF_CHANNELS][RF_MAX_ROUNDS];
    uint16_t tx_complete[RF_CHANNELS];
    uint16_t rx_complete[RF_CHANNELS];
    int32_t rssi_sum[RF_CHANNELS];
    uint32_t rssi_sumsq[RF_CHANNELS];
    int8_t rssi_min[RF_CHANNELS];
    int8_t rssi_max[RF_CHANNELS];
    uint16_t rssi_samples[RF_CHANNELS];
    bool restore_link;
};

static struct rf_session session = {.lock = Z_MUTEX_INITIALIZER(session.lock),
                                    .work = Z_WORK_INITIALIZER(rf_work_handler),
                                    .state = NEMU_LINK_HID_RF_STATE_IDLE};
K_THREAD_STACK_DEFINE(rf_worker_stack, 4096);
static struct k_work_q rf_worker_queue;

static int rf_worker_init(void) {
    static const struct k_work_queue_config config = {.name = "nemu rf session"};
    k_work_queue_start(&rf_worker_queue, rf_worker_stack, K_THREAD_STACK_SIZEOF(rf_worker_stack),
                       K_PRIO_PREEMPT(4), &config);
    return 0;
}
SYS_INIT(rf_worker_init, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

static bool is_receiver(void) { return IS_ENABLED(CONFIG_BOARD_NEMU_LINK_DONGLE); }

static uint8_t topology(void) {
#if IS_ENABLED(CONFIG_BOARD_NEMU_LINK_DONGLE)
    return 0;
#else
    return CONFIG_ZMK_NEMU_LINK_RF_TOPOLOGY;
#endif
}

static uint8_t native_id(void) {
#if IS_ENABLED(CONFIG_BOARD_NEMU_LINK_DONGLE)
#if IS_ENABLED(CONFIG_ZMK_NEMU_LINK_MULTI_DONGLE)
    return CONFIG_ZMK_NEMU_LINK_DONGLE_ID;
#else
    return 1;
#endif
#else
    return CONFIG_ZMK_NEMU_LINK_PERIPHERAL_ID;
#endif
}

static uint8_t role(void) {
    return is_receiver() ? NEMU_LINK_HID_RF_ROLE_RECEIVER : NEMU_LINK_HID_RF_ROLE_KEYBOARD;
}

static void prepared_timeout_handler(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(rf_prepared_timeout, prepared_timeout_handler);

static bool mask_has(const uint8_t mask[5], uint8_t channel_index) {
    return (mask[channel_index / 8] & BIT(channel_index % 8)) != 0;
}

static uint8_t channel_at(uint8_t index) { return (uint8_t)(2 + 2 * index); }

static bool mask_valid(const uint8_t mask[5]) {
    uint8_t any = 0;
    for (size_t i = 0; i < 5; i++) {
        any |= mask[i];
    }
    return any != 0;
}

static void clear_measurements(void) {
    memset(session.tx_count, 0, sizeof(session.tx_count));
    memset(session.rx_count, 0, sizeof(session.rx_count));
    memset(session.tx_complete, 0, sizeof(session.tx_complete));
    memset(session.rx_complete, 0, sizeof(session.rx_complete));
    memset(session.rssi_sum, 0, sizeof(session.rssi_sum));
    memset(session.rssi_sumsq, 0, sizeof(session.rssi_sumsq));
    memset(session.rssi_samples, 0, sizeof(session.rssi_samples));
    memset(session.rssi_min, 0, sizeof(session.rssi_min));
    memset(session.rssi_max, 0, sizeof(session.rssi_max));
    session.completed_windows = 0;
    session.completed_slots = 0;
    session.current_round = 0;
    session.current_channel = 0;
    session.progress_flags = 0;
}

static uint32_t rng_next(uint32_t *state) {
    uint32_t value = *state;
    value ^= value << 13;
    value ^= value >> 17;
    value ^= value << 5;
    *state = value ? value : 0x6d2b79f5;
    return *state;
}

static uint8_t make_schedule(uint8_t output[RF_CHANNELS], uint32_t seed) {
    uint8_t count = 0;
    for (uint8_t i = 0; i < RF_CHANNELS; i++) {
        if (mask_has(session.phase_mask, i)) {
            output[count++] = i;
        }
    }
    for (uint8_t i = count; i > 1; i--) {
        uint8_t j = rng_next(&seed) % i;
        uint8_t value = output[i - 1];
        output[i - 1] = output[j];
        output[j] = value;
    }
    return count;
}

static bool cancelled(void) {
    k_mutex_lock(&session.lock, K_FOREVER);
    if (!session.cancelled && k_uptime_get_32() - session.started_ms >= session.deadline_ms) {
        session.cancelled = true;
        session.cancel_error = -ETIMEDOUT;
    }
    bool result = session.cancelled;
    k_mutex_unlock(&session.lock);
    return result;
}

static int cancel_status(void) {
    k_mutex_lock(&session.lock, K_FOREVER);
    int err = session.cancel_error ? session.cancel_error : -ECANCELED;
    k_mutex_unlock(&session.lock);
    return err;
}

static void set_state(uint8_t state, int err) {
    k_mutex_lock(&session.lock, K_FOREVER);
    session.state = state;
    session.error = err ? (uint8_t)MIN(-err, 255) : 0;
    if (err) {
        session.progress_flags &= (uint8_t)~BIT(2);
    }
    k_mutex_unlock(&session.lock);
}

static void progress(uint8_t round, uint8_t channel, bool complete, bool valid) {
    k_mutex_lock(&session.lock, K_FOREVER);
    session.current_round = round;
    session.current_channel = channel;
    session.completed_slots++;
    if (complete) {
        session.completed_windows++;
        session.progress_flags |= BIT(1);
    } else {
        session.progress_flags &= (uint8_t)~BIT(1);
    }
    if (valid) {
        session.progress_flags |= BIT(2);
    }
    k_mutex_unlock(&session.lock);
}

static bool packet_matches(const struct rf_packet *packet, uint8_t type, uint8_t round,
                           uint8_t slot, uint8_t channel) {
    static const uint8_t pattern[8] = {0x79, 0x24, 0xd3, 0x5a, 0xc6, 0x81, 0x4e, 0xb0};
    return packet->magic[0] == 0x4e && packet->magic[1] == 0x52 &&
           packet->session_id == session.id && packet->phase == session.phase &&
           packet->type == type && packet->round == round && packet->slot == slot &&
           packet->channel == channel && memcmp(packet->pattern, pattern, sizeof(pattern)) == 0;
}

static int tx_packet(uint8_t type, uint8_t round, uint8_t slot, uint8_t sequence, uint8_t channel,
                     uint16_t countdown) {
    static const uint8_t pattern[8] = {0x79, 0x24, 0xd3, 0x5a, 0xc6, 0x81, 0x4e, 0xb0};
    struct rf_packet packet = {.magic = {0x4e, 0x52},
                               .session_id = session.id,
                               .phase = session.phase,
                               .type = type,
                               .round = round,
                               .slot = slot,
                               .sequence = sequence,
                               .channel = channel,
                               .countdown_ms = countdown};
    memcpy(packet.pattern, pattern, sizeof(pattern));
    return nemu_link_radio_rf_send((const uint8_t *)&packet, sizeof(packet), 10);
}

static int ensure_esb_mode(void) {
    if (!is_receiver() && IS_ENABLED(CONFIG_ZMK_NEMU_LINK_MODE_SWITCH)) {
        return zmk_nemu_link_rf_suspend(&session.mode_reserved, &session.restore_ble);
    }
    return 0;
}

bool nemu_link_rf_session_busy(void) {
    k_mutex_lock(&session.lock, K_FOREVER);
    bool busy = session.state == NEMU_LINK_HID_RF_STATE_PREPARED ||
                session.state == NEMU_LINK_HID_RF_STATE_RX_READY ||
                session.state == NEMU_LINK_HID_RF_STATE_RUNNING || session.radio_owned ||
                session.mode_reserved;
    k_mutex_unlock(&session.lock);
    return busy;
}

static int run_receiver(void) {
    uint8_t data[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
    uint8_t length;
    int8_t rssi;
    int err = nemu_link_radio_rf_start(APP_ESB_MODE_PRX, session.id, 2);
    if (err) {
        return err;
    }
    set_state(NEMU_LINK_HID_RF_STATE_RX_READY, 0);
    int64_t anchor = 0;
    while (!cancelled()) {
        err = nemu_link_radio_rf_receive(data, &length, &rssi, 100);
        if (err == -ETIMEDOUT) {
            continue;
        }
        if (err) {
            return err;
        }
        if (length != sizeof(struct rf_packet)) {
            continue;
        }
        struct rf_packet packet;
        memcpy(&packet, data, sizeof(packet));
        if (packet_matches(&packet, 0, 0xff, 0xff, 2) && packet.countdown_ms <= RF_PREAMBLE_MS) {
            anchor = k_uptime_get() + packet.countdown_ms;
            break;
        }
    }
    if (!anchor) {
        return cancelled() ? cancel_status() : -ETIMEDOUT;
    }
    k_mutex_lock(&session.lock, K_FOREVER);
    session.progress_flags |= BIT(0);
    k_mutex_unlock(&session.lock);

    uint8_t schedule[RF_CHANNELS];
    uint8_t channels = make_schedule(schedule, session.id ^ (session.phase * 0x9e3779b9));
    uint8_t seen[2];
    for (uint8_t round = 0; round < session.rounds; round++) {
        if (cancelled()) {
            return cancel_status();
        }
        if (round) {
            channels =
                make_schedule(schedule, session.id ^ ((uint32_t)session.phase << 24) ^ round);
        }
        for (uint8_t slot = 0; slot < channels; slot++) {
            if (cancelled()) {
                return cancel_status();
            }
            uint8_t ci = schedule[slot];
            uint8_t channel = channel_at(ci);
            int64_t start = anchor + ((int64_t)round * channels + slot) * session.slot_ms;
            k_sleep(K_TIMEOUT_ABS_MS(start));
            err = nemu_link_radio_rf_set_channel(channel);
            bool complete = !err && k_uptime_get() < start + 8;
            memset(seen, 0, sizeof(seen));
            while (!err && k_uptime_get() < start + session.slot_ms && !cancelled()) {
                uint32_t remaining = (uint32_t)(start + session.slot_ms - k_uptime_get());
                err = nemu_link_radio_rf_receive(data, &length, &rssi, remaining);
                if (err == -ETIMEDOUT) {
                    err = 0;
                    break;
                }
                if (err) {
                    break;
                }
                if (length != sizeof(struct rf_packet)) {
                    continue;
                }
                struct rf_packet packet;
                memcpy(&packet, data, sizeof(packet));
                if (!packet_matches(&packet, 1, round, slot, channel) ||
                    packet.sequence >= RF_PACKETS_PER_SLOT) {
                    continue;
                }
                uint8_t byte = packet.sequence / 8;
                uint8_t bit = BIT(packet.sequence % 8);
                if (seen[byte] & bit) {
                    continue;
                }
                seen[byte] |= bit;
                k_mutex_lock(&session.lock, K_FOREVER);
                session.rx_count[ci][round]++;
                session.rssi_min[ci] =
                    session.rssi_samples[ci] ? MIN(session.rssi_min[ci], rssi) : rssi;
                session.rssi_max[ci] =
                    session.rssi_samples[ci] ? MAX(session.rssi_max[ci], rssi) : rssi;
                session.rssi_samples[ci]++;
                session.rssi_sum[ci] += rssi;
                session.rssi_sumsq[ci] += (uint32_t)(rssi * rssi);
                k_mutex_unlock(&session.lock);
            }
            if (err) {
                return err;
            }
            complete = complete && k_uptime_get() >= start + session.slot_ms;
            if (complete) {
                k_mutex_lock(&session.lock, K_FOREVER);
                session.rx_complete[ci] |= BIT(round);
                k_mutex_unlock(&session.lock);
            }
            progress(round, channel, complete, complete);
        }
    }
    return 0;
}

static int run_transmitter(void) {
    int err = nemu_link_radio_rf_start(APP_ESB_MODE_PTX, session.id, 2);
    if (err) {
        return err;
    }
    int64_t anchor = k_uptime_get() + RF_PREAMBLE_MS;
    while (!cancelled() && k_uptime_get() < anchor) {
        uint32_t remaining = (uint32_t)(anchor - k_uptime_get());
        uint16_t countdown = MIN(remaining, UINT16_MAX);
        err = tx_packet(0, 0xff, 0xff, 0, 2, countdown);
        if (err && err != -EIO) {
            return err;
        }
        k_sleep(K_MSEC(10));
    }
    if (cancelled()) {
        return cancel_status();
    }
    k_mutex_lock(&session.lock, K_FOREVER);
    session.progress_flags |= BIT(0);
    k_mutex_unlock(&session.lock);
    uint8_t schedule[RF_CHANNELS];
    uint8_t channels = make_schedule(schedule, session.id ^ (session.phase * 0x9e3779b9));
    for (uint8_t round = 0; round < session.rounds; round++) {
        if (round) {
            channels =
                make_schedule(schedule, session.id ^ ((uint32_t)session.phase << 24) ^ round);
        }
        for (uint8_t slot = 0; slot < channels; slot++) {
            if (cancelled()) {
                return cancel_status();
            }
            uint8_t ci = schedule[slot];
            uint8_t channel = channel_at(ci);
            int64_t start = anchor + ((int64_t)round * channels + slot) * session.slot_ms;
            k_sleep(K_TIMEOUT_ABS_MS(start));
            err = nemu_link_radio_rf_set_channel(channel);
            if (err) {
                return err;
            }
            uint8_t sent = 0;
            for (uint8_t sequence = 0; sequence < RF_PACKETS_PER_SLOT; sequence++) {
                int64_t due = start + 10 + sequence * 2;
                if (cancelled()) {
                    return cancel_status();
                }
                if (k_uptime_get() > due + 1) {
                    continue;
                }
                k_sleep(K_TIMEOUT_ABS_MS(due));
                err = tx_packet(1, round, slot, sequence, channel, 0);
                if (!err) {
                    sent++;
                } else if (err != -EIO) {
                    return err;
                }
            }
            k_mutex_lock(&session.lock, K_FOREVER);
            session.tx_count[ci][round] = sent;
            bool complete = k_uptime_get() <= start + session.slot_ms + 2;
            if (complete) {
                session.tx_complete[ci] |= BIT(round);
            }
            k_mutex_unlock(&session.lock);
            progress(round, channel, complete, sent >= 4);
            k_sleep(K_TIMEOUT_ABS_MS(start + session.slot_ms));
        }
    }
    return 0;
}

static void rf_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    int err = cancelled() ? cancel_status() : ensure_esb_mode();
    bool acquired = false;
    if (!err) {
        err = nemu_link_link_rf_acquire(&session.restore_link);
        acquired = !err;
    }
    bool rf_released = !acquired;
    bool restored = !session.mode_reserved;
    if (acquired) {
        k_mutex_lock(&session.lock, K_FOREVER);
        session.radio_owned = true;
        k_mutex_unlock(&session.lock);
        err = session.local_tx ? run_transmitter() : run_receiver();
        int restore_err = nemu_link_link_rf_release(session.restore_link);
        rf_released = restore_err == 0;
        restored = rf_released && !session.mode_reserved;
        if (rf_released) {
            k_mutex_lock(&session.lock, K_FOREVER);
            session.radio_owned = false;
            k_mutex_unlock(&session.lock);
        }
        if (!err) {
            err = restore_err;
        }
    }
    if (session.mode_reserved && rf_released) {
        int mode_err = zmk_nemu_link_rf_resume(session.restore_ble);
        if (!mode_err) {
            k_mutex_lock(&session.lock, K_FOREVER);
            session.mode_reserved = false;
            k_mutex_unlock(&session.lock);
        }
        restored = !mode_err;
        if (!err) {
            err = mode_err;
        }
    } else if (session.mode_reserved) {
        restored = false;
    }
    k_mutex_lock(&session.lock, K_FOREVER);
    if (restored) {
        session.progress_flags |= BIT(3);
    } else {
        session.progress_flags &= (uint8_t)~BIT(3);
    }
    session.state = err == -ECANCELED ? NEMU_LINK_HID_RF_STATE_CANCELED
                    : err             ? NEMU_LINK_HID_RF_STATE_ERROR
                                      : NEMU_LINK_HID_RF_STATE_RESTORED;
    session.error = err ? (uint8_t)MIN(-err, 255) : 0;
    k_mutex_unlock(&session.lock);
}

static void prepared_timeout_handler(struct k_work *work) {
    ARG_UNUSED(work);
    k_mutex_lock(&session.lock, K_FOREVER);
    if (session.state == NEMU_LINK_HID_RF_STATE_PREPARED && session.local_tx &&
        k_uptime_get_32() - session.prepared_ms >= session.deadline_ms) {
        session.state = NEMU_LINK_HID_RF_STATE_CANCELED;
        session.error = ETIMEDOUT;
        session.progress_flags |= BIT(3);
    }
    k_mutex_unlock(&session.lock);
}

int nemu_link_hid_rf_report_set(const uint8_t *report, size_t length) {
    if (!report || length != NEMU_LINK_HID_RF_REPORT_SIZE ||
        report[0] != NEMU_LINK_HID_RF_REPORT_ID || report[1] != NEMU_LINK_HID_RF_REPORT_VERSION) {
        return -EINVAL;
    }
    k_mutex_lock(&session.lock, K_FOREVER);
    session.command = report[2];
    uint8_t command = report[2];
    if (command == NEMU_LINK_HID_RF_CMD_QUERY || command == NEMU_LINK_HID_RF_CMD_STATUS) {
        if (command == NEMU_LINK_HID_RF_CMD_STATUS && sys_get_le32(report + 4) != session.id) {
            k_mutex_unlock(&session.lock);
            return -ENOENT;
        }
        k_mutex_unlock(&session.lock);
        return 0;
    }
    if (command == NEMU_LINK_HID_RF_CMD_READ) {
        uint16_t page = sys_get_le16(report + 8);
        uint8_t phase = page / 160;
        uint8_t leg = (page % 160) / 80;
        uint8_t direction = (page % 80) / 40;
        uint8_t channel_index = page % RF_CHANNELS;
        bool terminal = session.state == NEMU_LINK_HID_RF_STATE_RESTORED ||
                        session.state == NEMU_LINK_HID_RF_STATE_CANCELED ||
                        session.state == NEMU_LINK_HID_RF_STATE_ERROR;
        bool active_scan_state = session.state == NEMU_LINK_HID_RF_STATE_RUNNING ||
                                 session.state == NEMU_LINK_HID_RF_STATE_RX_READY;
        bool completed_channel = active_scan_state && (session.tx_complete[channel_index] ||
                                                       session.rx_complete[channel_index]);
        if (sys_get_le32(report + 4) != session.id || report[19] != phase || page >= 320 ||
            phase != session.phase || leg != session.leg || direction != session.direction ||
            !mask_has(session.phase_mask, channel_index) || (!terminal && !completed_channel) ||
            (terminal && !(session.progress_flags & BIT(3)))) {
            k_mutex_unlock(&session.lock);
            return -EACCES;
        }
        session.read_page = page;
        k_mutex_unlock(&session.lock);
        return 0;
    }
    if (command == NEMU_LINK_HID_RF_CMD_CANCEL) {
        if (sys_get_le32(report + 4) != session.id) {
            k_mutex_unlock(&session.lock);
            return -ENOENT;
        }
        session.cancelled = true;
        if (session.state == NEMU_LINK_HID_RF_STATE_PREPARED) {
            k_work_cancel_delayable(&rf_prepared_timeout);
            session.state = NEMU_LINK_HID_RF_STATE_CANCELED;
            session.progress_flags |= BIT(3);
        }
        k_mutex_unlock(&session.lock);
        return 0;
    }
    if (command == NEMU_LINK_HID_RF_CMD_PREPARE) {
        struct nemu_link_key_provision_status key_status;
        nemu_link_key_provision_status_get(&key_status);
        if (key_status.state == NEMU_LINK_KEY_PROVISION_BUSY) {
            k_mutex_unlock(&session.lock);
            return -EBUSY;
        }
        uint32_t id = sys_get_le32(report + 4);
        uint8_t phase = report[19];
        uint8_t phase_rounds = report[27];
        uint8_t leg = report[28];
        uint8_t survey_rounds = report[14];
        bool primary_mask = report[20] == 0xff && report[21] == 0xff && report[22] == 0xff &&
                            report[23] == 0xff && report[24] == 0xff;
        uint8_t selected_count = 0;
        for (uint8_t i = 0; i < RF_CHANNELS; i++) {
            selected_count += mask_has(report + 20, i) ? 1 : 0;
        }
        uint32_t deadline = sys_get_le32(report + 36);
        uint32_t duration = sys_get_le32(report + 8);
        if (!id || (phase > 1) || survey_rounds < 4 || survey_rounds > RF_MAX_ROUNDS ||
            !phase_rounds || phase_rounds > RF_MAX_ROUNDS ||
            (!phase && (phase_rounds != survey_rounds || !primary_mask)) || report[25] > 1 ||
            leg > 1 || (report[29] != 0) || sys_get_le16(report + 12) != RF_SLOT_MS ||
            !mask_valid(report + 20) || duration < 18000 || duration > 120000 ||
            deadline < selected_count * phase_rounds * RF_SLOT_MS + RF_PREAMBLE_MS +
                           RF_MODE_STARTUP_BUDGET_MS ||
            deadline > duration) {
            k_mutex_unlock(&session.lock);
            return -EINVAL;
        }
        for (size_t i = 40; i < NEMU_LINK_HID_RF_REPORT_SIZE; i++) {
            if (report[i]) {
                k_mutex_unlock(&session.lock);
                return -EINVAL;
            }
        }
        for (size_t i = 30; i < 36; i++) {
            if (report[i]) {
                k_mutex_unlock(&session.lock);
                return -EINVAL;
            }
        }
        if (session.mode_reserved || session.radio_owned ||
            session.state == NEMU_LINK_HID_RF_STATE_PREPARED ||
            session.state == NEMU_LINK_HID_RF_STATE_RX_READY ||
            session.state == NEMU_LINK_HID_RF_STATE_RUNNING) {
            k_mutex_unlock(&session.lock);
            return -EBUSY;
        }
        if (!is_receiver() && ((topology() == NEMU_LINK_HID_RF_TOPOLOGY_SINGLE && leg != 0) ||
                               (topology() == NEMU_LINK_HID_RF_TOPOLOGY_LEFT && leg != 0) ||
                               (topology() == NEMU_LINK_HID_RF_TOPOLOGY_RIGHT && leg != 1))) {
            k_mutex_unlock(&session.lock);
            return -EINVAL;
        }
        session.id = id;
        session.phase = phase;
        session.leg = leg;
        session.direction = is_receiver()
                                ? (report[25] ? NEMU_LINK_HID_RF_DIRECTION_RECEIVER_TO_KEYBOARD
                                              : NEMU_LINK_HID_RF_DIRECTION_KEYBOARD_TO_RECEIVER)
                                : (report[25] ? NEMU_LINK_HID_RF_DIRECTION_KEYBOARD_TO_RECEIVER
                                              : NEMU_LINK_HID_RF_DIRECTION_RECEIVER_TO_KEYBOARD);
        session.local_tx = report[25] == 1;
        session.peer_id = report[26];
        session.rounds = phase_rounds;
        session.survey_rounds = survey_rounds;
        session.slot_ms = RF_SLOT_MS;
        session.duration_ms = sys_get_le32(report + 8);
        session.deadline_ms = deadline;
        memcpy(session.mask, report + 20, 5);
        memcpy(session.phase_mask, report + 20, 5);
        session.cancelled = false;
        session.cancel_error = 0;
        session.mode_reserved = false;
        session.restore_ble = false;
        session.radio_owned = false;
        session.error = 0;
        session.restore_link = false;
        clear_measurements();
        session.state = NEMU_LINK_HID_RF_STATE_PREPARED;
        session.prepared_ms = k_uptime_get_32();
        session.started_ms = session.prepared_ms;
        if (!session.local_tx) {
            int err = k_work_submit_to_queue(&rf_worker_queue, &session.work);
            if (err < 0) {
                session.state = NEMU_LINK_HID_RF_STATE_ERROR;
                session.error = EIO;
                k_mutex_unlock(&session.lock);
                return -EIO;
            }
        } else {
            k_work_reschedule_for_queue(&rf_worker_queue, &rf_prepared_timeout,
                                        K_MSEC(session.deadline_ms));
        }
        k_mutex_unlock(&session.lock);
        return 0;
    }
    if (command == NEMU_LINK_HID_RF_CMD_START) {
        if (sys_get_le32(report + 4) != session.id || !session.local_tx ||
            session.state != NEMU_LINK_HID_RF_STATE_PREPARED) {
            k_mutex_unlock(&session.lock);
            return -EINVAL;
        }
        k_work_cancel_delayable(&rf_prepared_timeout);
        session.state = NEMU_LINK_HID_RF_STATE_RUNNING;
        int err = k_work_submit_to_queue(&rf_worker_queue, &session.work);
        if (err < 0) {
            session.state = NEMU_LINK_HID_RF_STATE_ERROR;
            session.error = EIO;
            k_mutex_unlock(&session.lock);
            return -EIO;
        }
        k_mutex_unlock(&session.lock);
        return 0;
    }
    k_mutex_unlock(&session.lock);
    return -ENOTSUP;
}

int nemu_link_hid_rf_report_get(uint8_t out[NEMU_LINK_HID_RF_REPORT_SIZE]) {
    if (!out) {
        return -EINVAL;
    }
    memset(out, 0, NEMU_LINK_HID_RF_REPORT_SIZE);
    k_mutex_lock(&session.lock, K_FOREVER);
    out[0] = NEMU_LINK_HID_RF_REPORT_ID;
    out[1] = NEMU_LINK_HID_RF_REPORT_VERSION;
    out[2] = session.command;
    bool query_ready = session.command == NEMU_LINK_HID_RF_CMD_QUERY &&
                       (session.state == NEMU_LINK_HID_RF_STATE_CANCELED ||
                        session.state == NEMU_LINK_HID_RF_STATE_ERROR) &&
                       (session.progress_flags & BIT(3));
    out[3] = query_ready ? NEMU_LINK_HID_RF_STATE_IDLE : session.state;
    sys_put_le32(session.id, out + 4);
    sys_put_le32(session.duration_ms, out + 8);
    sys_put_le16(session.slot_ms, out + 12);
    out[14] = session.survey_rounds;
    out[15] = role();
    out[16] = topology();
    out[17] = native_id();
    out[18] = query_ready ? 0 : session.error;
    out[19] = session.phase;
    if (session.command == NEMU_LINK_HID_RF_CMD_QUERY) {
        out[20] = 4;
        out[21] = RF_MAX_ROUNDS;
        sys_put_le16(18, out + 22);
        sys_put_le16(120, out + 24);
        sys_put_le16(RF_SLOT_MS, out + 26);
        sys_put_le16(RF_SLOT_MS, out + 28);
        memset(out + 30, 0xff, 5);
        out[35] = RF_MAX_ROUNDS;
        sys_put_le16(4, out + 36);
        sys_put_le16(4, out + 38);
    } else if (session.command == NEMU_LINK_HID_RF_CMD_STATUS) {
        sys_put_le16(session.completed_slots, out + 20);
        out[22] = session.current_round;
        out[23] = session.current_channel;
        out[24] = session.progress_flags;
        sys_put_le32(session.started_ms ? k_uptime_get_32() - session.started_ms : 0, out + 25);
        sys_put_le32(session.completed_windows, out + 29);
    } else if (session.command == NEMU_LINK_HID_RF_CMD_READ) {
        uint16_t page = session.read_page;
        uint8_t phase = page / 160;
        uint8_t leg = (page % 160) / 80;
        uint8_t direction = (page % 80) / 40;
        uint8_t channel_index = page % RF_CHANNELS;
        uint8_t *record = out + 10;
        record[0] = channel_at(channel_index);
        record[1] = leg;
        record[2] = direction;
        uint16_t expected = (uint16_t)((1U << session.rounds) - 1U);
        uint16_t completed = session.local_tx ? session.tx_complete[channel_index]
                                              : session.rx_complete[channel_index];
        bool enough_tx = true;
        for (uint8_t i = 0; i < session.rounds; i++) {
            if (session.local_tx && session.tx_count[channel_index][i] < 4) {
                enough_tx = false;
            }
        }
        bool complete = phase == session.phase && completed == expected;
        bool valid = complete && (!session.local_tx || enough_tx);
        record[3] = (valid ? BIT(0) : 0) | (complete ? BIT(1) : 0) |
                    (session.local_tx ? BIT(2) : BIT(3)) |
                    (session.rssi_samples[channel_index] ? BIT(4) : 0);
        record[4] = session.rounds;
        memcpy(record + 5, session.tx_count[channel_index], RF_MAX_ROUNDS);
        memcpy(record + 21, session.rx_count[channel_index], RF_MAX_ROUNDS);
        sys_put_le16(session.tx_complete[channel_index], record + 37);
        sys_put_le16(session.rx_complete[channel_index], record + 39);
        sys_put_le32((uint32_t)session.rssi_sum[channel_index], record + 41);
        sys_put_le32(session.rssi_sumsq[channel_index], record + 45);
        record[49] = (uint8_t)session.rssi_min[channel_index];
        record[50] = (uint8_t)session.rssi_max[channel_index];
        record[51] = 0;
        record[52] = 0;
        record[53] = 0;
    }
    k_mutex_unlock(&session.lock);
    return 0;
}
