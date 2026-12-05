#!/usr/bin/env python3
"""Generate checked RADIO timing and CCM hooks in the Nordic SDK build copy."""
import argparse
import hashlib
import re
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--source", type=Path, required=True)
parser.add_argument("--out", type=Path, required=True)
parser.add_argument("--no-ccm", action="store_true")
args = parser.parse_args()
source = args.source.read_text()
digest = hashlib.sha256(args.source.read_bytes()).hexdigest()


def replace(old, new, count=1):
    global source
    parts = re.split(r"(\s+)", old.strip())
    pattern = re.compile("".join(r"\s+" if part.isspace() else re.escape(part) for part in parts))
    actual = len(list(pattern.finditer(source)))
    if actual != count:
        raise SystemExit(f"ESB CCM hook anchor mismatch: expected {count}, got {actual}: {old!r}")
    source = pattern.sub(lambda _match: new, source, count=count)


replace('#include <esb.h>', '#include <esb.h>\n#include <zmk/nemu_link/esb_periodic_hop.h>\n'
        '#include <zmk/nemu_link/packet_stats.h>')

# Link traffic always requests an ACK. Reuse the DPL ACK-request bit as the
# source tag and keep logical queues and PID/CRC history separate per source.
replace('static struct pipe_info rx_pipe_info[CONFIG_ESB_PIPE_COUNT];',
        '''static struct pipe_info rx_pipe_info[CONFIG_ESB_PIPE_COUNT];
static bool shared_pipe;

void nemu_link_esb_set_shared_pipe(bool enabled)
{
    shared_pipe = enabled;
}

static uint8_t rx_source(const struct esb_radio_pdu *pdu)
{
    return shared_pipe ? pdu->type.dpl_pdu.no_ack : nrf_radio_rxmatch_get(NRF_RADIO);
}

static bool received_ack(const struct esb_radio_pdu *pdu)
{
    return nrf_radio_event_check(NRF_RADIO, ESB_RADIO_EVENT_END) &&
           nrf_radio_crc_status_check(NRF_RADIO) &&
           (!shared_pipe || (pdu->type.dpl_pdu.no_ack == current_payload->pipe &&
                             pdu->type.dpl_pdu.pid == current_payload->pid));
}''')
replace('pdu->type.dpl_pdu.no_ack = current_payload->noack ? 0x00 : 0x01;',
        'pdu->type.dpl_pdu.no_ack = shared_pipe ? current_payload->pipe : !current_payload->noack;')
replace('nrf_radio_txaddress_set(NRF_RADIO, current_payload->pipe);\n'
        'nrf_radio_rxaddresses_set(NRF_RADIO, BIT(current_payload->pipe));',
        '''uint8_t rf_pipe = shared_pipe ? 0 : current_payload->pipe;
    nrf_radio_txaddress_set(NRF_RADIO, rf_pipe);
    nrf_radio_rxaddresses_set(NRF_RADIO, BIT(rf_pipe));''')
replace('uint32_t pipe = nrf_radio_rxmatch_get(NRF_RADIO);',
        'uint8_t pipe = rx_source(rx_pdu);')
replace('pipe_info = &rx_pipe_info[nrf_radio_rxmatch_get(NRF_RADIO)];',
        'uint8_t source = rx_source(rx_pdu);\n    pipe_info = &rx_pipe_info[source];')
replace('rx_fifo_push_rfbuf(nrf_radio_rxmatch_get(NRF_RADIO), pipe_info->pid)',
        'rx_fifo_push_rfbuf(source, pipe_info->pid)')
replace('if ((esb_cfg.selective_auto_ack == false) || rx_pdu->type.dpl_pdu.no_ack)',
        'if (shared_pipe || !esb_cfg.selective_auto_ack || rx_pdu->type.dpl_pdu.no_ack)')
replace('rx_fifo.payload[rx_fifo.back]->noack = !rx_pdu->type.dpl_pdu.no_ack;',
        'rx_fifo.payload[rx_fifo.back]->noack = !shared_pipe && !rx_pdu->type.dpl_pdu.no_ack;')
replace('if (nrf_radio_event_check(NRF_RADIO, ESB_RADIO_EVENT_END) &&\n'
        'nrf_radio_crc_status_check(NRF_RADIO)) {', 'if (received_ack(rx_pdu)) {')
replace('nrf_radio_txaddress_get(NRF_RADIO), rx_pdu->type.dpl_pdu.pid',
        'current_payload->pipe, rx_pdu->type.dpl_pdu.pid')

# Preserve the RX frequency even if deferred delivery runs after a hop.
replace('static struct payload_rx_fifo rx_fifo;',
        'static struct payload_rx_fifo rx_fifo;\n'
        'static uint8_t rx_channels[CONFIG_ESB_RX_FIFO_SIZE];')
replace('rx_fifo.payload[rx_fifo.back]->pipe = pipe;',
        'rx_channels[rx_fifo.back] = esb_addr.rf_channel;\n'
        '    rx_fifo.payload[rx_fifo.back]->pipe = pipe;')
replace('int esb_read_rx_payload(struct esb_payload *payload)\n{',
        '''int esb_read_rx_payload(struct esb_payload *payload)
{
    return nemu_link_esb_read_rx_payload(payload, NULL);
}

int nemu_link_esb_read_rx_payload(struct esb_payload *payload, uint8_t *channel)
{''')
replace('payload->length = rx_fifo.payload[rx_fifo.front]->length;',
        '''if (channel != NULL) {
        *channel = rx_channels[rx_fifo.front];
    }
    payload->length = rx_fifo.payload[rx_fifo.front]->length;''')

# Retire each acknowledged PRX payload on the channel that confirmed it.
replace('/* ACK payloads also require TX_DS */',
        '''nemu_link_packet_stats_channel_tx(esb_addr.rf_channel, true);

        /* ACK payloads also require TX_DS */''')

if not args.no_ccm:
    replace('#include <esb.h>', '#include <esb.h>\n#include <zmk/nemu_link/ccm_radio.h>')
    replace('static void start_tx_transaction(void)\n{',
            '''static void set_evt_interrupt(void);
    static void mini_ccm_tx_abort(void)
    {
        esb_ppi_for_txrx_clear(false, true);
        esb_ppi_for_wait_for_ack_clear();
        esb_ppi_for_retransmission_clear();
        esb_ppi_for_fem_clear();
        mpsl_fem_deactivate_now(MPSL_FEM_ALL);
        mpsl_fem_disable();
        nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_STOP);
        nrf_timer_task_trigger(esb_timer.p_reg, NRF_TIMER_TASK_CLEAR);
        nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_READY_MASK | NRF_RADIO_INT_BCMATCH_MASK);
        on_radio_disabled = NULL;
        nrf_radio_shorts_set(NRF_RADIO, 0);
        nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);
        interrupt_flags |= INT_TX_FAILED_MSK;
        last_tx_attempts = 0;
        esb_state = ESB_STATE_IDLE;
        errata216_off();
        set_evt_interrupt();
    }

    static void start_tx_transaction(void)
    {''')
    replace('static uint8_t rx_payload_buffer[CONFIG_ESB_MAX_PAYLOAD_LENGTH +\n'
            '\t\t\t\t sizeof(struct esb_radio_pdu)];',
            'static uint8_t rx_ccm_storage[CONFIG_ESB_MAX_PAYLOAD_LENGTH + NEMU_LINK_RADIO_RX_PDU_OFFSET + NEMU_LINK_RADIO_PDU_HEADER_SIZE] __aligned(4);\n'
            'static uint8_t *const rx_payload_buffer = rx_ccm_storage + NEMU_LINK_RADIO_RX_PDU_OFFSET;\n'
            'BUILD_ASSERT(CONFIG_ESB_MAX_PAYLOAD_LENGTH == NEMU_LINK_FRAME_MAX_SIZE, "mini BCC expects length8/S1=3");')
    replace('\tnrf_radio_packetptr_set(NRF_RADIO, pdu);\n',
            '\tnrf_radio_packetptr_set(NRF_RADIO, pdu);\n'
            '\tint mini_ccm = nemu_link_ccm_radio_tx_prepare(pdu->data, current_payload->data,\n'
            '\t\tcurrent_payload->length, current_payload->pipe);\n'
            '\tif (mini_ccm < 0) {\n'
            '\t\tmini_ccm_tx_abort();\n'
            '\t\treturn;\n'
            '\t}\n')
    # Arm only PTX reception.
    replace('\ton_radio_disabled = on_radio_disabled_tx_wait_for_ack;\n',
            '\tnemu_link_ccm_radio_rx_arm(rx_payload_buffer, current_payload->pipe);\n'
            '\ton_radio_disabled = on_radio_disabled_tx_wait_for_ack;\n')
    # Mini CCM temporarily borrows the S1 byte. Restore it before validating
    # the source/PID in received_ack() and before handing the ACK to the link.
    replace('static void on_radio_disabled_tx_wait_for_ack(void)\n{',
            'static void on_radio_disabled_tx_wait_for_ack(void)\n{\n'
            '\tnemu_link_ccm_radio_rx_finish(nrf_radio_event_check(NRF_RADIO, ESB_RADIO_EVENT_END) &&\n'
            '\t\tnrf_radio_crc_status_check(NRF_RADIO));')
    replace('static void radio_irq_handler(void)\n{',
            'static void radio_irq_handler(void)\n{\n'
            '\tif (nrf_radio_int_enable_check(NRF_RADIO, NRF_RADIO_INT_READY_MASK) &&\n'
            '\t    nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_READY)) {\n'
            '\t\tnrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_READY_MASK);\n'
            '\t\tnrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);\n'
            '\t\tif (nemu_link_ccm_radio_tx_ready() == 0) {\n'
            '\t\t\tnrf_radio_shorts_enable(NRF_RADIO, NRF_RADIO_SHORT_READY_START_MASK);\n'
            '\t\t\tnrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_START);\n'
            '\t\t} else {\n'
            '\t\t\tmini_ccm_tx_abort();\n'
            '\t\t}\n'
            '\t}\n'
            '\tif (nrf_radio_int_enable_check(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK) &&\n'
            '\t    nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH)) {\n'
            '\t\tnrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);\n'
            '\t\tnrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);\n'
            '\t\tnemu_link_ccm_radio_rx_prefix(nemu_link_radio_hop_enabled());\n'
            '\t}\n')
replace('int esb_start_rx(void)\n{',
        """/* Called with IRQs locked before stopping continuous RX. */
bool nemu_link_esb_prx_idle(void)
{
    return esb_state == ESB_STATE_PRX &&
        nrf_radio_state_get(NRF_RADIO) == NRF_RADIO_STATE_RX &&
        !nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS) &&
        !NVIC_GetPendingIRQ(ESB_RADIO_IRQ_NUMBER);
}

/* A survey additionally needs empty queues. */
bool nemu_link_esb_scan_ready(void)
{
    return nemu_link_esb_prx_idle() && interrupt_flags == 0 && rx_fifo.count == 0 &&
        !NVIC_GetPendingIRQ(ESB_EVT_IRQ_NUMBER);
}

int esb_start_rx(void)
{""")
for signature in ['static void clear_events_restart_rx(void)\n{',
                  'static void on_radio_disabled_rx_ack(void)\n{']:
    replace(signature, signature + '\n\tnrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);')

replace('if (!nrf_radio_crc_status_check(NRF_RADIO)) {\n\t\tclear_events_restart_rx();',
        'if (!nrf_radio_crc_status_check(NRF_RADIO) || nemu_link_radio_hop_drop_rx()) {\n'
        '\t\tclear_events_restart_rx();')
replace('on_radio_disabled_rx_dpl(retransmit_payload, pipe_info);',
        """on_radio_disabled_rx_dpl(retransmit_payload, pipe_info);
            if (nemu_link_radio_hop_enabled() &&
                tx_pdu->type.dpl_pdu.length < CONFIG_ESB_MAX_PAYLOAD_LENGTH) {
                tx_pdu->data[tx_pdu->type.dpl_pdu.length++] = nemu_link_radio_hop_ack_phase();
            }""")
replace('static void on_radio_disabled_tx(void)\n{',
        'static void on_radio_disabled_tx(void)\n{\n\tnemu_link_radio_hop_tx_reference();')
replace('tx_fifo_remove_last();\n\n\t\tif ((esb_cfg.protocol != ESB_PROTOCOL_ESB)',
        """tx_fifo_remove_last();

        if (nemu_link_radio_hop_enabled() && rx_pdu->type.dpl_pdu.length > 0 &&
            rx_pdu->type.dpl_pdu.length <= CONFIG_ESB_MAX_PAYLOAD_LENGTH) {
            uint8_t length = --rx_pdu->type.dpl_pdu.length;
            nemu_link_radio_hop_ack_received(rx_pdu->data[length]);
        }

        if ((esb_cfg.protocol != ESB_PROTOCOL_ESB)""")

# A suspended PTX already has a disabled radio and may have released HFCLK.
replace('void esb_disable(void)\n{\n\ton_radio_disabled = NULL;', '''void esb_disable(void)
{
    bool radio_active = !nemu_link_radio_hop_clock_paused() ||
                        nrf_radio_state_get(NRF_RADIO) != NRF_RADIO_STATE_DISABLED;
    on_radio_disabled = NULL;''')
replace('''nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

    nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
    nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);

    while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
        /* wait for register to settle */
    }

    nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);

    esb_ppi_disable_all();''', '''nrf_radio_int_disable(NRF_RADIO, 0xFFFFFFFF);

    if (radio_active) {
        nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
        nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);
        while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
            /* wait for register to settle */
        }
        nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
    }

    esb_ppi_disable_all();''')

args.out.parent.mkdir(parents=True, exist_ok=True)
args.out.write_text(f"/* Build copy of {args.source.name}, upstream sha256 {digest}. */\n" + source)
print(f"Nemu-link CCM: verified source anchors; upstream SHA256 {digest}")
