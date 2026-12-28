/*
 * RP2040 USB Controller with Host Enumeration Simulation
 *
 * Simulates a USB host performing device enumeration:
 *   1. Bus reset
 *   2. GET_DEVICE_DESCRIPTOR (8 bytes)
 *   3. SET_ADDRESS
 *   4. GET_DEVICE_DESCRIPTOR (full)
 *   5. GET_CONFIGURATION_DESCRIPTOR
 *   6. SET_CONFIGURATION
 *   7. CDC SET_LINE_CODING + SET_CONTROL_LINE_STATE
 *
 * After enumeration, CDC bulk endpoints are bridged to stdout/stdin.
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "usb.h"
#include "nvic.h"
#include "devtools.h"

usb_state_t usb_state;
int usb_cdc_stdout_enabled = 0;

/* ========================================================================
 * DPRAM Helpers
 * ======================================================================== */

static uint32_t dpram_read32(uint32_t off) {
    uint32_t val;
    memcpy(&val, &usb_state.dpram[off], 4);
    return val;
}

static void dpram_write32(uint32_t off, uint32_t val) {
    memcpy(&usb_state.dpram[off], &val, 4);
}

/* ========================================================================
 * Interrupt Handling
 * ======================================================================== */

static uint32_t usb_compute_intr(void) {
    uint32_t intr = 0;
    if (usb_state.buff_status)
        intr |= USB_INTR_BUFF_STATUS;
    if (usb_state.sie_status & USB_SIE_BUS_RESET)
        intr |= USB_INTR_BUS_RESET;
    if (usb_state.sie_status & USB_SIE_SETUP_REC)
        intr |= USB_INTR_SETUP_REQ;
    if (usb_state.sie_status & USB_SIE_TRANS_COMPLETE)
        intr |= USB_INTR_TRANS_COMPLETE;
    if (usb_state.sof_pending)
        intr |= USB_INTR_DEV_SOF;
    if (usb_state.sie_status & USB_SIE_SUSPENDED)
        intr |= USB_INTR_DEV_SUSPEND;
    return intr;
}

int usb_irq_line(void) {
    return ((usb_compute_intr() | usb_state.intf) & usb_state.inte) != 0;
}

static void usb_fire_irq(void) {
    if (usb_irq_line()) {
        nvic_signal_rp2350_irq(IRQ_USBCTRL_IRQ_ACPI);  /* USBCTRL_IRQ */
    }
}

/* ========================================================================
 * Setup Packet Injection
 * ======================================================================== */

/* Pauses of a USB host, in device time. */
#define USB_HOST_RESET_US   20000u    /* 10 ms of reset, 10 ms of recovery (USB 2.0, 7.1.7.5) */
#define USB_HOST_ADDRESS_US 2000u     /* "SetAddress() recovery interval of 2 ms" (USB 2.0, 9.2.6.3) */
#define USB_HOST_REQUEST_US 5000000u  /* "5 seconds ... for any command" (USB 2.0, 9.2.6.1) */
#define USB_IDLE_US         3000u     /* "a constant Idle state ... for more than 3.0 ms" (USB 2.0, 7.1.7.6) */

static uint64_t usb_cycles_from_now(uint32_t us) {
    uint32_t per_us = timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
    return global_cycle_count + (uint64_t)us * per_us;
}

static void usb_send_setup(uint8_t bmRequestType, uint8_t bRequest,
                           uint16_t wValue, uint16_t wIndex, uint16_t wLength) {
    usb_state.dpram[0] = bmRequestType;
    usb_state.dpram[1] = bRequest;
    usb_state.dpram[2] = wValue & 0xFF;
    usb_state.dpram[3] = (wValue >> 8) & 0xFF;
    usb_state.dpram[4] = wIndex & 0xFF;
    usb_state.dpram[5] = (wIndex >> 8) & 0xFF;
    usb_state.dpram[6] = wLength & 0xFF;
    usb_state.dpram[7] = (wLength >> 8) & 0xFF;

    /* "The device controller clears these bits when a SETUP packet is received
     * because the USB spec requires that a STALL condition is cleared when a
     * SETUP packet is received" (EP_STALL_ARM). */
    usb_state.ep_stall_arm = 0;
    usb_state.ctrl_deadline = usb_cycles_from_now(USB_HOST_REQUEST_US);
    usb_state.sie_status |= USB_SIE_SETUP_REC;
    usb_state.ctrl_state = USB_CTRL_SETUP_SENT;
    usb_fire_irq();
}

/* EP0 answers STALL while both the STALL bit of its buffer control and the
 * EP_STALL_ARM bit of the direction are set (out: 0 = EP0 IN, 1 = EP0 OUT).
 * It refuses the request: the host drops the control transfer and goes on. */
static int usb_ep0_refused(int out) {
    if (!(usb_state.ep_stall_arm & (1u << out)) ||
        !(dpram_read32(USB_DPRAM_BUF_CTRL + 4 * out) & USB_BUF_CTRL_STALL))
        return 0;
    usb_state.ctrl_state = USB_CTRL_DONE;
    return 1;
}

/* Complete an EP0 IN transfer (device sent data to us).
 * Emulates RP2040 HW completion of a device-TX buffer:
 *   armed     = AVAIL=1 FULL=1 LEN=buflen (bufctrl_prepare16, is_rx=false)
 *   completed = AVAIL=0 FULL=0 LEN=xferred (HW clears both; sync asserts
 *               !FULL for TX and counts bytes from LEN).
 * Preserve LEN so the guest ISR counts this packet; clear AVAIL so the
 * next arming via bufctrl_write32 doesn't panic("already available"). */
static void usb_complete_ep0_in(void) {
    uint32_t buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL);  /* EP0 IN at 0x080 */
    buf_ctrl &= ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL);
    dpram_write32(USB_DPRAM_BUF_CTRL, buf_ctrl);
    usb_state.buff_status |= (1u << 0);  /* EP0_IN */
    usb_fire_irq();
}

/* Complete an EP0 OUT transfer (we sent data to device) */
static void usb_complete_ep0_out(uint8_t *data, int len) {
    /* Write data to EP0 buffer */
    if (data && len > 0) {
        memcpy(&usb_state.dpram[USB_DPRAM_EP0_BUF], data, len);
    }
    uint32_t buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL + 4);  /* EP0 OUT at 0x084 */
    buf_ctrl &= ~USB_BUF_CTRL_AVAILABLE;
    buf_ctrl |= USB_BUF_CTRL_FULL;
    buf_ctrl = (buf_ctrl & ~USB_BUF_CTRL_LEN_MASK) | (len & USB_BUF_CTRL_LEN_MASK);
    dpram_write32(USB_DPRAM_BUF_CTRL + 4, buf_ctrl);
    usb_state.buff_status |= (1u << 1);  /* EP0_OUT */
    usb_fire_irq();
}

/* WASM debug probes (see picoemu_usb_state32) */
int usb_enum_state_dbg(void) { return (int)usb_state.enum_state; }
int usb_ctrl_state_dbg(void) { return (int)usb_state.ctrl_state; }

/* ========================================================================
 * Control Transfer State Machine
 * ======================================================================== */

static void usb_ctrl_step(void) {
    uint32_t buf_ctrl;
    /* Transition trace (PICOEMU_USB_TRACE=1): logs enum/ctrl changes + guard.
     * Invaluable for diagnosing host/device handshake desyncs. */
    static int trace_en = -1;
    if (trace_en < 0) trace_en = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
    static int last_enum = -1, last_ctrl = -1;
    if (trace_en && ((int)usb_state.enum_state != last_enum ||
                     (int)usb_state.ctrl_state != last_ctrl)) {
        uint32_t in_bc = dpram_read32(USB_DPRAM_BUF_CTRL);
        uint32_t out_bc = dpram_read32(USB_DPRAM_BUF_CTRL + 4);
        fprintf(stderr, "[USB-TRACE] enum=%d ctrl=%d EP0IN=%08x EP0OUT=%08x setup=%02x%02x-%04x-%04x-%d\n",
                (int)usb_state.enum_state, (int)usb_state.ctrl_state,
                in_bc, out_bc, usb_state.dpram[0], usb_state.dpram[1],
                usb_state.dpram[2] | (usb_state.dpram[3] << 8),
                usb_state.dpram[4] | (usb_state.dpram[5] << 8),
                usb_state.dpram[6] | (usb_state.dpram[7] << 8));
        last_enum = (int)usb_state.enum_state;
        last_ctrl = (int)usb_state.ctrl_state;
    }
    /* SagePico/TinyUSB retry guard: if a control stage stalls (firmware
     * retrying cdcd_control_xfer_cb), auto-complete after N polls so the
     * stack doesn't leak via infinite retries. Counter per ctrl_state.
     * NOTE: threshold is in usb_step() polls, NOT wall time. MP's
     * GET_CONFIG_DATA stalls ~2M polls legitimately (multi-packet IN
     * needs the guest ISR to re-arm packet 2 after we consume packet 1;
     * the guest only runs between our polls). 2000000 is safe for the
     * sweep but ages out real MP traffic; keep high, never remove. */
    static int ctrl_stall_ctr = 0;
    static int ctrl_last_state = -1;
    if ((int)usb_state.ctrl_state != ctrl_last_state) {
        ctrl_last_state = (int)usb_state.ctrl_state;
        ctrl_stall_ctr = 0;
    } else if (usb_state.ctrl_state != USB_CTRL_IDLE &&
               usb_state.ctrl_state != USB_CTRL_DONE) {
        /* A real host NEVER abandons a control transfer: it waits (or port-
         * resets) but never injects the next SETUP mid-transfer, because the
         * device would see a stale AVAILABLE arming and TinyUSB panics with
         * "ep %d %s was already available". Firmware routinely masks IRQs
         * for >20k instructions during XIP flash ops, so impatience here
         * desyncs host/device. Just wait; -timeout bounds the run. Log
         * (throttled) so genuine stalls are still observable. */
        if (++ctrl_stall_ctr == 2000000) {
            fprintf(stderr, "[USB] still waiting: enum=%d ctrl=%d (firmware may have IRQs masked)\n",
                    (int)usb_state.enum_state, (int)usb_state.ctrl_state);
            ctrl_stall_ctr = 0;
        }
        /* Fall through: keep waiting for the firmware (never force DONE). */
    }
    switch (usb_state.ctrl_state) {
    case USB_CTRL_IDLE:
    case USB_CTRL_DONE:
        break;

    case USB_CTRL_SETUP_SENT:
        /* Setup just sent — advance immediately. Real HW raises the
         * SETUP_REQ interrupt and tinyusb's IRQ handler consumes the
         * packet WITHOUT writing SIE_STATUS (it clears via INTS), so
         * gating on firmware clearing SETUP_REC waits forever — the old
         * code stalled every transfer at SETUP_SENT (enum never left 4).
         * The transfer-type branch is purely a function of the setup
         * packet we just staged. */
        {
            /* Firmware cleared it, now determine transfer type from setup packet */
            uint8_t bmRequestType = usb_state.dpram[0];
            uint16_t wLength = usb_state.dpram[6] | (usb_state.dpram[7] << 8);

            if (wLength == 0) {
                /* No data phase — wait for status IN (ZLP) */
                usb_state.ctrl_state = USB_CTRL_WAIT_STATUS_IN;
            } else if (bmRequestType & 0x80) {
                /* IN transfer (device → host) — track expected length for multi-packet */
                usb_state.in_accum_len = 0;
                usb_state.in_expected_len = wLength;
                usb_state.ctrl_state = USB_CTRL_WAIT_DATA_IN;
            } else {
                /* OUT transfer (host → device) */
                usb_state.ctrl_state = USB_CTRL_WAIT_DATA_OUT;
            }
        }
        break;

    case USB_CTRL_WAIT_DATA_IN:
        if (usb_ep0_refused(0)) break;
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL);  /* EP0 IN */
        /* tinyusb arms IN with AVAILABLE set; FULL is set only when it
         * copies device->host data (sync_ep_buffer asserts !FULL for
         * TX!). Evidence matrix (live traces):
         *   GET_DESC_8/18/9/84: AVAIL=1 FULL=0 LEN>0  -> pickup, works
         *   hello_usb status ZLP: AVAIL=1 FULL=0 LEN=0 -> must pickup
         *   idle residue after usb_complete_ep0_in: AVAIL=0 LEN=0
         * So: match AVAILABLE regardless of FULL/LEN. The transfer-end
         * test below (expected/short/ZLP) decides completion; a
         * zero-length pickup with expected>accum simply forwards to
         * status (correct ZLP-early-termination semantics). */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware has data ready — accumulate into in_accum buffer */
            int pkt_len = buf_ctrl & USB_BUF_CTRL_LEN_MASK;
            if (pkt_len > 0 && usb_state.in_accum_len + pkt_len <= (int)sizeof(usb_state.in_accum)) {
                memcpy(&usb_state.in_accum[usb_state.in_accum_len],
                       &usb_state.dpram[USB_DPRAM_EP0_BUF], pkt_len);
                usb_state.in_accum_len += pkt_len;
            }
            usb_complete_ep0_in();

            /* Check if transfer is complete:
             * - received all expected bytes, OR
             * - short packet (less than the bMaxPacketSize0 of the device: 64,
             *   or 8, the default of the usb-device crate), OR
             * - zero-length packet.
             *
             * NOTE: do NOT rewrite buf_ctrl LEN here. TinyUSB's ISR counts
             * each packet from the LEN field left by usb_complete_ep0_in;
             * stamping the running total corrupts its accounting (remaining
             * underflows, endpoint re-arms, and the next arming panics with
             * "ep %d %s was already available"). Parsers read in_accum. */
            if (usb_state.in_accum_len >= usb_state.in_expected_len ||
                pkt_len < usb_state.ep0_max_packet || pkt_len == 0) {
                usb_state.ctrl_state = USB_CTRL_WAIT_STATUS_OUT;
            }
            /* else: wait for next packet */
        }
        break;

    case USB_CTRL_WAIT_STATUS_OUT:
        if (usb_ep0_refused(1)) break;
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL + 4);  /* EP0 OUT */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware ready for status ZLP */
            usb_complete_ep0_out(NULL, 0);
            usb_state.ctrl_state = USB_CTRL_DONE;
        }
        break;

    case USB_CTRL_WAIT_DATA_OUT:
        if (usb_ep0_refused(1)) break;
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL + 4);  /* EP0 OUT */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware ready to receive data */
            usb_complete_ep0_out(usb_state.out_data, usb_state.out_data_len);
            usb_state.ctrl_state = USB_CTRL_WAIT_STATUS_IN;
        }
        break;

    case USB_CTRL_WAIT_STATUS_IN:
        if (usb_ep0_refused(0)) break;
        buf_ctrl = dpram_read32(USB_DPRAM_BUF_CTRL);  /* EP0 IN */
        /* Status-IN (any no-data setup: SET_ADDRESS, SET_CONFIG, class
         * OUT with len 0): tinyusb status_stage_xact arms EP0-IN
         * AVAILABLE-only LEN 0 (usbd_edpt_xfer(ep_in, NULL, 0) ->
         * prepare_ep_buffer buflen 0, FULL clear). RP2040 DCD's
         * dcd_set_address is just hw_endpoint_xfer(0x80, NULL, 0) —
         * same arming, no shortcut. Match AVAILABLE regardless of
         * FULL; LEN 0 always here (any LEN>0 would be a DATA stage,
         * which has its own state). */
        if (buf_ctrl & USB_BUF_CTRL_AVAILABLE) {
            /* Firmware sending status ZLP */
            usb_complete_ep0_in();
            usb_state.ctrl_state = USB_CTRL_DONE;
        }
        break;
    }
}

/* ========================================================================
 * Enumeration State Machine
 * ======================================================================== */

/* Parse configuration descriptor to find CDC bulk endpoints.
 * Reads from in_accum (NOT EP0BUF: multi-packet transfers only leave the
 * last packet staged, and buf_ctrl LEN must keep per-packet values). */
static void usb_parse_config_desc(void) {
    uint8_t *buf = usb_state.in_accum;
    int total_len = usb_state.in_accum_len;
    if (total_len < 9) return;

    int pos = 0;
    int in_cdc_data = 0;

    while (pos + 1 < total_len) {
        int desc_len = buf[pos];
        int desc_type = buf[pos + 1];
        if (desc_len < 2 || pos + desc_len > total_len) break;

        if (desc_type == 4 && desc_len >= 9) {
            /* Interface descriptor */
            int iface_class = buf[pos + 5];
            int iface_subclass = buf[pos + 6];
            if (iface_class == 0x0A) {
                /* CDC Data class — endpoints are here */
                in_cdc_data = 1;
            } else {
                if (iface_class == 0x02 && iface_subclass == 0x02) {
                    /* CDC ACM Communication interface — class requests go here */
                    usb_state.cdc_iface = buf[pos + 2];
                }
                in_cdc_data = 0;
            }
        }

        if (desc_type == 5 && desc_len >= 7 && in_cdc_data) {
            /* Endpoint descriptor in CDC Data interface */
            int ep_addr = buf[pos + 2];
            int ep_attr = buf[pos + 3] & 0x03;
            if (ep_attr == 2) {  /* Bulk */
                if (ep_addr & 0x80) {
                    usb_state.cdc_in_ep = ep_addr & 0x0F;
                } else {
                    usb_state.cdc_out_ep = ep_addr & 0x0F;
                }
            }
        }

        pos += desc_len;
    }
}

/* Asks for the next string of the device descriptor, counting from n, and then
 * for the configuration. "A value of zero indicates that there is no string"
 * (USB 2.0, 9.6.1), and no host asks for that one. */
static void usb_request_strings_from(int n) {
    usb_state.ctrl_state = USB_CTRL_IDLE;
    for (; n < 3; n++) {
        if (!usb_state.string_index[n]) continue;
        usb_send_setup(0x80, 6, 0x0300 | usb_state.string_index[n], 0x0409, 64);
        usb_state.enum_state = USB_ENUM_GET_STRING_MFR + n;
        return;
    }
    /* SET_CONFIGURATION 1 */
    usb_send_setup(0x00, 9, 1, 0, 0);
    usb_state.enum_state = USB_ENUM_SET_CONFIG;
}

static void usb_enum_step(void) {
    if (usb_state.ctrl_state != USB_CTRL_IDLE &&
        usb_state.ctrl_state != USB_CTRL_DONE) {
        /* Transfer in progress. A device that leaves a request without an answer
         * for 5 s is reset and enumerated anew. */
        if (usb_state.enum_state < USB_ENUM_ACTIVE && usb_state.ctrl_deadline &&
            global_cycle_count >= usb_state.ctrl_deadline) {
            usb_state.ctrl_deadline = 0;
            usb_state.ctrl_state = USB_CTRL_IDLE;
            usb_state.enum_state = USB_ENUM_BUS_RESET;
        }
        return;
    }

    if (usb_state.delay > 0) {
        usb_state.delay--;
        return;
    }

    switch (usb_state.enum_state) {
    case USB_ENUM_DISABLED:
        break;

    case USB_ENUM_WAIT_PULLUP:
        if (usb_state.sie_ctrl & USB_SIE_CTRL_PULLUP_EN) {
            usb_state.enum_state = USB_ENUM_BUS_RESET;
            usb_state.delay = 500;
        }
        break;

    case USB_ENUM_BUS_RESET:
        usb_state.sie_status |= USB_SIE_BUS_RESET | USB_SIE_CONNECTED;
        usb_fire_irq();
        usb_state.enum_state = USB_ENUM_GET_DESC_8;
        usb_state.delay = 500;
        usb_state.reset_deadline = usb_cycles_from_now(USB_HOST_RESET_US);
        usb_state.ctrl_state = USB_CTRL_IDLE;
        usb_state.ep0_max_packet = 64;
        break;

    case USB_ENUM_GET_DESC_8:
        /* The first request waits for the firmware to acknowledge the reset: a busy
         * one clears BUS_RESET and SETUP_REC at once (embassy-rp) and would lose a
         * request that came before. The emulated host shortens its pause when the
         * device is ready sooner and never makes it longer. */
        if ((usb_state.sie_status & USB_SIE_BUS_RESET) &&
            global_cycle_count < usb_state.reset_deadline) {
            usb_state.delay = 500;
            break;
        }
        /* GET_DEVICE_DESCRIPTOR, first 8 bytes */
        usb_send_setup(0x80, 6, 0x0100, 0, 8);
        usb_state.enum_state = USB_ENUM_SET_ADDRESS;
        break;

    case USB_ENUM_SET_ADDRESS:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            /* The first 8 bytes of the device descriptor end with the size of the
             * packets of EP0: 8, 16, 32 or 64 (USB 2.0, 9.6.1). */
            int size = usb_state.in_accum_len >= 8 ? usb_state.in_accum[7] : 64;
            if (size == 8 || size == 16 || size == 32) usb_state.ep0_max_packet = size;
            /* Assign address 1 */
            usb_send_setup(0x00, 5, 1, 0, 0);
            usb_state.enum_state = USB_ENUM_GET_DESC_FULL;
            usb_state.delay = 50;
        }
        break;

    case USB_ENUM_GET_DESC_FULL:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            usb_state.address_deadline = usb_cycles_from_now(USB_HOST_ADDRESS_US);
        }
        /* The device takes its address when it sees the end of the status stage.
         * With the next SETUP there as well it may do so too late (usb-device
         * goes back from "configured" to "addressed"): the host waits for the
         * firmware, at most as long as a real one always does. */
        if ((usb_state.buff_status & 1u) && global_cycle_count < usb_state.address_deadline)
            break;
        /* GET_DEVICE_DESCRIPTOR, full 18 bytes */
        usb_send_setup(0x80, 6, 0x0100, 0, 18);
        usb_state.enum_state = USB_ENUM_GET_CONFIG_SHORT;
        break;

    case USB_ENUM_GET_CONFIG_SHORT:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            if (usb_state.in_accum_len >= 18)
                memcpy(usb_state.string_index, &usb_state.in_accum[14], 3);
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_CONFIGURATION_DESCRIPTOR, first 9 bytes to get total length */
            usb_send_setup(0x80, 6, 0x0200, 0, 9);
            usb_state.enum_state = USB_ENUM_GET_CONFIG_FULL;
        }
        break;

    case USB_ENUM_GET_CONFIG_FULL:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            /* Read wTotalLength from the 9-byte config header (in_accum).
             * No 255 cap: MP's CDC config is small (75B) but MSC/NCM
             * composites exceed 255 and truncation wedges parsing. */
            usb_state.config_total_len = 0;
            if (usb_state.in_accum_len >= 4)
                usb_state.config_total_len =
                    usb_state.in_accum[2] | (usb_state.in_accum[3] << 8);
            if (usb_state.config_total_len > (int)sizeof(usb_state.in_accum))
                usb_state.config_total_len = sizeof(usb_state.in_accum);
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_CONFIGURATION_DESCRIPTOR, full length */
            usb_send_setup(0x80, 6, 0x0200, 0, usb_state.config_total_len);
            usb_state.enum_state = USB_ENUM_GET_CONFIG_DATA;
        }
        break;

    case USB_ENUM_GET_CONFIG_DATA:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            /* Parse CDC endpoints now: string requests below will clobber EP0 buf */
            usb_parse_config_desc();
            if (usb_state.cdc_in_ep == 0) usb_state.cdc_in_ep = 2;
            if (usb_state.cdc_out_ep == 0) usb_state.cdc_out_ep = 2;
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* GET_STRING descriptor 0 (language IDs) like a real host */
            usb_send_setup(0x80, 6, 0x0300, 0, 4);
            usb_state.enum_state = USB_ENUM_GET_STRING_LANG;
        }
        break;

    case USB_ENUM_GET_STRING_LANG:
    case USB_ENUM_GET_STRING_MFR:
    case USB_ENUM_GET_STRING_PROD:
    case USB_ENUM_GET_STRING_SN:
        /* Manufacturer, product, serial number, then the configuration */
        if (usb_state.ctrl_state == USB_CTRL_DONE)
            usb_request_strings_from((int)usb_state.enum_state - USB_ENUM_GET_STRING_LANG);
        break;

    case USB_ENUM_SET_CONFIG:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_INTERFACE: select CDC data alt-setting (like real host after config) */
            usb_send_setup(0x01, 0x0B, 0, usb_state.cdc_iface, 0);
            usb_state.enum_state = USB_ENUM_SET_INTERFACE;
        }
        break;

    case USB_ENUM_SET_INTERFACE:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_LINE_CODING: 115200 baud, 8N1 */
            usb_state.out_data[0] = 0x00; usb_state.out_data[1] = 0xC2;
            usb_state.out_data[2] = 0x01; usb_state.out_data[3] = 0x00; /* 115200 LE */
            usb_state.out_data[4] = 0x00; /* 1 stop bit */
            usb_state.out_data[5] = 0x00; /* No parity */
            usb_state.out_data[6] = 0x08; /* 8 data bits */
            usb_state.out_data_len = 7;
            usb_send_setup(0x21, 0x20, 0, usb_state.cdc_iface, 7);
            usb_state.enum_state = USB_ENUM_CDC_SET_LINE_CODING;
        }
        break;

    case USB_ENUM_CDC_SET_LINE_CODING:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_LINE_CODING: 115200 baud, 8N1 */
            usb_state.out_data[0] = 0x00; usb_state.out_data[1] = 0xC2;
            usb_state.out_data[2] = 0x01; usb_state.out_data[3] = 0x00; /* 115200 LE */
            usb_state.out_data[4] = 0x00; /* 1 stop bit */
            usb_state.out_data[5] = 0x00; /* No parity */
            usb_state.out_data[6] = 0x08; /* 8 data bits */
            usb_state.out_data_len = 7;
            usb_send_setup(0x21, 0x20, 0, usb_state.cdc_iface, 7);
            usb_state.enum_state = USB_ENUM_CDC_SET_CTRL_LINE;
        }
        break;

    case USB_ENUM_CDC_SET_CTRL_LINE:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
            /* SET_CONTROL_LINE_STATE: DTR=1, RTS=1 */
            usb_send_setup(0x21, 0x22, 0x0003, usb_state.cdc_iface, 0);
            usb_state.enum_state = USB_ENUM_ACTIVE;
        }
        break;

    case USB_ENUM_ACTIVE:
        if (usb_state.ctrl_state == USB_CTRL_DONE) {
            usb_state.ctrl_state = USB_CTRL_IDLE;
        }
        break;
    }
}

/* ========================================================================
 * CDC Data Path
 * ======================================================================== */

static void usb_handle_cdc(void) {
    if (usb_state.cdc_in_ep == 0) return;

    /* Check CDC bulk IN endpoint for data from device */
    int ep = usb_state.cdc_in_ep;
    uint32_t buf_ctrl_off = USB_DPRAM_BUF_CTRL + ep * 8;  /* IN */
    uint32_t buf_ctrl = dpram_read32(buf_ctrl_off);

    if ((buf_ctrl & USB_BUF_CTRL_FULL) && (buf_ctrl & USB_BUF_CTRL_AVAILABLE)) {
        /* IN direction (device->host): bufctrl_prepare16(is_rx=false)
         * arms AVAIL=1 FULL=1 LEN=buflen. Our completion clears both
         * (HW semantics; guest sync asserts !FULL for TX), so a picked
         * buffer never re-matches — no duplicate emits. */
        int len = buf_ctrl & USB_BUF_CTRL_LEN_MASK;
        {
            static int cin_tr = -1;
            if (cin_tr < 0) cin_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
            if (cin_tr)
                fprintf(stderr, "[USB-CDC] IN ep=%d len=%d bc=%08x\n", ep, len, buf_ctrl);
        }

        /* Get buffer address from EP control register */
        uint32_t ep_ctrl_off = USB_DPRAM_EP_CTRL + (ep - 1) * 8;  /* IN control */
        uint32_t ep_ctrl = dpram_read32(ep_ctrl_off);
        uint32_t buf_addr = (ep_ctrl & 0xFFFF) & ~0x3F;  /* bits [15:6] << 0, already aligned */
        /* Actually bits [15:6] are the address divided by 64 ... no, bits [15:6] ARE the address with lower 6 bits zero */
        /* RP2040: BUFFER_ADDRESS is bits [15:6], shift not needed since they store byte address with 64-byte alignment */
        buf_addr = ep_ctrl & 0xFFC0;  /* bits [15:6] */

        if (buf_addr > 0 && buf_addr + len <= USBCTRL_DPRAM_SIZE) {
            /* Always emit CDC output to stdout (UART TX has its own path in
             * uart.c). -stdin selects the *input* target only; conditioning
             * output on usb_cdc_stdout_enabled is what muted UART shells.
             * WASM exception: the browser has a single serial monitor, so
             * CDC output always goes there via putchar (fwrite would bypass
             * it to console.log). */
#ifdef __EMSCRIPTEN__
                /* WASM: route via putchar so browser serial monitor (uart_tx_buf)
                 * captures USB CDC too; fwrite would bypass it to console.log. */
                extern void picoemu_bridge_serial_tx(int port, int c);
                for (int i = 0; i < len; i++) picoemu_bridge_serial_tx(3, usb_state.dpram[buf_addr + i]);
#else
                fwrite(&usb_state.dpram[buf_addr], 1, (size_t)len, stdout);
                /* M23: batch flush, not per-write */
                static int cdc_flush_ctr = 0;
                if (++cdc_flush_ctr >= 8 || memchr(&usb_state.dpram[buf_addr], '\n', (size_t)len)) {
                    fflush(stdout);
                    cdc_flush_ctr = 0;
                }
#endif
                if (__builtin_expect(expect_enabled, 0))
                    expect_append((const char *)&usb_state.dpram[buf_addr], (size_t)len);
        }

        /* Complete the transfer */
        buf_ctrl &= ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL);
        dpram_write32(buf_ctrl_off, buf_ctrl);
        usb_state.buff_status |= (1u << (ep * 2));  /* EPn_IN */
        usb_fire_irq();
    }
}

/* Push a byte into the CDC OUT endpoint (for stdin input) */
int usb_cdc_rx_push(uint8_t byte) {
    if (usb_state.enum_state != USB_ENUM_ACTIVE) return 0;
    if (usb_state.cdc_out_ep == 0) return 0;

    /* Queue into CDC RX FIFO */
    if (usb_state.cdc_rx_count < (int)sizeof(usb_state.cdc_rx_fifo)) {
        usb_state.cdc_rx_fifo[usb_state.cdc_rx_head] = byte;
        usb_state.cdc_rx_head = (usb_state.cdc_rx_head + 1) % (int)sizeof(usb_state.cdc_rx_fifo);
        usb_state.cdc_rx_count++;
        return 1;
    }

    return 0;
}

int usb_cdc_stdio_active(void) {
    return usb_state.enum_state == USB_ENUM_ACTIVE &&
           usb_state.cdc_in_ep != 0 &&
           usb_state.cdc_out_ep != 0;
}

/* Drain CDC RX FIFO into the OUT endpoint when firmware has buffer available */
static void usb_cdc_rx_drain(void) {
    if (usb_state.cdc_rx_count == 0) return;
    if (usb_state.cdc_out_ep == 0) return;

    int ep = usb_state.cdc_out_ep;
    uint32_t buf_ctrl_off = USB_DPRAM_BUF_CTRL + ep * 8 + 4;  /* OUT */
    uint32_t buf_ctrl = dpram_read32(buf_ctrl_off);

    {
        static int cdc_tr = -1;
        if (cdc_tr < 0) cdc_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
        if (cdc_tr) {
            uint32_t ep_ctrl_dbg = dpram_read32(USB_DPRAM_EP_CTRL + (ep - 1) * 8 + 4);
            fprintf(stderr, "[USB-CDC] drain? count=%d ep=%d bc=%08x epctrl=%08x\n",
                    usb_state.cdc_rx_count, ep, buf_ctrl, ep_ctrl_dbg);
        }
    }

    /* OUT direction (host->device): tinyusb's bufctrl_prepare16 arms
     * RX with AVAILABLE *SET* and FULL *CLEAR* (FULL is TX-only:
     * buf_ctrl |= FULL runs only when !is_rx; verified Sep 2026
     * against MP's bundled tinyusb b549ac1: bufctrl_prepare16 /
     * bufctrl_write32 / dcd_rp2040.c BUFF_STATUS handler). Drain ONLY
     * the armed state (AVAIL=1 FULL=0). A FULL=1 residue is OUR
     * unconsumed completion (HW sets FULL + clears AVAIL on RX done;
     * guest sync asserts FULL) — rewriting it before the guest ISR
     * reaps it destroys the pending bytes (live evidence: 16B
     * "import bluetooth" overwritten by 1B CR). The guest re-arms
     * over FULL=1 freely (bufctrl_write32 panics only on AVAIL, not
     * FULL), so waiting wedges nothing; FIFO holds bytes till then.
     * buf_addr: low 16 bits of EP_CTRL (dpram offset), 64B-aligned. */
    if ((buf_ctrl & USB_BUF_CTRL_AVAILABLE) &&
        !(buf_ctrl & USB_BUF_CTRL_FULL)) {
        /* Get buffer address and max packet size */
        uint32_t ep_ctrl_off = USB_DPRAM_EP_CTRL + (ep - 1) * 8 + 4;  /* OUT control */
        uint32_t ep_ctrl = dpram_read32(ep_ctrl_off);
        uint32_t buf_addr = (ep_ctrl & 0xFFFF) & ~0x3F;
        int max_pkt = buf_ctrl & USB_BUF_CTRL_LEN_MASK;
        if (max_pkt == 0) max_pkt = 64;

        if (buf_addr > 0 && buf_addr < USBCTRL_DPRAM_SIZE) {
            /* Copy as many bytes as possible from FIFO into the buffer */
            int len = 0;
            while (len < max_pkt && usb_state.cdc_rx_count > 0 &&
                   buf_addr + len < USBCTRL_DPRAM_SIZE) {
                usb_state.dpram[buf_addr + len] = usb_state.cdc_rx_fifo[usb_state.cdc_rx_tail];
                usb_state.cdc_rx_tail = (usb_state.cdc_rx_tail + 1) % (int)sizeof(usb_state.cdc_rx_fifo);
                usb_state.cdc_rx_count--;
                len++;
            }

            /* HW completion: HW writes xferred LEN and sets FULL=1,
             * then raises BUFF_STATUS. AVAIL is consumed (guest's next
             * bufctrl_write32 panics if it is still set). LEN = our
             * bytes so the sync copies exactly them. */
            buf_ctrl = (buf_ctrl & ~(USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_LEN_MASK))
                     | USB_BUF_CTRL_FULL | (len & USB_BUF_CTRL_LEN_MASK);
            dpram_write32(buf_ctrl_off, buf_ctrl);
            usb_state.buff_status |= (1u << (ep * 2 + 1));  /* EPn_OUT */
            usb_fire_irq();
        }
    }
}

/* ========================================================================
 * USB Step (called from main loop)
 * ======================================================================== */

/* The host and its cable */
static int usb_no_host;
static uint64_t usb_idle_end; /* global_cycle_count: the idle bus suspends the device, 0 = it has */

void usb_set_host(int connected) {
    if (usb_no_host == !connected) return;
    usb_no_host = !connected;
    /* What was under way ends with the cable; a new host starts anew. */
    usb_state.enum_state = USB_ENUM_DISABLED;
    usb_state.ctrl_state = USB_CTRL_IDLE;
    usb_state.ctrl_deadline = 0;
    usb_state.delay = 0;
    usb_state.sof_next_cycle = 0;
    usb_state.cdc_in_ep = usb_state.cdc_out_ep = 0;
    usb_state.cdc_rx_head = usb_state.cdc_rx_tail = usb_state.cdc_rx_count = 0;
    usb_idle_end = usb_cycles_from_now(USB_IDLE_US);
}

/* An idle bus: a full-speed device suspends once, and nothing else happens. */
static void usb_idle_step(void) {
    if (!usb_idle_end || global_cycle_count < usb_idle_end) return;
    usb_idle_end = 0;
    usb_state.sie_status |= USB_SIE_SUSPENDED;
}

static void usb_host_step(void) {
    /* First time enabled: start enumeration */
    if (usb_state.enum_state == USB_ENUM_DISABLED) {
        fprintf(stderr, "[USB] Enumeration starting\n");
        usb_state.enum_state = USB_ENUM_WAIT_PULLUP;
        usb_state.sie_status |= USB_SIE_VBUS_DETECTED;
    }

    /* Advance control transfer */
    usb_ctrl_step();

    /* Advance enumeration */
    usb_enum_step();

    /* A full-speed host sends a SOF every 1 ms once the bus is reset. TinyUSB
     * needs them: its RP2040-E15 workaround defers a bulk IN transfer that
     * starts 800-998 us after the last SOF until the next SOF interrupt. */
    if (usb_state.enum_state > USB_ENUM_BUS_RESET) {
        uint64_t period = 1000ull * (timing_config.cycles_per_us ? timing_config.cycles_per_us : 1);
        if (usb_state.sof_next_cycle == 0) {
            usb_state.sof_next_cycle = global_cycle_count + period;
        } else if (global_cycle_count >= usb_state.sof_next_cycle) {
            usb_state.sof_frame = (usb_state.sof_frame + 1) & 0x7FF;
            usb_state.sof_pending = 1;
            usb_state.sof_next_cycle = global_cycle_count + period;
        }
    }

    /* Handle CDC data when active */
    if (usb_state.enum_state == USB_ENUM_ACTIVE) {
        usb_handle_cdc();
        usb_cdc_rx_drain();
    }
}

void usb_step(void) {
    /* Only active when controller is enabled */
    if (!(usb_state.main_ctrl & USB_MAIN_CTRL_EN)) {
        return;
    }
    if (usb_no_host) usb_idle_step();
    else usb_host_step();

    /* Level-triggered IRQ: real HW keeps the line asserted while any
     * unmasked source is pending, so firmware that enables INTE/NVIC after
     * the event still takes the interrupt. We used to fire only on edges,
     * which lost the first SETUP when firmware enabled USB interrupts a
     * few hundred instructions later (hello_usb stuck before EP0 traffic). */
    {
        uint32_t intr = usb_compute_intr();
        uint32_t ints = (intr | usb_state.intf) & usb_state.inte;
        if (ints)
            nvic_signal_rp2350_irq(IRQ_USBCTRL_IRQ_ACPI);  /* USBCTRL_IRQ */
    }
}

/* ========================================================================
 * Init / Match / Read / Write
 * ======================================================================== */

void usb_init(void) {
    memset(&usb_state, 0, sizeof(usb_state_t));
    usb_idle_end = usb_cycles_from_now(USB_IDLE_US);
    usb_state.ep0_max_packet = 64;
    usb_state.ep_abort_done = 0xFFFFFFFF;
}

int usb_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;
    if (base >= USBCTRL_DPRAM_BASE && base < USBCTRL_DPRAM_BASE + USBCTRL_DPRAM_SIZE)
        return 1;
    if (base >= USBCTRL_REGS_BASE && base < USBCTRL_REGS_BASE + USBCTRL_REGS_SIZE)
        return 1;
    return 0;
}

uint32_t usb_read32(uint32_t addr) {
    uint32_t base = addr & ~0x3000;

    /* DPRAM reads */
    if (base >= USBCTRL_DPRAM_BASE && base < USBCTRL_DPRAM_BASE + USBCTRL_DPRAM_SIZE) {
        uint32_t off = base - USBCTRL_DPRAM_BASE;
        uint32_t val;
        memcpy(&val, &usb_state.dpram[off], 4);
        return val;
    }

    /* Controller registers */
    uint32_t offset = base - USBCTRL_REGS_BASE;
    switch (offset) {
    case USB_ADDR_ENDP:
        return usb_state.addr_endp;
    case USB_MAIN_CTRL:
        return usb_state.main_ctrl;
    case USB_SOF_RD:
        /* DEV_SOF: "Cleared by reading SOF_RD" (RP2040 / RP2350 USB INTR). */
        usb_state.sof_pending = 0;
        return usb_state.sof_frame;
    case USB_SIE_CTRL:
        return usb_state.sie_ctrl;
    case USB_SIE_STATUS:
        return usb_state.sie_status;
    case USB_INT_EP_CTRL:
        return usb_state.int_ep_ctrl;
    case USB_BUFF_STATUS:
        return usb_state.buff_status;
    case USB_BUFF_CPU_SHOULD_HANDLE:
        /* RP2040 Table 406/407: single-buffered EPs always use buffer 0,
         * so the selector is 0 for every pending bit here (EP0 + single-
         * buffered OUT arming in usb_cdc_rx_drain). New TinyUSB reads it
         * to pick the completion half; returning buff_status would make
         * it sync buffer 1's zeros (LEN 16 bits up = FULL+PID+garbage).
         * See https://github.com/raspberrypi/pico-sdk usb_dpram.h. */
        return 0;
    case USB_EP_ABORT:
        return usb_state.ep_abort;
    case USB_EP_ABORT_DONE:
        return usb_state.ep_abort_done;
    case USB_EP_STALL_ARM:
        return usb_state.ep_stall_arm;
    case USB_EP_STATUS_STALL_NAK:
        return usb_state.ep_status_stall_nak;
    case USB_USB_MUXING:
        return usb_state.usb_muxing;
    case USB_USB_PWR:
        return usb_state.usb_pwr;
    case USB_INTR:
        return usb_compute_intr();
    case USB_INTE:
        return usb_state.inte;
    case USB_INTF:
        return usb_state.intf;
    case USB_INTS:
        return (usb_compute_intr() | usb_state.intf) & usb_state.inte;
    case USB_NAK_POLL:
        return 0;
    default:
        return 0;
    }
}

void usb_write32(uint32_t addr, uint32_t val) {
    uint32_t base = addr & ~0x3000;
    uint32_t alias = (addr >> 12) & 0x3;

    /* DPRAM writes (no alias for DPRAM) (H19: guard unaligned overflow) */
    if (base >= USBCTRL_DPRAM_BASE && base < USBCTRL_DPRAM_BASE + USBCTRL_DPRAM_SIZE) {
        usb_state.dpram_touched = 1;
        uint32_t off = base - USBCTRL_DPRAM_BASE;
        if (off + 4 > USBCTRL_DPRAM_SIZE) return;
        if (alias == 0) {
            memcpy(&usb_state.dpram[off], &val, 4);
        } else {
            uint32_t cur;
            memcpy(&cur, &usb_state.dpram[off], 4);
            switch (alias) {
                case 1: cur ^= val; break;
                case 2: cur |= val; break;
                case 3: cur &= ~val; break;
            }
            memcpy(&usb_state.dpram[off], &cur, 4);
        }
        /* Trace EP0 buf_ctrl arming (PICOEMU_USB_TRACE=1) */
        if (off == USB_DPRAM_BUF_CTRL || off == USB_DPRAM_BUF_CTRL + 4) {
            static int ep0_tr = -1;
            if (ep0_tr < 0) ep0_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
            if (ep0_tr) {
                uint32_t bc;
                memcpy(&bc, &usb_state.dpram[off], 4);
                fprintf(stderr, "[USB-EP0] %s <= %08x (enum=%d ctrl=%d)\n",
                        off == USB_DPRAM_BUF_CTRL ? "IN " : "OUT",
                        bc, (int)usb_state.enum_state, (int)usb_state.ctrl_state);
            }
        }
        return;
    }

    /* Controller registers */
    uint32_t offset = base - USBCTRL_REGS_BASE;

    /* Trace key register writes (PICOEMU_USB_TRACE=1) */
    if (offset == USB_MAIN_CTRL || offset == USB_SIE_CTRL || offset == USB_INTE) {
        static int reg_tr = -1;
        if (reg_tr < 0) reg_tr = getenv("PICOEMU_USB_TRACE") ? 1 : 0;
        if (reg_tr)
            fprintf(stderr, "[USB-REG] +%02x <= %08x (enum=%d ctrl=%d)\n",
                    offset, val, (int)usb_state.enum_state, (int)usb_state.ctrl_state);
    }

    #define ALIAS_APPLY(reg) do { \
        switch (alias) { \
            case 0: (reg) = val; break; \
            case 1: (reg) ^= val; break; \
            case 2: (reg) |= val; break; \
            case 3: (reg) &= ~val; break; \
        } \
    } while(0)

    switch (offset) {
    case USB_ADDR_ENDP:
        ALIAS_APPLY(usb_state.addr_endp);
        break;
    case USB_MAIN_CTRL:
        ALIAS_APPLY(usb_state.main_ctrl);
        break;
    case USB_SIE_CTRL:
        usb_state.sie_ctrl_written = 1;
        ALIAS_APPLY(usb_state.sie_ctrl);
        break;
    case USB_SIE_STATUS:
        /* L26 W1C: all aliases clear (XOR/OR must not set bits) */
        usb_state.sie_status &= ~val;
        break;
    case USB_INT_EP_CTRL:
        ALIAS_APPLY(usb_state.int_ep_ctrl);
        break;
    case USB_BUFF_STATUS:
        /* L26 W1C: all aliases clear */
        usb_state.buff_status &= ~val;
        break;
    case USB_EP_ABORT:
        ALIAS_APPLY(usb_state.ep_abort);
        break;
    case USB_EP_ABORT_DONE:
        /* L26 W1C: all aliases clear */
        usb_state.ep_abort_done &= ~val;
        break;
    case USB_EP_STALL_ARM:
        ALIAS_APPLY(usb_state.ep_stall_arm);
        break;
    case USB_EP_STATUS_STALL_NAK:
        /* L26 W1C: all aliases clear */
        usb_state.ep_status_stall_nak &= ~val;
        break;
    case USB_USB_MUXING:
        ALIAS_APPLY(usb_state.usb_muxing);
        break;
    case USB_USB_PWR:
        ALIAS_APPLY(usb_state.usb_pwr);
        break;
    case USB_INTE:
        ALIAS_APPLY(usb_state.inte);
        break;
    case USB_INTF:
        ALIAS_APPLY(usb_state.intf);
        break;
    default:
        break;
    }

    #undef ALIAS_APPLY
}
