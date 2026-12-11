/* USB-MIDI 1.0 device on the STM32G0 USB DRD FS peripheral (32-bit registers and PMA), polled.
 * EP0 control, EP1 bulk OUT/IN 64 bytes. Class-compliant: no host driver.
 * Identity comes from usb_id (product, serial, PID); whole event packets go to and from the user so SysEx keeps
 * its CIN byte counts; the send queue is sized for the app's SysEx replies. */
#include "usb_midi.h"
#include "regs.h"

/* PMA layout: buffer descriptor table at 0 (8 bytes per channel), then 64-byte buffers */
#define BUF_EP0_TX 64u
#define BUF_EP0_RX 128u
#define BUF_EP1_RX 192u
#define BUF_EP1_TX 256u
#define RX_BLK64   ((1u << 31) | (1u << 26))     /* BLSIZE = 32 bytes, NUM_BLOCK = 2 */

static uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 1, 2, 3, 1
};
static const uint8_t cfg_desc[101] = {
    9, 2, 101, 0, 2, 1, 0, 0x80, 50,
    9, 4, 0, 0, 0, 1, 1, 0, 0,                      /* audio control */
    9, 0x24, 1, 0x00, 0x01, 9, 0, 1, 1,
    9, 4, 1, 0, 2, 1, 3, 0, 0,                      /* MIDI streaming */
    7, 0x24, 1, 0x00, 0x01, 65, 0,
    6, 0x24, 2, 1, 1, 0,                            /* IN jack embedded 1 */
    6, 0x24, 2, 2, 2, 0,                            /* IN jack external 2 */
    9, 0x24, 3, 1, 3, 1, 2, 1, 0,                   /* OUT jack embedded 3 <- 2 */
    9, 0x24, 3, 2, 4, 1, 1, 1, 0,                   /* OUT jack external 4 <- 1 */
    9, 5, 0x01, 2, 64, 0, 0, 0, 0,
    5, 0x25, 1, 1, 1,
    9, 5, 0x81, 2, 64, 0, 0, 0, 0,
    5, 0x25, 1, 1, 3,
};
static const uint8_t str0[4] = { 4, 3, 0x09, 0x04 };

static uint8_t strbuf[64];
static const uint8_t *tx_ptr;
static uint16_t tx_left;
static uint8_t tx_zlp, pending_addr, configured, ep1_busy, attached;

/* send queue (to host), 4-byte USB-MIDI event packets */
#define QN 256u
static uint32_t q[QN];
static volatile uint16_t qh, qt;

static void pma_read(uint32_t off, uint8_t *p, unsigned n)
{
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t w = REG(USB_PMA + off + i);
        for (unsigned k = 0; k < 4 && i + k < n; k++) p[i + k] = (uint8_t)(w >> (8 * k));
    }
}

static void pma_write(uint32_t off, const uint8_t *p, unsigned n)
{
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t w = 0;
        for (unsigned k = 0; k < 4 && i + k < n; k++) w |= (uint32_t)p[i + k] << (8 * k);
        REG(USB_PMA + off + i) = w;
    }
}

#define BD_TX(ep) REG(USB_PMA + 8u * (ep))
#define BD_RX(ep) REG(USB_PMA + 8u * (ep) + 4u)
#define EP_RW (EP_EA | EP_KIND | EP_UTYPE)

static void ep_stat(int ep, uint32_t mask, uint32_t stat)
{
    uint32_t v = USB_CHEP(ep);
    USB_CHEP(ep) = (v & EP_RW) | EP_VTRX | EP_VTTX | ((v ^ stat) & mask);
}

static void ep_clear(int ep, uint32_t vt)          /* clear VTRX or VTTX */
{
    uint32_t v = USB_CHEP(ep);
    USB_CHEP(ep) = (v & EP_RW) | ((EP_VTRX | EP_VTTX) & ~vt);
}

static void ep0_send_next(void)
{
    unsigned n = tx_left > 64 ? 64 : tx_left;
    pma_write(BUF_EP0_TX, tx_ptr, n);
    BD_TX(0) = BUF_EP0_TX | (uint32_t)n << 16;
    tx_ptr += n;
    tx_left = (uint16_t)(tx_left - n);
    if (!tx_left && n < 64) tx_zlp = 0;
    ep_stat(0, EP_STATTX, EP_TX_VALID);
}

static void ep0_send(const uint8_t *p, unsigned n, unsigned wlen)
{
    if (n > wlen) n = wlen;
    tx_ptr = p;
    tx_left = (uint16_t)n;
    tx_zlp = n < wlen && n % 64 == 0;
    ep0_send_next();
}

static void ep0_stall(void) { ep_stat(0, EP_STATTX | EP_STATRX, EP_TX_STALL | EP_RX_VALID); }

static void ep1_open(void)
{
    BD_TX(1) = BUF_EP1_TX;
    BD_RX(1) = BUF_EP1_RX | RX_BLK64;
    USB_CHEP(1) = EP_TYPE_BULK | 1 | EP_VTRX | EP_VTTX;       /* toggles start at 0 after reset */
    ep_stat(1, EP_STATTX | EP_STATRX | EP_DTOGTX | EP_DTOGRX, EP_TX_NAK | EP_RX_VALID);
    ep1_busy = 0;
}

static void setup(void)
{
    uint8_t s[8];
    pma_read(BUF_EP0_RX, s, 8);
    uint16_t wval = (uint16_t)(s[2] | s[3] << 8), wlen = (uint16_t)(s[6] | s[7] << 8);
    static const uint8_t zero2[2] = { 0, 0 };
    if ((s[0] & 0x60) != 0) { ep0_stall(); return; }      /* no class/vendor requests */
    switch (s[1]) {
    case 6:                                                 /* GET_DESCRIPTOR */
        if (s[3] == 1) {
            dev_desc[8] = (uint8_t)usb_id.vid; dev_desc[9] = (uint8_t)(usb_id.vid >> 8);
            dev_desc[10] = (uint8_t)usb_id.pid; dev_desc[11] = (uint8_t)(usb_id.pid >> 8);
            dev_desc[12] = (uint8_t)usb_id.bcd; dev_desc[13] = (uint8_t)(usb_id.bcd >> 8);
            ep0_send(dev_desc, sizeof dev_desc, wlen);
        }
        else if (s[3] == 2) ep0_send(cfg_desc, sizeof cfg_desc, wlen);
        else if (s[3] == 3 && s[2] == 0) ep0_send(str0, sizeof str0, wlen);
        else if (s[3] == 3 && s[2] <= 3) {
            const char *t = s[2] == 1 ? usb_id.manufacturer : s[2] == 2 ? usb_id.product : usb_id.serial;
            unsigned n = 2;
            while (*t && n + 2 <= sizeof strbuf) { strbuf[n++] = (uint8_t)*t++; strbuf[n++] = 0; }
            strbuf[0] = (uint8_t)n; strbuf[1] = 3;
            ep0_send(strbuf, n, wlen);
        } else ep0_stall();
        break;
    case 5:                                                 /* SET_ADDRESS: applied after the status IN */
        pending_addr = (uint8_t)(wval & 0x7F);
        ep0_send(0, 0, 0);
        break;
    case 9:                                                 /* SET_CONFIGURATION */
        configured = (uint8_t)wval;
        if (configured) ep1_open();
        ep0_send(0, 0, 0);
        break;
    case 8: { static uint8_t c; c = configured; ep0_send(&c, 1, wlen); break; }
    case 0: ep0_send(zero2, 2, wlen); break;               /* GET_STATUS */
    case 10: { static const uint8_t z = 0; ep0_send(&z, 1, wlen); break; }   /* GET_INTERFACE */
    case 11: case 1: case 3: ep0_send(0, 0, 0); break;     /* SET_INTERFACE, CLEAR/SET_FEATURE */
    default: ep0_stall();
    }
}

static int rx_held;   /* EP1 OUT holds an unread packet (NAKing) */

static void reset(void)
{
    rx_held = 0;
    BD_TX(0) = BUF_EP0_TX;
    BD_RX(0) = BUF_EP0_RX | RX_BLK64;
    USB_CHEP(0) = EP_TYPE_CONTROL | EP_VTRX | EP_VTTX;
    ep_stat(0, EP_STATTX | EP_STATRX | EP_DTOGTX | EP_DTOGRX, EP_TX_NAK | EP_RX_VALID);
    USB_DADDR = USB_DADDR_EF;
    configured = 0;
    ep1_busy = 0;
    qh = qt = 0;
}

void usb_midi_init(void)
{
    PWR_CR2 |= PWR_CR2_USV;
    USB_CNTR = USB_CNTR_FRES;                               /* power up, still in reset */
    for (volatile int i = 0; i < 100; i++) ;                /* tSTARTUP 1 us */
    USB_CNTR = 0;
    USB_ISTR = 0;
    USB_CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM;
}

static void attach(int vbus)
{
    if (vbus == attached) return;
    attached = (uint8_t)vbus;
    if (vbus) USB_BCDR |= USB_BCDR_DPPU;
    else { USB_BCDR &= ~USB_BCDR_DPPU; configured = 0; }
}

int usb_midi_configured(void) { return configured != 0; }
uint16_t usb_midi_frame(void) { return (uint16_t)(USB_FNR & 0x7FFu); }
int usb_midi_tx_room(void) { return (int)((qt - qh - 1u) & (QN - 1u)); }

int usb_midi_send(uint32_t packet)
{
    if (!configured) return 0;
    uint16_t n = (uint16_t)((qh + 1u) & (QN - 1u));
    if (n == qt) return 0;                                  /* full: drop */
    q[qh] = packet;
    qh = n;
    return 1;
}

static void ep1_flush(void)
{
    if (ep1_busy || qh == qt) return;
    unsigned n = 0;
    while (qt != qh && n < 64) {
        REG(USB_PMA + BUF_EP1_TX + n) = q[qt];
        qt = (uint16_t)((qt + 1u) & (QN - 1u));
        n += 4;
    }
    BD_TX(1) = BUF_EP1_TX | (uint32_t)n << 16;
    ep1_busy = 1;
    ep_stat(1, EP_STATTX, EP_TX_VALID);
}

void usb_midi_poll(int vbus)
{
    attach(vbus);
    uint32_t istr = USB_ISTR;
    if (istr & USB_ISTR_RESET) { USB_ISTR = ~USB_ISTR_RESET; reset(); return; }
    while ((istr = USB_ISTR) & USB_ISTR_CTR) {
        int ep = (int)(istr & 15);
        uint32_t v = USB_CHEP(ep);
        if (ep == 0) {
            if (v & EP_VTRX) {
                int is_setup = (v & EP_SETUP) != 0;
                ep_clear(0, EP_VTRX);
                if (is_setup) setup();
                ep_stat(0, EP_STATRX, EP_RX_VALID);
            }
            if (v & EP_VTTX) {
                ep_clear(0, EP_VTTX);
                if (pending_addr) { USB_DADDR = USB_DADDR_EF | pending_addr; pending_addr = 0; }
                if (tx_left || tx_zlp) { if (!tx_left) tx_zlp = 0; ep0_send_next(); }
            }
        } else if (ep == 1) {
            if (v & EP_VTRX) {
                ep_clear(1, EP_VTRX);
                rx_held = 1;              /* the endpoint NAKs until the packet is taken */
            }
            if (v & EP_VTTX) { ep_clear(1, EP_VTTX); ep1_busy = 0; }
        } else {
            ep_clear(ep, EP_VTRX | EP_VTTX);
        }
    }
    if (rx_held && usb_midi_rx_room() >= 16) {   /* a full packet fits: take it, re-arm */
        unsigned n = (BD_RX(1) >> 16) & 0x3FF;
        for (unsigned i = 0; i + 3 < n; i += 4) {
            uint32_t p = REG(USB_PMA + BUF_EP1_RX + i);
            if (p & 15) usb_midi_rx(p);
        }
        rx_held = 0;
        ep_stat(1, EP_STATRX, EP_RX_VALID);
    }
    if (configured) ep1_flush();
}

/* Free event slots in the user's receive queue. Default: always room (the bootloader handles each packet at once). */
__attribute__((weak)) int usb_midi_rx_room(void) { return 16; }
