/* USB-MIDI 1.0 device on the STM32G0B1 USB DRD FS peripheral, polled. Shared by the v1.5 bootloader and app.
 * The user of this file defines the identity (usb_id) and the receive hook. */
#ifndef USB_MIDI_H
#define USB_MIDI_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t vid, pid, bcd;
    const char *manufacturer, *product, *serial;
} usb_id_t;
extern const usb_id_t usb_id;                       /* provided by the bootloader or the app */

void usb_midi_init(void);
void usb_midi_poll(int vbus);                       /* call often; vbus = PA8 level, drives the D+ pull-up */
int  usb_midi_configured(void);
int  usb_midi_send(uint32_t packet);                /* one 4-byte USB-MIDI event packet; 0 = queue full, dropped */
int  usb_midi_tx_room(void);                        /* free packets in the send queue */
uint16_t usb_midi_frame(void);                      /* USB frame number (SOF), 11 bits */
void usb_midi_rx(uint32_t packet);                  /* provided by the user: one received event packet */
int  usb_midi_rx_room(void);                        /* optional (weak): free slots; < 16 holds EP1 OUT at NAK */

#ifdef __cplusplus
}
#endif
#endif
