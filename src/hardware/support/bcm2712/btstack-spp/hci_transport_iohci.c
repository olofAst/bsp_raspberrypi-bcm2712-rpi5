/*
 * BTstack HCI transport over QNX io-hci (/dev/hcibt).
 *
 * io-hci owns the UART, the chip's power line, the firmware download and
 * the baud rate; what it hands out is a device that carries whole HCI
 * packets, each led by its H4 packet type. So there is no UART, chipset or
 * baud rate work here: packets go out in one write() each, and what comes
 * back is parsed as an H4 stream, which holds whether a read() returns one
 * packet, part of one or several.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "btstack_config.h"
#include "btstack_debug.h"
#include "btstack_run_loop.h"
#include "bluetooth.h"
#include "hci.h"
#include "hci_transport_iohci.h"

#define IOHCI_DEFAULT_DEVICE    "/dev/hcibt"

/* H4 packet type, then the largest of an ACL packet and an event */
#define IOHCI_PACKET_MAX        (1 + HCI_INCOMING_PACKET_BUFFER_SIZE)

static const char *iohci_device = IOHCI_DEFAULT_DEVICE;
static int iohci_fd = -1;
static btstack_data_source_t iohci_ds;
static void (*iohci_handler)(uint8_t packet_type, uint8_t *packet, uint16_t size);

/* Receiver: the stack wants room in front of a packet for its own headers */
static uint8_t iohci_rx_storage[HCI_INCOMING_PRE_BUFFER_SIZE + IOHCI_PACKET_MAX];
static uint8_t *const iohci_rx = &iohci_rx_storage[HCI_INCOMING_PRE_BUFFER_SIZE];
static uint32_t iohci_rx_len;
static uint32_t iohci_rx_skip;

static uint8_t iohci_tx[1 + HCI_OUTGOING_PACKET_BUFFER_SIZE];

static void iohci_dummy_handler(uint8_t packet_type, uint8_t *packet, uint16_t size)
{
    UNUSED(packet_type);
    UNUSED(packet);
    UNUSED(size);
}

/* The whole length of the packet being received, 0 until its header is in */
static uint32_t iohci_rx_packet_len(void)
{
    switch (iohci_rx[0]) {
    case HCI_EVENT_PACKET:
        return iohci_rx_len < 3 ? 0 : 3u + iohci_rx[2];
    case HCI_ACL_DATA_PACKET:
        return iohci_rx_len < 5 ? 0 : 5u + little_endian_read_16(iohci_rx, 3);
    case HCI_SCO_DATA_PACKET:
        return iohci_rx_len < 4 ? 0 : 4u + iohci_rx[3];
    default:
        return 0;
    }
}

static void iohci_rx_byte(uint8_t byte)
{
    uint32_t len;

    if (iohci_rx_skip > 0) {
        iohci_rx_skip--;
        return;
    }
    if (iohci_rx_len == 0 && byte != HCI_EVENT_PACKET && byte != HCI_ACL_DATA_PACKET &&
        byte != HCI_SCO_DATA_PACKET) {
        log_error("iohci: 0x%02x does not start a packet, dropped", byte);
        return;
    }
    iohci_rx[iohci_rx_len++] = byte;
    len = iohci_rx_packet_len();
    if (len == 0) {
        return;
    }
    if (len > IOHCI_PACKET_MAX) {
        log_error("iohci: packet of %u bytes dropped, room for %u", (unsigned)len,
                  (unsigned)IOHCI_PACKET_MAX);
        iohci_rx_skip = len - iohci_rx_len;
        iohci_rx_len = 0;
        return;
    }
    if (iohci_rx_len < len) {
        return;
    }
    iohci_rx_len = 0;
    iohci_handler(iohci_rx[0], &iohci_rx[1], (uint16_t)(len - 1));
}

static void iohci_process(btstack_data_source_t *ds, btstack_data_source_callback_type_t type)
{
    /* io-hci hands out at most 4096 bytes a read */
    static uint8_t chunk[4096];
    ssize_t n;

    UNUSED(ds);
    if (type != DATA_SOURCE_CALLBACK_READ || iohci_fd < 0) {
        return;
    }
    n = read(iohci_fd, chunk, sizeof(chunk));
    if (n < 0) {
        if (errno != EAGAIN && errno != EINTR) {
            log_error("iohci: read from %s: %s", iohci_device, strerror(errno));
        }
        return;
    }
    for (ssize_t i = 0; i < n; i++) {
        iohci_rx_byte(chunk[i]);
    }
}

static void iohci_init(const void *transport_config)
{
    if (transport_config != NULL) {
        iohci_device = transport_config;
    }
}

static int iohci_open(void)
{
    iohci_fd = open(iohci_device, O_RDWR);
    if (iohci_fd < 0) {
        log_error("iohci: open %s: %s", iohci_device, strerror(errno));
        return -1;
    }
    iohci_rx_len = 0;
    iohci_rx_skip = 0;
    btstack_run_loop_set_data_source_fd(&iohci_ds, iohci_fd);
    btstack_run_loop_set_data_source_handler(&iohci_ds, &iohci_process);
    btstack_run_loop_add_data_source(&iohci_ds);
    btstack_run_loop_enable_data_source_callbacks(&iohci_ds, DATA_SOURCE_CALLBACK_READ);
    return 0;
}

static int iohci_close(void)
{
    if (iohci_fd >= 0) {
        btstack_run_loop_remove_data_source(&iohci_ds);
        close(iohci_fd);
        iohci_fd = -1;
    }
    return 0;
}

static void iohci_register_packet_handler(void (*handler)(uint8_t packet_type, uint8_t *packet,
                                                          uint16_t size))
{
    iohci_handler = handler;
}

static int iohci_can_send_packet_now(uint8_t packet_type)
{
    UNUSED(packet_type);
    return iohci_fd >= 0;
}

static int iohci_send_packet(uint8_t packet_type, uint8_t *packet, int size)
{
    static const uint8_t sent[] = { HCI_EVENT_TRANSPORT_PACKET_SENT, 0 };
    ssize_t n;

    if (iohci_fd < 0 || size < 0 || (size_t)size > sizeof(iohci_tx) - 1) {
        return -1;
    }
    /* One write() is one packet to io-hci, its type first */
    iohci_tx[0] = packet_type;
    memcpy(&iohci_tx[1], packet, (size_t)size);
    do {
        n = write(iohci_fd, iohci_tx, (size_t)size + 1);
    } while (n < 0 && errno == EINTR);
    if (n != (ssize_t)size + 1) {
        log_error("iohci: write to %s: %s", iohci_device, n < 0 ? strerror(errno) : "short write");
        return -1;
    }
    iohci_handler(HCI_EVENT_PACKET, (uint8_t *)sent, sizeof(sent));
    return 0;
}

static const hci_transport_t hci_transport_iohci = {
    .name = "IOHCI",
    .init = &iohci_init,
    .open = &iohci_open,
    .close = &iohci_close,
    .register_packet_handler = &iohci_register_packet_handler,
    .can_send_packet_now = &iohci_can_send_packet_now,
    .send_packet = &iohci_send_packet,
    /* The baud rate and the SCO routing are io-hci's and the chip's */
    .set_baudrate = NULL,
    .reset_link = NULL,
    .set_sco_config = NULL,
};

const hci_transport_t *hci_transport_iohci_instance(void)
{
    if (iohci_handler == NULL) {
        iohci_handler = &iohci_dummy_handler;
    }
    return &hci_transport_iohci;
}
