/*
 * btstack-spp - a shell over Bluetooth, on BTstack and QNX io-hci.
 *
 * The host stack is BTstack (BlueKitchen), on the HCI device io-hci
 * provides. It offers one service, the Serial Port Profile: a phone or PC
 * pairs, opens the serial port, and gets a command (by default a shell) on
 * a pseudo-terminal, the way qtalk or telnet would.
 *
 *     io-hci ...                     HCI device /dev/hcibt
 *     devc-pty                       pseudo-terminals
 *     btstack-spp [options] &
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 *
 * BTstack itself is not under that license: see its LICENSE file.
 */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include <sys/wait.h>
#ifdef __QNXNTO__
#include <unix.h>               /* openpty() */
#else
#include <pty.h>
#include <utmp.h>            /* login_tty() */
#endif

#include "btstack_config.h"
#include "bluetooth.h"
#include "btstack_chipset.h"
#include "btstack_debug.h"
#include "btstack_defines.h"
#include "btstack_event.h"
#include "btstack_memory.h"
#include "btstack_run_loop.h"
#include "btstack_util.h"
#include "gap.h"
#include "hci.h"
#include "hci_dump.h"
#include "l2cap.h"
#include "classic/rfcomm.h"
#include "classic/sdp_server.h"
#include "classic/sdp_util.h"
#include "classic/spp_server.h"
#include "btstack_tlv_posix.h"
#include "classic/btstack_link_key_db_tlv.h"
#include "btstack_run_loop_posix.h"
#include "btstack_signal.h"
#include "hci_dump_posix_fs.h"
#include "hci_transport_iohci.h"

#define SPP_SERVER_CHANNEL      1
#define SPP_CLASS_OF_DEVICE     0x000100        /* computer, uncategorised */
#define SPP_DEFAULT_NAME        "QNX Raspberry Pi 5"
#define SPP_DEFAULT_COMMAND     "/bin/sh"
/* /tmp is RAM on this image: pairings last until the next boot unless -k moves them */
#define SPP_DEFAULT_KEYS        "/tmp/btstack-spp.keys"

static const char *opt_device;                  /* NULL: /dev/hcibt */
static const char *opt_name = SPP_DEFAULT_NAME;
static const char *opt_command = SPP_DEFAULT_COMMAND;
static const char *opt_keys = SPP_DEFAULT_KEYS;
static const char *opt_pin;                     /* legacy pairing, off without one */
static bool opt_have_addr;
static bd_addr_t opt_addr;
static int opt_verbose;

static btstack_packet_callback_registration_t hci_event_registration;
static uint8_t spp_service_record[150];
static btstack_tlv_posix_t tlv_context;

/* The one session: an RFCOMM channel and the pseudo-terminal behind it */
static uint16_t rfcomm_cid;
static uint16_t rfcomm_mtu;
static int pty_fd = -1;
static pid_t pty_child = -1;
static btstack_data_source_t pty_ds;

static uint8_t to_peer[1024];                   /* read from the pty, to send */
static uint16_t to_peer_len;
static uint8_t to_pty[2048];                    /* received, not yet written */
static uint16_t to_pty_len, to_pty_done;

static void session_close(void);

static void pty_callbacks(void)
{
    uint16_t want = 0;

    /* Read only when the last block is gone; write only when one waits */
    if (to_peer_len == 0) {
        want |= DATA_SOURCE_CALLBACK_READ;
    }
    if (to_pty_done < to_pty_len) {
        want |= DATA_SOURCE_CALLBACK_WRITE;
    }
    btstack_run_loop_disable_data_source_callbacks(&pty_ds,
            DATA_SOURCE_CALLBACK_READ | DATA_SOURCE_CALLBACK_WRITE);
    btstack_run_loop_enable_data_source_callbacks(&pty_ds, want);
}

/* Write what the peer sent; one RFCOMM credit goes back per block taken */
static void pty_flush(void)
{
    while (to_pty_done < to_pty_len) {
        ssize_t n = write(pty_fd, to_pty + to_pty_done, to_pty_len - to_pty_done);

        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno != EAGAIN) {
                session_close();
            }
            return;
        }
        to_pty_done += (uint16_t)n;
    }
    to_pty_len = 0;
    to_pty_done = 0;
    rfcomm_grant_credits(rfcomm_cid, 1);
}

static void pty_process(btstack_data_source_t *ds, btstack_data_source_callback_type_t type)
{
    UNUSED(ds);
    if (pty_fd < 0) {
        return;
    }
    if (type == DATA_SOURCE_CALLBACK_WRITE) {
        pty_flush();
    } else if (type == DATA_SOURCE_CALLBACK_READ && to_peer_len == 0) {
        size_t room = rfcomm_mtu < sizeof(to_peer) ? rfcomm_mtu : sizeof(to_peer);
        ssize_t n = read(pty_fd, to_peer, room);

        if (n > 0) {
            to_peer_len = (uint16_t)n;
            rfcomm_request_can_send_now_event(rfcomm_cid);
        } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
            /* The command ended and closed its side */
            session_close();
            return;
        }
    }
    if (pty_fd >= 0) {
        pty_callbacks();
    }
}

static bool session_open(void)
{
    int slave;

    if (openpty(&pty_fd, &slave, NULL, NULL, NULL) != 0) {
        fprintf(stderr, "btstack-spp: no pseudo-terminal (is devc-pty running?): %s\n",
                strerror(errno));
        pty_fd = -1;
        return false;
    }
    pty_child = fork();
    if (pty_child < 0) {
        fprintf(stderr, "btstack-spp: fork: %s\n", strerror(errno));
        close(slave);
        close(pty_fd);
        pty_fd = -1;
        return false;
    }
    if (pty_child == 0) {
        close(pty_fd);
        /* A session of its own, with the pseudo-terminal as its terminal */
        if (login_tty(slave) != 0) {
            _exit(126);
        }
        execl("/bin/sh", "sh", "-c", opt_command, (char *)NULL);
        _exit(127);
    }
    close(slave);
    (void)fcntl(pty_fd, F_SETFL, fcntl(pty_fd, F_GETFL) | O_NONBLOCK);
    to_peer_len = 0;
    to_pty_len = 0;
    to_pty_done = 0;
    btstack_run_loop_set_data_source_fd(&pty_ds, pty_fd);
    btstack_run_loop_set_data_source_handler(&pty_ds, &pty_process);
    btstack_run_loop_add_data_source(&pty_ds);
    pty_callbacks();
    return true;
}

static void session_close(void)
{
    if (pty_fd >= 0) {
        btstack_run_loop_remove_data_source(&pty_ds);
        close(pty_fd);              /* the command gets SIGHUP */
        pty_fd = -1;
    }
    if (pty_child > 0) {
        (void)kill(pty_child, SIGHUP);
        (void)waitpid(pty_child, NULL, WNOHANG);
        pty_child = -1;
    }
    if (rfcomm_cid != 0) {
        uint16_t cid = rfcomm_cid;

        rfcomm_cid = 0;
        rfcomm_disconnect(cid);
    }
    gap_discoverable_control(1);
    gap_connectable_control(1);
}

static void packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    bd_addr_t addr;

    UNUSED(channel);
    if (packet_type == RFCOMM_DATA_PACKET) {
        /* One credit is out at a time, so the last block has been written */
        if (pty_fd >= 0 && to_pty_len == 0 && size <= sizeof(to_pty)) {
            memcpy(to_pty, packet, size);
            to_pty_len = size;
            to_pty_done = 0;
            pty_flush();
            if (pty_fd >= 0) {
                pty_callbacks();
            }
        }
        return;
    }
    if (packet_type != HCI_EVENT_PACKET) {
        return;
    }
    switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
        if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
            gap_local_bd_addr(addr);
            printf("btstack-spp: up as \"%s\", address %s, serial port on RFCOMM channel %d\n",
                   opt_name, bd_addr_to_str(addr), SPP_SERVER_CHANNEL);
            fflush(stdout);
        }
        break;
    case BTSTACK_EVENT_POWERON_FAILED:
        fprintf(stderr, "btstack-spp: the controller did not start (is io-hci running?)\n");
        exit(EXIT_FAILURE);
        break;
    case HCI_EVENT_PIN_CODE_REQUEST:
        /* Legacy pairing: only with a PIN given on the command line */
        hci_event_pin_code_request_get_bd_addr(packet, addr);
        if (opt_pin != NULL) {
            gap_pin_code_response(addr, opt_pin);
        } else {
            gap_pin_code_negative(addr);
        }
        break;
    case HCI_EVENT_USER_CONFIRMATION_REQUEST:
        /* Secure Simple Pairing; nobody is here to compare numbers */
        hci_event_user_confirmation_request_get_bd_addr(packet, addr);
        printf("btstack-spp: pairing with %s, confirming %06u\n", bd_addr_to_str(addr),
               (unsigned)hci_event_user_confirmation_request_get_numeric_value(packet));
        fflush(stdout);
        gap_ssp_confirmation_response(addr);
        break;
    case RFCOMM_EVENT_INCOMING_CONNECTION:
        if (rfcomm_cid != 0) {
            rfcomm_decline_connection(rfcomm_event_incoming_connection_get_rfcomm_cid(packet));
        } else {
            rfcomm_cid = rfcomm_event_incoming_connection_get_rfcomm_cid(packet);
            rfcomm_accept_connection(rfcomm_cid);
        }
        break;
    case RFCOMM_EVENT_CHANNEL_OPENED:
        if (rfcomm_event_channel_opened_get_status(packet) != ERROR_CODE_SUCCESS) {
            rfcomm_cid = 0;
            break;
        }
        rfcomm_cid = rfcomm_event_channel_opened_get_rfcomm_cid(packet);
        rfcomm_mtu = rfcomm_event_channel_opened_get_max_frame_size(packet);
        rfcomm_event_channel_opened_get_bd_addr(packet, addr);
        printf("btstack-spp: %s connected, starting \"%s\"\n", bd_addr_to_str(addr), opt_command);
        fflush(stdout);
        if (!session_open()) {
            session_close();
            break;
        }
        /* One session at a time */
        gap_discoverable_control(0);
        gap_connectable_control(0);
        break;
    case RFCOMM_EVENT_CAN_SEND_NOW:
        if (rfcomm_cid != 0 && to_peer_len > 0) {
            if (rfcomm_send(rfcomm_cid, to_peer, to_peer_len) == ERROR_CODE_SUCCESS) {
                to_peer_len = 0;
                if (pty_fd >= 0) {
                    pty_callbacks();
                }
            } else {
                rfcomm_request_can_send_now_event(rfcomm_cid);
            }
        }
        break;
    case RFCOMM_EVENT_CHANNEL_CLOSED:
        printf("btstack-spp: disconnected\n");
        fflush(stdout);
        rfcomm_cid = 0;
        session_close();
        break;
    default:
        break;
    }
}

/* Broadcom's Write BD_ADDR, for a chip that came up with its default address */
static void bcm_set_bd_addr_command(bd_addr_t addr, uint8_t *hci_cmd_buffer)
{
    hci_cmd_buffer[0] = 0x01;
    hci_cmd_buffer[1] = 0xfc;
    hci_cmd_buffer[2] = 0x06;
    reverse_bd_addr(addr, &hci_cmd_buffer[3]);
}

static const btstack_chipset_t chipset_bcm_addr_only = {
    .name = "BCM (address only)",
    .init = NULL,
    .next_command = NULL,               /* io-hci downloaded the firmware */
    .set_baudrate_command = NULL,       /* and set the baud rate */
    .set_bd_addr_command = &bcm_set_bd_addr_command,
};

static void on_sigint(void)
{
    session_close();
    hci_power_control(HCI_POWER_OFF);
    exit(EXIT_SUCCESS);
}

static void usage(void)
{
    fprintf(stderr,
            "btstack-spp [-d device] [-n name] [-a address] [-c command] [-k file] [-p pin] [-l file] [-v]\n"
            "  -d device   HCI device of io-hci (default /dev/hcibt)\n"
            "  -n name     Bluetooth name (default \"" SPP_DEFAULT_NAME "\")\n"
            "  -a address  Set the controller's address, aa:bb:cc:dd:ee:ff\n"
            "  -c command  Run this on each connection (default " SPP_DEFAULT_COMMAND ")\n"
            "  -k file     Keep the keys of paired devices in file (default " SPP_DEFAULT_KEYS ")\n"
            "  -p pin      Accept legacy pairing with this PIN\n"
            "  -l file     Write a packet log (BlueZ hcidump format) to file\n"
            "  -v          Log more\n");
}

int main(int argc, char *argv[])
{
    int opt;

    while ((opt = getopt(argc, argv, "d:n:a:c:k:p:l:v")) != -1) {
        switch (opt) {
        case 'd': opt_device = optarg; break;
        case 'n': opt_name = optarg; break;
        case 'c': opt_command = optarg; break;
        case 'k': opt_keys = optarg; break;
        case 'p': opt_pin = optarg; break;
        case 'v': opt_verbose++; break;
        case 'a':
            if (!sscanf_bd_addr(optarg, opt_addr)) {
                fprintf(stderr, "btstack-spp: \"%s\" is not an address\n", optarg);
                return EXIT_FAILURE;
            }
            opt_have_addr = true;
            break;
        case 'l':
            if (hci_dump_posix_fs_open(optarg, HCI_DUMP_BLUEZ) != 0) {
                fprintf(stderr, "btstack-spp: cannot write %s\n", optarg);
                return EXIT_FAILURE;
            }
            hci_dump_init(hci_dump_posix_fs_get_instance());
            break;
        default:
            usage();
            return EXIT_FAILURE;
        }
    }

    /* Children are the sessions' commands; nobody waits for their status */
    signal(SIGCHLD, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);

    btstack_memory_init();
    btstack_run_loop_init(btstack_run_loop_posix_get_instance());
    if (opt_verbose < 2) {
        hci_dump_enable_log_level(HCI_DUMP_LOG_LEVEL_INFO, opt_verbose);
        hci_dump_enable_log_level(HCI_DUMP_LOG_LEVEL_DEBUG, 0);
    }

    hci_init(hci_transport_iohci_instance(), opt_device);
    hci_set_link_key_db(btstack_link_key_db_tlv_get_instance(
            btstack_tlv_posix_init_instance(&tlv_context, opt_keys), &tlv_context));
    if (opt_have_addr) {
        hci_set_chipset(&chipset_bcm_addr_only);
        hci_set_bd_addr(opt_addr);
    }

    hci_event_registration.callback = &packet_handler;
    hci_add_event_handler(&hci_event_registration);

    l2cap_init();
    rfcomm_init();
    /* Credits by hand: a block is acknowledged once the pty has taken it */
    rfcomm_register_service_with_initial_credits(&packet_handler, SPP_SERVER_CHANNEL, 0xffff, 1);

    sdp_init();
    memset(spp_service_record, 0, sizeof(spp_service_record));
    spp_create_sdp_record(spp_service_record, sdp_create_service_record_handle(),
                          SPP_SERVER_CHANNEL, "Console");
    btstack_assert(de_get_len(spp_service_record) <= sizeof(spp_service_record));
    sdp_register_service(spp_service_record);

    gap_set_local_name(opt_name);
    gap_set_class_of_device(SPP_CLASS_OF_DEVICE);
    gap_ssp_set_io_capability(SSP_IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    gap_discoverable_control(1);
    gap_connectable_control(1);

    btstack_signal_register_callback(SIGINT, &on_sigint);
    btstack_signal_register_callback(SIGTERM, &on_sigint);

    hci_power_control(HCI_POWER_ON);
    btstack_run_loop_execute();
    return EXIT_SUCCESS;
}
