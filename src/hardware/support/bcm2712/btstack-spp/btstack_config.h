/*
 * BTstack configuration for btstack-spp on QNX: Bluetooth Classic only,
 * enough for the Serial Port Profile.
 */
#ifndef BTSTACK_CONFIG_H
#define BTSTACK_CONFIG_H

/* The platform: POSIX files and time, malloc for the stack's pools */
#define HAVE_ASSERT
#define HAVE_MALLOC
#define HAVE_POSIX_FILE_IO
#define HAVE_POSIX_TIME

#define ENABLE_CLASSIC
#define ENABLE_LOG_ERROR
#define ENABLE_LOG_INFO
#define ENABLE_PRINTF_HEXDUMP

/* The controller's ACL packets are 1021 bytes; RFCOMM frames follow from that */
#define HCI_ACL_PAYLOAD_SIZE            (1021 + 4)
#define HCI_INCOMING_PRE_BUFFER_SIZE    14

/* Paired devices, kept in the file given with -k */
#define NVM_NUM_LINK_KEYS               16

#endif
