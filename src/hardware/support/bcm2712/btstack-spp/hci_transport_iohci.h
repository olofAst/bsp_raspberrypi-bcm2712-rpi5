/*
 * BTstack HCI transport over QNX io-hci (/dev/hcibt).
 *
 * Licensed under the Apache License, Version 2.0 (the "License"). You
 * may not reproduce, modify or distribute this software except in
 * compliance with the License. You may obtain a copy of the License
 * at: http://www.apache.org/licenses/LICENSE-2.0
 */
#ifndef HCI_TRANSPORT_IOHCI_H
#define HCI_TRANSPORT_IOHCI_H

#include "hci_transport.h"

/* The transport; its config is the device path (const char *), NULL for /dev/hcibt */
const hci_transport_t *hci_transport_iohci_instance(void);

#endif
