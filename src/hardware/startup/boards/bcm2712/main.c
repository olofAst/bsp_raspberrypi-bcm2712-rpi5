/*
 * Notice on Software Maturity and Quality
 *
 * The software included in this repository is classified under our Software Maturity Standard as Experimental Software - Software Quality and Maturity Level (SQML) 1.
 *
 * As defined in the QNX Development License Agreement, Experimental Software represents early-stage deliverables intended for evaluation or proof-of-concept purposes.
 *
 * SQML 1 indicates that this software is provided without one or more of the following:
 *     - Formal requirements
 *     - Formal design or architecture
 *     - Formal testing
 *     - Formal support
 *     - Formal documentation
 *     - Certifications of any type
 *     - End-of-Life or End-of-Support policy
 *
 * Additionally, this software is not monitored or scanned under our Cybersecurity Management Standard.
 *
 * No warranties, guarantees, or claims are offered at this SQML level.
 */

/*
 * Copyright (c) 2020,2022,2024-2025 BlackBerry Limited.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * This file may contain contributions from others, either as
 * contributors under the License or as licensors under other terms.
 * Please review this entire file for other proprietary rights or license
 * notices, as well as the QNX Development Suite License Guide at
 * http://licensing.qnx.com/license-guide/ for other information.
 * $
 */

#include <startup.h>
#include <arm/pl011.h>
#include <libfdt.h>
#include <aarch64/psci.h>
#include "hwinfo_private.h"
#include <drvr/hwinfo.h>
#include "mbox.h"
#include "bcm2712_startup.h"
#include "board.h"

/**
 * Go through a string and find the next space.
 * Optionally NUL-terminating the previous segment.
 * @param   str         string to look at
 * @param   end         where to store a pointer to the next segment
 * @param   terminate   whether or not to NUL-terminate the previous segment
 * @return  a pointer to the first non-space char in the previous segment.
 */
char *find_next_arg(char *str, char ** const end, const unsigned terminate) {
    while (*str == ' ') {
        ++str;
    }
    if (*str == '\0') {
        *end = str;
        return str;
    }

    char *next = str;
    while ((*next != ' ') && (*next != '\0')) {
        ++next;
    }

    if (*next != '\0') {
        if (terminate) {
            *next = '\0';
        }
        ++next;
    }
    *end = next;
    return str;
}

/**
 * GIC interrupt of the debug UART (UART10, 0x107d001000).
 * It moved between chip steppings: 153 on Pi 5 rev 1.0 (BCM2712 C1), 152 on
 * D0 boards (Pi 5 rev 1.1+, CM5, Pi 500). The device tree is used when it has
 * the node, otherwise the board revision decides.
 */
static unsigned bcm2712_uart10_irq(void)
{
    const uint32_t rev = get_board_revision();
    const uint32_t type = (rev >> 4) & 0xffU;
    unsigned irq = ((type > 0x17U) || ((type == 0x17U) && ((rev & 0xfU) >= 1U))) ? 152U : 153U;

    if (fdt != NULL) {
        int node = -1;
        for (;;) {
            int len;
            node = fdt_node_offset_by_compatible(fdt, node, "arm,pl011");
            if (node < 0) {
                break;
            }
            const fdt32_t * const reg = fdt_getprop(fdt, node, "reg", &len);
            if ((reg == NULL) || (len < (int)(2 * sizeof(fdt32_t)))) {
                continue;
            }
            if ((fdt32_to_cpu(reg[0]) != 0x7d001000U) && (fdt32_to_cpu(reg[1]) != 0x7d001000U)) {
                continue;
            }
            const fdt32_t * const intr = fdt_getprop(fdt, node, "interrupts", &len);
            if ((intr != NULL) && (len == (int)(3 * sizeof(fdt32_t)))) {
                const unsigned fdt_irq = fdt32_to_cpu(intr[1]) + 32U;
                if (fdt_irq != irq) {
                    kprintf("UART10 irq: board revision says %u, FDT says %u, using FDT\n", irq, fdt_irq);
                    irq = fdt_irq;
                }
            }
            break;
        }
    }
    return irq;
}

void cpu_tweak_cmdline(struct bootargs_entry *bap, const char * const name) {
    // Override this function if you want to adjust the command line arguments
    // for the given bootstrap exectuable name - see:
    // bootstrap_arg_adjust()
    // bootstrap_env_adjust()
    const static char *next_arg;

    if (strcmp(name, "startup") != 0) {
        /*
         * Environment for procnto, inherited by the boot script: lets the
         * script start the console driver on the right interrupt.
         */
        static char env[24];
        ksprintf(env, "UART10_IRQ=%u", bcm2712_uart10_irq());
        bootstrap_env_adjust(bap, NULL, env);
        return;
    }

    if (!next_arg) { // only do this once
        char *str = mbox_get_cmdline();

        if (str == NULL) {
            return;
        }

        // skip vpu-inserted arguments up to dash or double-space
        do {
            next_arg = find_next_arg(str, &str, 0);
            if (next_arg[0] == '\0') break;
            if (next_arg[0] == '-') break;
            if ((next_arg[0] == ' ') && (next_arg[1] == ' ')) break;
        } while (1);

        for (;;) {
            if (next_arg[0] == '\0') break;
            if ((next_arg[0] == '-') && (next_arg[1] == '-')) break;
            bootstrap_arg_adjust(bap, NULL, next_arg);
            next_arg = find_next_arg(str, &str, 1);
        }
    }
}

/**
 * Bring-up aid: print the RAM layout the firmware put in the device tree, to
 * compare with what bcm2712_init_raminfo() derives from the board revision.
 */
static void fdt_print_memory(void)
{
    int node = -1;

    if (fdt == NULL) {
        return;
    }
    for (;;) {
        int len, i;
        node = fdt_node_offset_by_prop_value(fdt, node, "device_type", "memory", sizeof("memory"));
        if (node < 0) {
            break;
        }
        const fdt32_t * const reg = fdt_getprop(fdt, node, "reg", &len);
        if (reg == NULL) {
            continue;
        }
        kprintf("FDT memory:");
        for (i = 0; i < (len / (int)sizeof(fdt32_t)); i++) {
            kprintf(" %x", fdt32_to_cpu(reg[i]));
        }
        kprintf("\n");
    }
}

/**
 * Bring-up aid: report whether an asynchronous external abort (SError) is
 * pending. Aborts are masked while startup runs, so a bad access made here
 * only blows up later, as a SIGBUS in procnto the moment it unmasks them.
 */
static void serror_check(const char * const where)
{
    static unsigned reported;
    const uint32_t isr = aa64_sr_rd32(isr_el1);

    if ((isr & (1U << 8)) != 0U) {
        if (!reported) {
            kprintf("*** SError pending after: %s (ISR_EL1=%x)\n", where, isr);
            reported = 1;
        }
    }
    else if (debug_flag > 1) {
        kprintf("no SError after %s\n", where);
    }
}

/**
 * Locate the flattened device tree handed over by the firmware.
 * The FDT is only used for optional information (SoC stepping, MAC address
 * fallback); everything essential comes from the VideoCore mailbox, so a
 * missing or implausible pointer is not fatal.
 */
static void bcm2712_fdt_init(void)
{
    const paddr_t paddr = (paddr_t)boot_regs[0];

    if ((paddr == 0) || ((paddr & 0x3U) != 0) || (paddr >= GIG(4UL))) {
        kprintf("No valid FDT address in x0 (%P), continuing without FDT\n", paddr);
        return;
    }
    fdt_init(paddr);
    if (fdt == NULL) {
        kprintf("No FDT found at %P, continuing without FDT\n", paddr);
    }
    else if (debug_flag > 1) {
        kprintf("FDT at %P, size 0x%x\n", paddr, fdt_size);
    }
}

int main(const int argc, char ** const argv)
{
    int opt;
    uint32_t options = 0;
    uint32_t wdt_timeout = WDT_USE_DEFAULT;
    uint32_t board_rev;

    const struct debug_device debug_devices[] = {

        {   .name = "pl011",
            .defaults[DEBUG_DEV_CONSOLE] = "107d001000^0.115200.44236800", /* uart 10*/
            .init = init_pl011,
            .put = put_pl011,
            .callouts[DEBUG_DISPLAY_CHAR] = &display_char_pl011,
            .callouts[DEBUG_POLL_KEY] = &poll_key_pl011,
            .callouts[DEBUG_BREAK_DETECT] = &break_detect_pl011,
        },
    };

    // Reboot mechanism
    const struct callout_slot callouts[] = {
        {
            .offset  = offsetof(struct callout_entry, reboot),
            .callout = &reboot_bcm2712
        },
    };

    add_callout_array(callouts, sizeof callouts);

    /* Initialize the default debug interface for now. */
    select_debug(&debug_devices[0], sizeof(debug_devices[0]));
    kprintf(".....\n");
    serror_check("entry");
    while ((opt = getopt(argc, argv, COMMON_OPTIONS_STRING "W:")) != -1) {
        switch (opt) {
            case 'W':
                options |= WDT_ENABLE;
                if (optarg) {
                    uint32_t timeout = (uint32_t) strtoul(optarg, &optarg, 0);
                    if (timeout != 0U) {
                        wdt_timeout = timeout;
                    }

                }
                break;
            default:
                handle_common_option(opt);
                break;
        }
    }

    if (options & WDT_ENABLE) {
        /*
         * Enable WDT
        */
        bcm2712_wdt_enable(wdt_timeout);
    }

    /* Re-initialize in case the "-D" option was specified. */
    select_debug(debug_devices, sizeof(debug_devices));

    /*
     * The VPU firmware passes the address of the device tree blob in x0.
     * SDP 7.1 has no "-u reg" startup option, so pick it up here.
     */
    bcm2712_fdt_init();
    serror_check("fdt_init");
    fdt_print_memory();

    cpu_freq = mbox_get_clock_rate(MBOX_CLK_ARM);
    cycles_freq = cpu_freq;
    timer_freq = 0;

    bcm2712_init_raminfo();

    /*
     * Publish the device tree as "fdt" in the asinfo section and keep its
     * memory out of the allocator. The GPIO utilities read it to tell the
     * BCM2712 steppings apart; without it they assume the C1 register layout,
     * and on a D0 board that raises an SError which takes the system down.
     */
    fdt_asinfo();
    if (fdt != NULL) {
        const uint32_t rev = get_board_revision();
        const uint32_t type = (rev >> 4) & 0xffU;
        const int rev_d0 = (type > 0x17U) || ((type == 0x17U) && ((rev & 0xfU) >= 1U));
        const int fdt_d0 = fdt_node_offset_by_compatible(fdt, -1, "brcm,bcm2712d0-pinctrl") >= 0;
        if (rev_d0 && !fdt_d0) {
            kprintf("WARNING: board revision %x has the BCM2712 D0 stepping but the device tree does not say so.\n"
                    "         Copy overlays/bcm2712d0.dtbo to the boot partition: gpio-bcm and gpio-aon-bcm\n"
                    "         go by the device tree and will crash the system with the wrong layout.\n", rev);
        }
    }
    serror_check("init_raminfo (mailbox)");

    /*
     * Remove RAM used by modules in the image
     */
    alloc_ram(shdr->ram_paddr, shdr->ram_size, 1);

    /*
     * The Pi 5 firmware (TF-A armstub) always provides PSCI through SMC,
     * which is the startup library default. The SDP 7.1 fdt_psci_configure()
     * only understands the legacy "arm,psci" binding, so it is not used here.
     */
    psci_call = &psci_smc;

    init_smp();
    serror_check("init_smp");

    if (debug_flag > 3) {
        uint32_t i;

        kprintf("%u CPUs @ %uMHz\n", lsp.syspage.p->num_cpu, cpu_freq / 1000000U);
        kprintf("Temps %d\n", mbox_get_temperature(0U));
        //0=rsvd 1=core 2=sdram_c 3=sdram_p 4=sdram_i
        kprintf("Volts");
        for (i = 1U; i <= 4U; i++) {
            kprintf(" %u=%u", i, mbox_get_voltage(i));
        }
        kprintf("\n");
        kprintf("Clock");
        // 0=rsvd 1=EMMC1 2=UART 3=ARM 4=CORE 5=V3D 6=H264 7=ISP 8=SDRAM 9=PIXEL 10=PWM 12=EMMC2
        for (i = 1U; i <= 14U; i++) {
            const uint32_t clk = mbox_get_clock_rate(i);
            if (clk) {
                kprintf(" %u=%uMHz", i, clk / 1000000U);
            }
        }
        kprintf("\n");
        kprintf("Power");
        // 0=SD-Card 1=UART0 2=UART1 3=USB-HCD 4=I2C0 5=I2C1 6=I2C2 7=SPI 8=CCP2TX
        for (i = 0U; i <= 8U; i++) {
            kprintf(" %u=%u", i, mbox_get_power_state(i));
        }
        kprintf("\n");
    }

    if (shdr->flags1 & STARTUP_HDR_FLAGS1_VIRTUAL) {
        init_mmu();
    }

    init_pcie_ext_msi_controller();
    serror_check("init_pcie_ext_msi_controller (MIP1)");

    init_intrinfo();
    serror_check("init_intrinfo (GIC)");

    init_qtime();
    serror_check("init_qtime");

    init_cacheattr();

    init_cpuinfo();
    serror_check("init_cpuinfo");

    init_hwinfo();
    serror_check("init_hwinfo");

    board_rev = get_board_revision();
    add_typed_string(_CS_MACHINE, get_board_name(board_rev));
    add_typed_string(_CS_HW_PROVIDER, get_mfr_name(board_rev));
    add_typed_string(_CS_ARCHITECTURE, get_soc_name(board_rev));
    add_typed_string(_CS_HW_SERIAL, get_board_serial());
    init_gpio_aon_bcm();
    serror_check("init_gpio_aon_bcm");
    /*
     * Load bootstrap executables in the image file system and Initialize
     * various syspage pointers. This must be the _last_ initialization done
     * before transferring control to the next program.
     */
    init_system_private();
    serror_check("init_system_private");

    print_syspage();

    return 0;
}
