/*
 * What the NetBSD bwfm sources need from their kernel, for a user program.
 */
#ifndef FWCOMPAT_H
#define FWCOMPAT_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/queue.h>
#include <sys/param.h>
#include <arpa/inet.h>
#include <net/netbyte.h>

#ifndef __BIT
#define __BIT(n)            (1UL << (n))
#define __BITS(hi, lo)      ((~0UL << (lo)) & (~0UL >> (63 - (hi))))
#endif
#ifndef __packed
#define __packed            __attribute__((packed))
#endif
#ifndef __unused
#define __unused            __attribute__((unused))
#endif
/* aarch64le only; <net/netbyte.h> may have these as functions */
#undef htole32
#undef le32toh
#undef letoh32
#undef htole16
#undef le16toh
#undef letoh16
#define htole32(x)          ((uint32_t)(x))
#define le32toh(x)          ((uint32_t)(x))
#define letoh32(x)          ((uint32_t)(x))
#define htole16(x)          ((uint16_t)(x))
#define le16toh(x)          ((uint16_t)(x))
#define letoh16(x)          ((uint16_t)(x))
#define KM_SLEEP            0
#define kmem_alloc(n, f)    malloc(n)
#define kmem_zalloc(n, f)   calloc(1, n)
#define kmem_free(p, n)     free(p)
#define KASSERT(x)          do { if (!(x)) { printf("KASSERT %s line %d\n", #x, __LINE__); abort(); } } while (0)
#define delay(us)           fw_delay(us)
#define DEVNAME(sc)         "bwfm0"
extern int bwfm_debug;
#define DPRINTF(x)          do { if (bwfm_debug > 0) printf x; } while (0)
#define DPRINTFN(n, x)      do { if (bwfm_debug >= (n)) printf x; } while (0)
#ifndef roundup
#define roundup(x, y)       ((((x) + ((y) - 1)) / (y)) * (y))
#endif
#ifndef ulmin
#define ulmin(a, b)         ((a) < (b) ? (a) : (b))
#endif

void fw_delay(unsigned us);

/* Chip IDs (bwfmvar.h) */
#define BRCM_CC_43430_CHIP_ID		43430
#define BRCM_CC_4329_CHIP_ID		0x4329
#define BRCM_CC_4330_CHIP_ID		0x4330
#define BRCM_CC_4334_CHIP_ID		0x4334
#define BRCM_CC_43340_CHIP_ID		43340
#define BRCM_CC_43362_CHIP_ID		43362
#define BRCM_CC_4335_CHIP_ID		0x4335
#define BRCM_CC_4339_CHIP_ID		0x4339
#define BRCM_CC_43430_CHIP_ID		43430
#define BRCM_CC_4345_CHIP_ID		0x4345
#define BRCM_CC_43465_CHIP_ID		43465
#define BRCM_CC_4350_CHIP_ID		0x4350
#define BRCM_CC_43525_CHIP_ID		43525
#define BRCM_CC_4354_CHIP_ID		0x4354
#define BRCM_CC_4356_CHIP_ID		0x4356
#define BRCM_CC_43566_CHIP_ID		43566
#define BRCM_CC_43567_CHIP_ID		43567
#define BRCM_CC_43569_CHIP_ID		43569
#define BRCM_CC_43570_CHIP_ID		43570
#define BRCM_CC_4358_CHIP_ID		0x4358
#define BRCM_CC_4359_CHIP_ID		0x4359
#define BRCM_CC_43602_CHIP_ID		43602
#define BRCM_CC_4365_CHIP_ID		0x4365
#define BRCM_CC_4366_CHIP_ID		0x4366
#define BRCM_CC_43664_CHIP_ID		43664
#define BRCM_CC_4371_CHIP_ID		0x4371
#define CY_CC_4373_CHIP_ID		0x4373
#define CY_CC_43012_CHIP_ID		43012
#define BRCM_CC_43236_CHIP_ID		43236
#define BRCM_CC_43238_CHIP_ID		43238
#define BRCM_CC_4324_CHIP_ID		0x4324
#define BRCM_CC_43241_CHIP_ID		0x4324
#define BRCM_CC_43143_CHIP_ID		43143
#define BRCM_CC_43235_CHIP_ID		43235
#define BRCM_CC_43242_CHIP_ID		43242
#define BRCM_CC_4339_CHIP_ID		0x4339
#define BRCM_CC_43362_CHIP_ID		43362
#define BRCM_CC_43752_CHIP_ID		43752
#define BRCM_CC_4364_CHIP_ID		0x4364
#define BRCM_CC_4377_CHIP_ID		0x4377
#define BRCM_CC_4378_CHIP_ID		0x4378

struct bwfm_softc;

struct bwfm_core {
	uint16_t	 co_id;
	uint16_t	 co_rev;
	uint32_t	 co_base;
	uint32_t	 co_wrapbase;
	LIST_ENTRY(bwfm_core) co_link;
};

struct bwfm_chip {
	uint32_t	 ch_chip;
	uint32_t	 ch_chiprev;
	uint32_t	 ch_cc_caps;
	uint32_t	 ch_cc_caps_ext;
	uint32_t	 ch_pmucaps;
	uint32_t	 ch_pmurev;
	uint32_t	 ch_rambase;
	uint32_t	 ch_ramsize;
	uint32_t	 ch_srsize;
	char		 ch_name[8];
	LIST_HEAD(,bwfm_core) ch_list;
	int (*ch_core_isup)(struct bwfm_softc *, struct bwfm_core *);
	void (*ch_core_disable)(struct bwfm_softc *, struct bwfm_core *,
	    uint32_t prereset, uint32_t reset);
	void (*ch_core_reset)(struct bwfm_softc *, struct bwfm_core *,
	    uint32_t prereset, uint32_t reset, uint32_t postreset);
};

struct bwfm_buscore_ops {
	uint32_t (*bc_read)(struct bwfm_softc *, uint32_t);
	void (*bc_write)(struct bwfm_softc *, uint32_t, uint32_t);
	int (*bc_prepare)(struct bwfm_softc *);
	int (*bc_reset)(struct bwfm_softc *);
	int (*bc_setup)(struct bwfm_softc *);
	void (*bc_activate)(struct bwfm_softc *, const uint32_t);
};

struct bwfm_softc {
	struct bwfm_chip		 sc_chip;
	const struct bwfm_buscore_ops	*sc_buscore_ops;
};

#include "bwfmreg.h"

int	 bwfm_chip_attach(struct bwfm_softc *);
struct bwfm_core *bwfm_chip_get_core(struct bwfm_softc *, int);
struct bwfm_core *bwfm_chip_get_pmu(struct bwfm_softc *);
int	 bwfm_chip_ai_isup(struct bwfm_softc *, struct bwfm_core *);
void	 bwfm_chip_ai_disable(struct bwfm_softc *, struct bwfm_core *,
	     uint32_t, uint32_t);
void	 bwfm_chip_ai_reset(struct bwfm_softc *, struct bwfm_core *,
	     uint32_t, uint32_t, uint32_t);
void	 bwfm_chip_dmp_erom_scan(struct bwfm_softc *);
int	 bwfm_chip_dmp_get_regaddr(struct bwfm_softc *, uint32_t *,
	     uint32_t *, uint32_t *);
int	 bwfm_chip_set_active(struct bwfm_softc *, uint32_t);
void	 bwfm_chip_set_passive(struct bwfm_softc *);
int	 bwfm_chip_cr4_set_active(struct bwfm_softc *, const uint32_t);
void	 bwfm_chip_cr4_set_passive(struct bwfm_softc *);
int	 bwfm_chip_ca7_set_active(struct bwfm_softc *, const uint32_t);
void	 bwfm_chip_ca7_set_passive(struct bwfm_softc *);
int	 bwfm_chip_cm3_set_active(struct bwfm_softc *);
void	 bwfm_chip_cm3_set_passive(struct bwfm_softc *);
int	 bwfm_chip_sr_capable(struct bwfm_softc *);
void	 bwfm_chip_socram_ramsize(struct bwfm_softc *, struct bwfm_core *);
void	 bwfm_chip_sysmem_ramsize(struct bwfm_softc *, struct bwfm_core *);
void	 bwfm_chip_tcm_ramsize(struct bwfm_softc *, struct bwfm_core *);
void	 bwfm_chip_tcm_rambase(struct bwfm_softc *);

#endif
