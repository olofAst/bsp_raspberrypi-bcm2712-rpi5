/*
 * What NetBSD's bwfm driver expects from a current NetBSD kernel and
 * QNX io-pkt (a NetBSD 4 derivative) does not have, or has differently.
 */
#ifndef BWFM_QNX_H
#define BWFM_QNX_H

#include "bpfilter.h"		/* NBPFILTER: without it the bpf taps are compiled out */
#include <io-pkt/iopkt_driver.h>
#include <sys/param.h>
#include <sys/types.h>
#include <sys/systm.h>
#include <sys/queue.h>
#include <sys/mbuf.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/syslog.h>
#include <sys/io-pkt.h>
#include <sys/callout.h>
#include <sys/malloc.h>
#include <sys/device.h>
#include <device_qnx.h>

#include <net/bpf.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_types.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/netbyte.h>
#include <netinet/in.h>

#include <net80211/ieee80211_var.h>

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>

/* constant expressions, also where the system's __BITS() is not one */
#undef __BIT
#undef __BITS
#define __BIT(n)		(1U << (n))
#define __BITS(m, n)		((0xffffffffU << ((m) < (n) ? (m) : (n))) & \
				 (0xffffffffU >> (31 - ((m) > (n) ? (m) : (n)))))
#ifndef __packed
#define __packed		__attribute__((packed))
#endif
#ifndef __unused
#define __unused		__attribute__((unused))
#endif
#ifndef __arraycount
#define __arraycount(a)		(sizeof(a) / sizeof((a)[0]))
#endif
#ifndef uimin
#define uimin(a, b)		((u_int)(a) < (u_int)(b) ? (u_int)(a) : (u_int)(b))
#endif
#ifndef ulmin
#define ulmin(a, b)		((u_long)(a) < (u_long)(b) ? (u_long)(a) : (u_long)(b))
#endif
#ifndef PRIx32
#define PRIx32			"x"
#endif

/* aarch64le only */
#undef htole32
#undef le32toh
#undef letoh32
#undef htole16
#undef le16toh
#undef letoh16
#define htole32(x)		((uint32_t)(x))
#define le32toh(x)		((uint32_t)(x))
#define letoh32(x)		((uint32_t)(x))
#define htole16(x)		((uint16_t)(x))
#define le16toh(x)		((uint16_t)(x))
#define letoh16(x)		((uint16_t)(x))

/* kmem(9) */
#define KM_SLEEP		0
#define KM_NOSLEEP		1
#define kmem_alloc(n, f)	malloc((n), M_DEVBUF, M_NOWAIT)
#define kmem_zalloc(n, f)	malloc((n), M_DEVBUF, M_NOWAIT | M_ZERO)
#define kmem_free(p, n)		free((p), M_DEVBUF)

#ifndef KASSERT
#define KASSERT(x)		do { if (!(x)) panic("bwfm: KASSERT %s line %d", #x, __LINE__); } while (0)
#endif

/* autoconf(9) messages */
#define aprint_naive(...)		do { } while (0)
#define aprint_normal(...)		printf(__VA_ARGS__)
#define aprint_verbose(...)		do { } while (0)
#define aprint_error_dev(d, ...)	do { printf("%s: ", device_xname(d)); printf(__VA_ARGS__); } while (0)
#define aprint_normal_dev(d, ...)	do { printf("%s: ", device_xname(d)); printf(__VA_ARGS__); } while (0)
#define aprint_verbose_dev(d, ...)	do { } while (0)

typedef struct device *device_t;
#ifndef device_xname
#define device_xname(d)		((d)->dv_xname)
#endif
#ifndef device_private
#define device_private(d)	((void *)(d))
#endif

void bwfm_delay(unsigned us);
#undef delay
#define delay(us)		bwfm_delay(us)

/* interface statistics */
#define if_statinc(ifp, f)	((ifp)->f++)


#ifndef roundup
#define roundup(x, y)		((((x) + ((y) - 1)) / (y)) * (y))
#endif
#ifndef MIN
#define MIN(a, b)		((a) < (b) ? (a) : (b))
#endif

static __inline uint16_t le16dec(const void *p) { const uint8_t *b = p; return (uint16_t)(b[0] | (b[1] << 8)); }
static __inline uint32_t le32dec(const void *p) { const uint8_t *b = p; return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24); }

#ifndef IFM_IEEE80211_VHT
#define IFM_IEEE80211_VHT	IFM_AUTO
#define IFM_IEEE80211_11AC	IFM_IEEE80211_11A
#endif

/* channel and media flags this net80211 does not know (no 802.11n/ac state in the stack) */
#ifndef IEEE80211_CHAN_HT
#define IEEE80211_CHAN_HT	0
#endif
#ifndef IEEE80211_CHAN_VHT
#define IEEE80211_CHAN_VHT	0
#endif

/*
 * workqueue(9) and pool_cache(9), as far as bwfm uses them. io-pkt runs the
 * whole driver in the stack's context, so "the work queue" is a list that
 * the bus code drains from its poll routine (bwfm_qnx_run_tasks()).
 */
struct work {
	SIMPLEQ_ENTRY(work)	wk_entry;
};
struct workqueue {
	SIMPLEQ_HEAD(, work)	wq_list;
	void			(*wq_func)(struct work *, void *);
	void			*wq_arg;
};
#define PRI_NONE		0
int	workqueue_create(struct workqueue **, const char *,
	    void (*)(struct work *, void *), void *, int, int, int);
void	workqueue_destroy(struct workqueue *);
void	workqueue_enqueue(struct workqueue *, struct work *, void *);
void	bwfm_qnx_run_tasks(struct workqueue *);

struct bwfm_pool { size_t size; };
#define pool_cache		bwfm_pool
#define pool_cache_t		struct bwfm_pool *
struct bwfm_pool *bwfm_pool_init(size_t);
#define pool_cache_init(sz, a, b, c, n, d, ipl, e, f, g)	bwfm_pool_init(sz)
#define pool_cache_prime(p, n)		do { } while (0)
#define pool_cache_get(p, f)		malloc((p)->size, M_DEVBUF, M_NOWAIT | M_ZERO)
#define pool_cache_put(p, o)		free((o), M_DEVBUF)
#define pool_cache_destroy(p)		free((p), M_DEVBUF)

/* firmload(9): files are read from /etc/firmware */
typedef struct bwfm_fw_handle *firmware_handle_t;
extern char bwfm_fw_dir[128];

/*
 * Network to join, from the file the driver's conf= option names (bwfm_read_conf()).
 * With a passphrase the chip firmware's own supplicant does the WPA2-PSK handshake:
 * the SDP's wpa_supplicant has no driver for a net80211 interface.
 */
extern int bwfm_qnx_verbose;
extern char bwfm_conf_ssid[33];
extern char bwfm_conf_psk[65];
int	bwfm_read_conf(const char *);
int	firmware_open(const char *, const char *, firmware_handle_t *);
int	firmware_close(firmware_handle_t);
off_t	firmware_get_size(firmware_handle_t);
int	firmware_read(firmware_handle_t, off_t, void *, size_t);
#define firmware_malloc(n)	malloc((n), M_DEVBUF, M_NOWAIT)
#define firmware_free(p, n)	free((p), M_DEVBUF)
char	*kmem_asprintf(const char *, ...);
#define kmem_strfree(p)		free((p), M_DEVBUF)

#endif
