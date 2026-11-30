/*
 * NetBSD kernel services the bwfm driver uses, for QNX io-pkt.
 */
#include "bwfm_qnx.h"
#include <fcntl.h>
#include <stdarg.h>
#include <sys/stat.h>
#include <time.h>

/* where firmware_open() looks; the driver's fwdir= option changes it */
char bwfm_fw_dir[128] = "/etc/firmware";

void
bwfm_delay(unsigned us)
{
	struct timespec ts = { us / 1000000U, (long)(us % 1000000U) * 1000L };

	if (us >= 2000)
		(void)nanosleep(&ts, NULL);
	else
		(void)nanospin(&ts);
}

/* workqueue */
int
workqueue_create(struct workqueue **wqp, const char *name,
    void (*func)(struct work *, void *), void *arg, int pri, int ipl, int flags)
{
	struct workqueue *wq = malloc(sizeof(*wq), M_DEVBUF, M_NOWAIT | M_ZERO);

	if (wq == NULL)
		return ENOMEM;
	SIMPLEQ_INIT(&wq->wq_list);
	wq->wq_func = func;
	wq->wq_arg = arg;
	*wqp = wq;
	return 0;
}

void
workqueue_destroy(struct workqueue *wq)
{
	free(wq, M_DEVBUF);
}

void
workqueue_enqueue(struct workqueue *wq, struct work *wk, void *ci)
{
	SIMPLEQ_INSERT_TAIL(&wq->wq_list, wk, wk_entry);
}

/* Run what was queued; called from the bus poll routine, never nested. */
void
bwfm_qnx_run_tasks(struct workqueue *wq)
{
	struct work *wk;

	if (wq == NULL)
		return;
	while ((wk = SIMPLEQ_FIRST(&wq->wq_list)) != NULL) {
		SIMPLEQ_REMOVE_HEAD(&wq->wq_list, wk_entry);
		wq->wq_func(wk, wq->wq_arg);
	}
}

struct bwfm_pool *
bwfm_pool_init(size_t size)
{
	struct bwfm_pool *p = malloc(sizeof(*p), M_DEVBUF, M_NOWAIT | M_ZERO);

	if (p != NULL)
		p->size = size;
	return p;
}

/* ssid= and psk= lines of the configuration file */
int bwfm_qnx_verbose;
char bwfm_conf_ssid[33];
char bwfm_conf_psk[65];

int
bwfm_read_conf(const char *path)
{
	char buf[512], *line, *next, *end;
	ssize_t n;
	int fd;

	fd = open(path, O_RDONLY);
	if (fd == -1)
		return errno;
	n = read(fd, buf, sizeof(buf) - 1);
	close(fd);
	if (n < 0)
		return EIO;
	buf[n] = '\0';

	for (line = buf; line != NULL && *line != '\0'; line = next) {
		next = strchr(line, '\n');
		if (next != NULL)
			*next++ = '\0';
		end = line + strlen(line);
		while (end > line && (end[-1] == '\r' || end[-1] == ' '))
			*--end = '\0';
		if (strncmp(line, "ssid=", 5) == 0)
			strlcpy(bwfm_conf_ssid, line + 5, sizeof(bwfm_conf_ssid));
		else if (strncmp(line, "psk=", 4) == 0)
			strlcpy(bwfm_conf_psk, line + 4, sizeof(bwfm_conf_psk));
	}
	return 0;
}

/* firmload */
struct bwfm_fw_handle {
	int	fd;
	off_t	size;
};

int
firmware_open(const char *drvname, const char *imgname, firmware_handle_t *fhp)
{
	struct bwfm_fw_handle *fh;
	struct stat st;
	char path[256];

	snprintf(path, sizeof(path), "%s/%s", bwfm_fw_dir, imgname);
	fh = malloc(sizeof(*fh), M_DEVBUF, M_NOWAIT | M_ZERO);
	if (fh == NULL)
		return ENOMEM;
	fh->fd = open(path, O_RDONLY);
	if (fh->fd == -1 || fstat(fh->fd, &st) == -1) {
		int err = errno;
		if (fh->fd != -1)
			close(fh->fd);
		free(fh, M_DEVBUF);
		return err ? err : ENOENT;
	}
	fh->size = st.st_size;
	*fhp = fh;
	return 0;
}

int
firmware_close(firmware_handle_t fh)
{
	close(fh->fd);
	free(fh, M_DEVBUF);
	return 0;
}

off_t
firmware_get_size(firmware_handle_t fh)
{
	return fh->size;
}

int
firmware_read(firmware_handle_t fh, off_t off, void *buf, size_t len)
{
	if (lseek(fh->fd, off, SEEK_SET) == -1)
		return errno;
	while (len > 0) {
		ssize_t n = read(fh->fd, buf, len);
		if (n <= 0)
			return (n == 0) ? EIO : errno;
		buf = (char *)buf + n;
		len -= n;
	}
	return 0;
}

char *
kmem_asprintf(const char *fmt, ...)
{
	char tmp[256], *p;
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
	va_end(ap);
	if (n < 0)
		return NULL;
	if (n >= (int)sizeof(tmp))
		n = sizeof(tmp) - 1;
	p = malloc(n + 1, M_DEVBUF, M_NOWAIT);
	if (p != NULL) {
		memcpy(p, tmp, n);
		p[n] = '\0';
	}
	return p;
}
