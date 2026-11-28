/*
 * hot-growfs.c — grow a mounted, journaled HFS+ volume online to SIZE bytes with
 * fsctl(MOUNTPOINT, HFSIOC_RESIZE_VOLUME) (hfs_vnop_ioctl -> hfs_extendfs, Apple hfs-715).
 * Same call as the davinci kernel's built-in hot-growfs (xnu/patches-26/0194): this tool is
 * its bench on a real Apple HFS (macOS CI, .github/workflows/xnu.yml job hot-growfs) and the
 * userland form for a launchd job once there is room for it (cust overlay).
 *
 *   hot-growfs [SIZE [MOUNTPOINT]]      SIZE default 64000000000, MOUNTPOINT default /
 *
 * SIZE is rounded down to the volume's block size and, when the raw device answers
 * DKIOCGETBLOCKCOUNT, to the device (HOT_GROWFS_NOCLAMP=1: no device clamp, to see HFS
 * refuse it). Idempotent: exit 0 without any call when the volume is already that big.
 * STORAGE: lines on stdout and /dev/console (HOT_GROWFS_NOCONSOLE=1: stdout only).
 * Exit: 0 grown or nothing to do, 1 resize refused/failed, 2 not an HFS volume / bad args.
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mount.h>
#include <sys/param.h>
#include <time.h>
#include <unistd.h>

/* <sys/fsctl.h> and <sys/disk.h> are not in both SDKs (macOS lacks the first, iOS the second) */
int fsctl(const char *, unsigned long, void *, unsigned int);
#define DKIOCGETBLOCKSIZE       _IOR('d', 24, uint32_t)    /* sys/disk.h */
#define DKIOCGETBLOCKCOUNT      _IOR('d', 25, uint64_t)
#define HFSIOC_RESIZE_PROGRESS  _IOR('h', 1, u_int32_t)   /* hfs/core/hfs_fsctl.h */
#define HFSIOC_RESIZE_VOLUME    _IOW('h', 2, u_int64_t)

static const char *mp = "/";
static volatile int busy;

static void
say(const char *fmt, ...)
{
	char b[600];
	va_list ap;
	int n = snprintf(b, sizeof(b), "STORAGE: hot-growfs: ");
	va_start(ap, fmt);
	n += vsnprintf(b + n, sizeof(b) - (size_t)n - 1, fmt, ap);
	va_end(ap);
	if (n > (int)sizeof(b) - 2) {
		n = (int)sizeof(b) - 2;
	}
	b[n++] = '\n';
	b[n] = 0;
	fputs(b, stdout);
	fflush(stdout);
	if (!getenv("HOT_GROWFS_NOCONSOLE")) {
		int fd = open("/dev/console", O_WRONLY | O_NOCTTY);
		if (fd >= 0) {
			(void)write(fd, b, (size_t)n);
			close(fd);
		}
	}
}

static double
now(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (double)t.tv_sec + t.tv_nsec / 1e9;
}

static void *
progress(void *arg)
{
	double t0 = *(double *)arg;
	while (busy) {
		usleep(1000000);
		if (!busy) {
			break;
		}
		u_int32_t pct = 0;
		int r = fsctl(mp, HFSIOC_RESIZE_PROGRESS, &pct, 0);
		say("in progress, %.0f s (HFS resize progress %u%%, %d)", now() - t0, pct, r ? errno : 0);
	}
	return NULL;
}

static uint64_t
device_bytes(const char *from)
{
	char raw[MAXPATHLEN];
	const char *b = strrchr(from, '/');
	uint32_t bs = 0;
	uint64_t bc = 0;
	if (strncmp(from, "/dev/", 5) != 0 || b == NULL) {
		return 0;
	}
	snprintf(raw, sizeof(raw), "/dev/r%s", b + 1);
	int fd = open(raw, O_RDONLY);
	if (fd < 0) {
		fd = open(from, O_RDONLY);
	}
	if (fd < 0) {
		return 0;
	}
	if (ioctl(fd, DKIOCGETBLOCKSIZE, &bs) != 0 || ioctl(fd, DKIOCGETBLOCKCOUNT, &bc) != 0) {
		bs = 0;
	}
	close(fd);
	return (uint64_t)bs * bc;
}

int
main(int argc, char **argv)
{
	uint64_t target = 64000000000ULL, cur, dev, after;
	struct statfs sf;
	pthread_t th;
	double t0;
	int r, e;

	if (argc > 1) {
		char *end = NULL;
		target = strtoull(argv[1], &end, 0);
		if (end == argv[1] || *end || target == 0) {
			say("ERROR: bad SIZE \"%s\"", argv[1]);
			return 2;
		}
	}
	if (argc > 2) {
		mp = argv[2];
	}
	if (statfs(mp, &sf) != 0) {
		say("ERROR: statfs %s: %s", mp, strerror(errno));
		return 2;
	}
	if (strcmp(sf.f_fstypename, "hfs") != 0) {
		say("ERROR: %s is %s, not hfs: nothing done", mp, sf.f_fstypename);
		return 2;
	}
	cur = (uint64_t)sf.f_blocks * sf.f_bsize;
	dev = device_bytes(sf.f_mntfromname);
	target -= target % sf.f_bsize;
	if (dev && target > dev && !getenv("HOT_GROWFS_NOCLAMP")) {
		say("SIZE %llu past the device (%llu bytes): clamped", (unsigned long long)target, (unsigned long long)dev);
		target = dev - dev % sf.f_bsize;
	}
	if (cur >= target) {
		say("already grown: %s volume %llu bytes >= target %llu bytes, free %llu bytes: nothing to do", mp,
		    (unsigned long long)cur, (unsigned long long)target, (unsigned long long)sf.f_bavail * sf.f_bsize);
		return 0;
	}
	say("growing %s (%s) from %llu to %llu bytes (+%llu), device %llu bytes, free before %llu bytes", mp,
	    sf.f_mntfromname, (unsigned long long)cur, (unsigned long long)target, (unsigned long long)(target - cur),
	    (unsigned long long)dev, (unsigned long long)sf.f_bavail * sf.f_bsize);
	t0 = now();
	busy = 1;
	r = pthread_create(&th, NULL, progress, &t0);
	int rr = fsctl(mp, HFSIOC_RESIZE_VOLUME, &target, 0);
	e = errno;
	busy = 0;
	if (r == 0) {
		pthread_join(th, NULL);
	}
	if (statfs(mp, &sf) != 0) {
		say("ERROR: statfs after: %s", strerror(errno));
		return 1;
	}
	after = (uint64_t)sf.f_blocks * sf.f_bsize;
	if (rr != 0) {
		say("ERROR %d (%s) after %.1f s: volume %llu bytes, free %llu bytes", e, strerror(e), now() - t0,
		    (unsigned long long)after, (unsigned long long)sf.f_bavail * sf.f_bsize);
		return 1;
	}
	say("done in %.1f s: volume %llu -> %llu bytes, free now %llu bytes", now() - t0, (unsigned long long)cur,
	    (unsigned long long)after, (unsigned long long)sf.f_bavail * sf.f_bsize);
	return after == target ? 0 : 1;
}
