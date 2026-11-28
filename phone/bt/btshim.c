/*
 * btshim — bridges Apple's bluetoothd / BlueTool (iOS 26.5.2) to btd on the Xiaomi Mi 9T "davinci" (WCN3990 over UART).
 *
 * Why: on the UART transports (bt-transport-override=1, H4), bluetoothd never opens a tty for HCI. Its "POSIX" driver
 * opens a PF_SYSTEM socket, CTLIOCGINFO + connect() to a kernel control ("com.apple.uart.sk.bluetooth" by default,
 * Skywalk rings; or "com.apple.<name>" given by BT_HCI_TRANSPORT = plain read()/write() + termios by get/setsockopt
 * level SYSPROTO_CONTROL), and BlueTool's built-in "boot" opens the control "com.apple.uart.bluetooth" the same way.
 * Our XNU publishes no such control (AppleOnboardSerial does it on a real iPhone), and a user process cannot register
 * one. So btd 3 (root) serves the HCI H4 stream on a UNIX socket, and this library, inserted by the kernel
 * (kern.exec_inject, appended by btd 3) into bluetoothd and BlueTool, turns their kernel-control socket into a
 * connection to it:
 *   - ioctl(CTLIOCGINFO, "com.apple.uart...bluetooth") -> 0 with a private ctl_id, the fd is marked;
 *   - connect(sockaddr_ctl with that id) -> a UNIX stream socket connected to /private/var/run/btd-hci.sock, dup2'd
 *     onto the fd (read()/write() then go to btd);
 *   - getsockopt/setsockopt(level 2 = SYSPROTO_CONTROL) on a marked fd -> 0 (TIOCGETA gives back the last TIOCSETA);
 *   - access("/dev/cu.bluetooth" | "/dev/uart.bluetooth") -> 0 (bluetoothd's main only tests that one exists);
 *   - constructor: BT_DEVICE_ADDRESS (bluetoothd crashes with "No bluetooth on this device." without an address:
 *     no 'bluetooth' node in our ADT) and BT_HCI_TRANSPORT (keeps it off the Skywalk path), unless already set.
 * Every step is one "btshim: ..." line on stderr; launchd points it at /dev/null, which kernel 0048 copies to the
 * console as "|bluetoothd| ..." / "|BlueTool| ..." when both names are in boot-arg sweetnull.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/un.h>
#include <termios.h>
#include <unistd.h>

#define BTSHIM_SOCK "/private/var/run/btd-hci.sock"
#define BTSHIM_ADDRFILE "/private/var/run/btd-hci.addr"
#define BTSHIM_DEFADDR "02:50:49:58:45:4d" /* = mac-address-bluetooth0 of our ADT (tools/mkadt.py), MobileGestalt's */
#ifndef BTSHIM_TRANSPORT
#define BTSHIM_TRANSPORT "H4:POSIX:com.apple.uart.bluetooth,3000000"
#endif
#define BT_CTLIOCGINFO 0xC0644E03UL /* _IOWR('N', 3, struct ctl_info) */
#define BT_AF_SYSTEM 32
#define BT_SYSPROTO_CONTROL 2
#define BT_TIOCGETA 0x40487413UL
#define BT_TIOCSETA 0x80487414UL
#define BT_CTLID 0x0b7d0b7dU

struct bt_ctl_info {
	uint32_t ctl_id;
	char ctl_name[96];
};
struct bt_sockaddr_ctl {
	uint8_t sc_len;
	uint8_t sc_family;
	uint16_t ss_sysaddr;
	uint32_t sc_id;
	uint32_t sc_unit;
	uint32_t sc_reserved[5];
};

#define DYLD_INTERPOSE(_repl, _orig)                                                                                  \
	__attribute__((used)) static struct {                                                                          \
		const void *replacement;                                                                               \
		const void *replacee;                                                                                  \
	} _interpose_##_orig __attribute__((section("__DATA,__interpose"))) = { (const void *)(unsigned long)&_repl,    \
										 (const void *)(unsigned long)&_orig };

static uint8_t g_mark[1024]; /* fd -> 1 = CTLIOCGINFO on a bluetooth uart control, 2 = connected to btd */
static struct termios g_tio;
static int g_tio_set, g_n_access, g_n_sockopt;

static void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *fmt, ...)
{
	char b[300];
	int n = snprintf(b, sizeof(b), "btshim[%d %s]: ", getpid(), getprogname());
	va_list ap;
	va_start(ap, fmt);
	if (n > 0 && n < (int)sizeof(b))
		n += vsnprintf(b + n, sizeof(b) - (size_t)n, fmt, ap);
	va_end(ap);
	if (n < 0)
		return;
	if (n > (int)sizeof(b) - 2)
		n = (int)sizeof(b) - 2;
	b[n++] = '\n';
	(void)write(2, b, (size_t)n);
}

static int marked(int fd)
{
	return fd >= 0 && fd < (int)sizeof(g_mark) && g_mark[fd];
}

static int my_ioctl(int fd, unsigned long req, ...)
{
	va_list ap;
	va_start(ap, req);
	void *arg = va_arg(ap, void *);
	va_end(ap);
	if (req == BT_CTLIOCGINFO && arg) {
		struct bt_ctl_info *ci = arg;
		char nm[97];
		memcpy(nm, ci->ctl_name, 96);
		nm[96] = 0;
		if (strncmp(nm, "com.apple.uart.", 15) == 0 && strstr(nm, "bluetooth")) {
			ci->ctl_id = BT_CTLID;
			if (fd >= 0 && fd < (int)sizeof(g_mark))
				g_mark[fd] = 1;
			say("ioctl(CTLIOCGINFO, \"%s\") on fd %d -> 0 (control served by btd through %s)%s", nm, fd,
			    BTSHIM_SOCK, strstr(nm, ".sk.") ? " ; WARNING: Skywalk name, BT_HCI_TRANSPORT not taken" : "");
			return 0;
		}
	}
	return ioctl(fd, req, arg);
}
DYLD_INTERPOSE(my_ioctl, ioctl)

static int my_connect(int fd, const struct sockaddr *a, socklen_t l)
{
	if (a && l >= 8 && a->sa_family == BT_AF_SYSTEM && ((const struct bt_sockaddr_ctl *)a)->sc_id == BT_CTLID) {
		int s = socket(AF_UNIX, SOCK_STREAM, 0);
		if (s < 0) {
			int e = errno;
			say("connect: socket(AF_UNIX) -> errno %d (%s)", e, strerror(e));
			errno = e;
			return -1;
		}
		struct sockaddr_un u;
		memset(&u, 0, sizeof(u));
		u.sun_family = AF_UNIX;
		strncpy(u.sun_path, BTSHIM_SOCK, sizeof(u.sun_path) - 1);
		u.sun_len = (uint8_t)SUN_LEN(&u);
		int tries = 0, r;
		/* btd accepts within a few ms; if it is not listening yet (bluetoothd restarted before btd's stage 1 end)
		 * retry for 3 s, then fail (bluetoothd logs "connect(...) failed" and launchd restarts it 10 s later). */
		while ((r = connect(s, (struct sockaddr *)&u, (socklen_t)sizeof(u))) < 0 && (errno == ENOENT ||
		       errno == ECONNREFUSED) && tries++ < 30)
			usleep(100000);
		if (r < 0) {
			int e = errno;
			close(s);
			say("connect(fd %d) -> %s : errno %d (%s) after %d tries: btd not serving", fd, BTSHIM_SOCK, e,
			    strerror(e), tries);
			errno = e;
			return -1;
		}
		if (dup2(s, fd) < 0) {
			int e = errno;
			close(s);
			say("connect: dup2(%d -> %d) -> errno %d", s, fd, e);
			errno = e;
			return -1;
		}
		close(s);
		g_mark[fd] = 2;
		say("connect(fd %d, kernel control) -> 0 : connected to btd (%s, %d retries)", fd, BTSHIM_SOCK, tries);
		return 0;
	}
	return connect(fd, a, l);
}
DYLD_INTERPOSE(my_connect, connect)

static int my_getsockopt(int fd, int level, int opt, void *val, socklen_t *len)
{
	if (level == BT_SYSPROTO_CONTROL && marked(fd)) {
		if (val && len && *len) {
			if ((unsigned long)(unsigned)opt == BT_TIOCGETA && *len >= (socklen_t)sizeof(struct termios)) {
				if (!g_tio_set) {
					memset(&g_tio, 0, sizeof(g_tio));
					g_tio.c_cflag = CS8 | CREAD | CLOCAL | CRTSCTS;
					g_tio.c_ispeed = g_tio.c_ospeed = 3000000;
				}
				memcpy(val, &g_tio, sizeof(g_tio));
			} else {
				memset(val, 0, *len);
			}
		}
		if (g_n_sockopt++ < 8)
			say("getsockopt(fd %d, SYSPROTO_CONTROL, 0x%x) -> 0", fd, (unsigned)opt);
		return 0;
	}
	return getsockopt(fd, level, opt, val, len);
}
DYLD_INTERPOSE(my_getsockopt, getsockopt)

static int my_setsockopt(int fd, int level, int opt, const void *val, socklen_t len)
{
	if (level == BT_SYSPROTO_CONTROL && marked(fd)) {
		if ((unsigned long)(unsigned)opt == BT_TIOCSETA && val && len >= (socklen_t)sizeof(struct termios)) {
			memcpy(&g_tio, val, sizeof(g_tio));
			g_tio_set = 1;
			if (g_n_sockopt++ < 8)
				say("setsockopt(fd %d, TIOCSETA) -> 0 : cflag 0x%lx speed %lu (no effect: btd keeps the chip "
				    "at its own speed)", fd, (unsigned long)g_tio.c_cflag, (unsigned long)g_tio.c_ospeed);
		} else if (g_n_sockopt++ < 8) {
			say("setsockopt(fd %d, SYSPROTO_CONTROL, 0x%x, %u o) -> 0", fd, (unsigned)opt, (unsigned)len);
		}
		return 0;
	}
	return setsockopt(fd, level, opt, val, len);
}
DYLD_INTERPOSE(my_setsockopt, setsockopt)

static int my_access(const char *path, int mode)
{
	if (path && (strcmp(path, "/dev/cu.bluetooth") == 0 || strcmp(path, "/dev/uart.bluetooth") == 0)) {
		if (g_n_access++ < 4)
			say("access(\"%s\") -> 0 (served by btd)", path);
		return 0;
	}
	return access(path, mode);
}
DYLD_INTERPOSE(my_access, access)

static int my_close(int fd)
{
	if (fd >= 0 && fd < (int)sizeof(g_mark) && g_mark[fd]) {
		if (g_mark[fd] == 2)
			say("close(fd %d): connection to btd closed", fd);
		g_mark[fd] = 0;
	}
	return close(fd);
}
DYLD_INTERPOSE(my_close, close)

__attribute__((constructor)) static void btshim_init(void)
{
	char addr[24];
	const char *from = "already in the environment";
	if (!getenv("BT_DEVICE_ADDRESS")) {
		strcpy(addr, BTSHIM_DEFADDR);
		from = "default (ADT mac-address-bluetooth0)";
		int fd = open(BTSHIM_ADDRFILE, O_RDONLY);
		if (fd >= 0) {
			char b[24];
			ssize_t n = read(fd, b, 17);
			close(fd);
			if (n == 17 && b[2] == ':' && b[5] == ':' && b[14] == ':') {
				memcpy(addr, b, 17);
				addr[17] = 0;
				from = BTSHIM_ADDRFILE " (written by btd)";
			}
		}
		setenv("BT_DEVICE_ADDRESS", addr, 1);
	}
	if (!getenv("BT_HCI_TRANSPORT"))
		setenv("BT_HCI_TRANSPORT", BTSHIM_TRANSPORT, 1);
	say("btshim 3 loaded: BT_DEVICE_ADDRESS=%s (%s), BT_HCI_TRANSPORT=%s", getenv("BT_DEVICE_ADDRESS"), from,
	    getenv("BT_HCI_TRANSPORT"));
}
