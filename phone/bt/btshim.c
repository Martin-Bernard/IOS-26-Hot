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
 *   - constructor: BT_HCI_TRANSPORT (keeps it off the Skywalk path), unless already set.
 *   - btshim 4, the BD address: bluetoothd crashes with "No bluetooth on this device." (brk #1) when its address
 *     (6 bytes at 0x100b40aa0 in bluetoothd 26.5.2) is all zeroes. BT_DEVICE_ADDRESS does NOT work on a release
 *     bluetoothd: main parses it with sscanf, then clears the 6 bytes right after (0x10011ffec/0x10011fff0, seen in
 *     bt3: "Local address from ENV:..." then "Not a valid MAC address (all 00s)"), and the ENV path skips the
 *     IORegistry lookup. So the constructor UNSETS BT_DEVICE_ADDRESS, and the IORegistry path is served here:
 *     IOServiceNameMatching("marconi-bt" | "bluetooth") is remembered, IOServiceGetMatchingService on that dictionary
 *     returns the registry root (a real object) when no such service exists, and IORegistryEntrySearchCFProperty /
 *     IORegistryEntryCreateCFProperty(that entry, "local-mac-address") return the 6 bytes of btd's address
 *     (/private/var/run/btd-hci.addr, else the ADT's mac-address-bluetooth0); other keys on it -> NULL (absent).
 *     bluetoothd then logs "Got local-mac-address: ..." and sets BT_DEVICE_ADDRESS itself.
 *   - btshim 5, the chip boot: in H4, bluetoothd's "Booting chipset" (0x1004009f4) sends the XPC message
 *     {kMsgId "RunBuiltinScript", kMsgArgs {script "boot"}} to com.apple.BlueTool through
 *     xpc_connection_send_message_with_reply_sync (0x1003239c0) and waits for {result, manufacturer, firmware}
 *     (reply handler 0x100400038: result 0 = booted; not a dictionary -> status 0xd5 "timed out booting the chip",
 *     power init 0x100581558 retries). BlueTool 26.5.2 has no override script outside internal installs
 *     (0x100014414), so it runs the iPhone12,3 builtin boot function of its firmwareList (BCM4378 PCIe): it prints
 *     "Device not open yet, use 'device' to open it." (getChipset 0x100045064 before any device) and never answers:
 *     its 30 s watchdog (0x100046abc) kills it, hence one BlueTool every ~31 s in bt4 and no transport ever opened.
 *     btd has already booted the WCN3990 (rampatch + NVM + HCI_Reset), so libbtshim 5 answers every message sent
 *     on a connection named "com.apple.BlueTool" itself: {result 0, manufacturer 'mura' (BlueTool's
 *     getManufacturer fourcc for Murata, 0x6d757261), firmware BCM4378B1_..._PCIE_Hei_OS_MUR_...bin} (sync and
 *     async variants interposed). bluetoothd then goes on to its power init, opens its HCI transport (H4 POSIX,
 *     com.apple.uart.bluetooth -> btd) and sends its HCI init.
 *   - btshim 6, seeing why bluetoothd ends: bt5 showed bluetoothd dying silently (no exception, no CRASH line)
 *     13-27 ms after its 21st HCI command, every 10 s; its os_log never reaches the console. libbtshim 6 interposes
 *     _os_log_impl / _os_log_error_impl / _os_log_fault_impl (format + decoded arguments + calling address in
 *     bluetoothd, 400 lines per process for the first 3 launches counted in /private/var/run/btshim-runs, then 40)
 *     and _exit / exit / abort_with_payload (code or reason, caller and 4 frames, static bluetoothd addresses).
 *   - btshim 7: abort() traced too (bt6 died in AssertFail -> abort after a VSC answered without its return
 *     parameters); os_log errors/faults get their own budget; btd 7 restarts the launch counter at every boot.
 *     The cause found by reading bluetoothd (Write_Default_Erroneous_Data_Reporting refused for a missing
 *     Supported_Commands bit) is fixed in btd 6.
 *   - btshim 8: the launch counter is only READ (btd 8 writes it: bluetoothd's sandbox cannot), so the first
 *     bluetoothd on the relay gets its 400 os_log lines again (bt7 read "launch 99").
 *   - btshim 9: os_log budget per format string (6 lines, 300 for states / power / stack / XPC / TCC / sessions /
 *     scanning) under 4000 information lines: bt8's 400 lines ran out before bluetoothd's stack started.
 *   - btshim 10, Settings (btd 10 inserts the library into Preferences too): bt9 showed Settings frozen on its main list
 *     right after the tap on Bluetooth. -[BTSDevicesController specifiers] (BluetoothSettings.bundle) asks
 *     [[NRPairedDeviceRegistry sharedInstance] isPaired] when MobileGestalt says watch-companion; NanoRegistry then
 *     waits for nanoregistryd in -[NRRegistryClient syncGrabRegistryWithReadBlock:] (dispatch_semaphore_wait FOREVER),
 *     and nanoregistryd is not in our launchd.plist (tools/sweet-root-tweaks.py SKIP_LABELS): the main thread never
 *     came back, so the pane never appeared and its CBCentralManager (main queue) never handled bluetoothd's
 *     ReadyForTCC: no TCC Done, session "Unknown". -[NRPairedDeviceRegistry initWithBoost:disconnected:] already calls
 *     syncGrabRegistryWithReadBlock:, so +sharedInstance itself never returns. In Preferences libbtshim 10 only:
 *     +[NRPairedDeviceRegistry sharedInstance] -> nil (so [nil isPaired] = NO), isPaired -> NO and getPairedDevices ->
 *     empty (no Apple Watch can be paired here), os_log is left alone, and the IOKit part above
 *     serves the absent "bluetooth" service so MobileBluetooth's BTSessionAttachWithQueue (IONameMatch marconi-bt /
 *     bluetooth, else error 9) attaches BluetoothManager (device scanning, classic devices in "Other Devices").
 *   - btshim 11, the grey Bluetooth switch (bt10: the pane opens, its switch stays grey and off, no device list): the
 *     switch is -[BTSDevicesController bluetoothEnabled:]: PSEnabled = [[BluetoothManager sharedInstance] available]
 *     (_available == 2), value = powerState == 2. -[BluetoothManager init] returns nil when -_attach fails, and -_attach
 *     fails because BTSessionAttachWithQueue (MobileBluetooth) finds no IOService "marconi-bt" / "bluetooth" (error 9):
 *     the IOKit interposition of libbtshim 10 never sees that lookup, since in the iOS 26 dyld cache MobileBluetooth
 *     reaches IOServiceNameMatching / IOServiceGetMatchingService through stub islands that branch straight to IOKit
 *     (adrp/add/br, no GOT: nothing dyld can interpose; bt10 shows no "|Preferences| IOService..." line, while
 *     backboardd and SpringBoard log "IONameMatch marconi-bt / bluetooth -> none" from the same function). In
 *     Preferences, libbtshim 11 replaces -[BluetoothManager _attach] (ObjC runtime): the original runs first; only when it
 *     fails, libbtshim does what BTSessionAttachWithQueue does after its IOKit test (0x60-byte session: name, first
 *     session callback, BluetoothManager, its queue; dispatch_after_f of the static _MBTAsyncAttach on the queue of
 *     _MBTGetAsyncAttachQueue), then _available = 1 like -_attach. The addresses of the 23F84 cache (MobileBluetooth
 *     195.7.1.2) are checked word by word against the running code first; any difference -> left as is (bt10).
 *     Logged too (Settings only): available / powerState changes, setDeviceScanningEnabled:, the number of devices
 *     discovered by the pane (never their names or addresses).
 *   - btshim 12, the Control Center button (bt11: Settings switch green, devices listed; the CC Bluetooth button is
 *     -[CCUIBluetoothModuleViewController _currentState] (ControlCenterUI) = [[BluetoothManager sharedInstance]
 *     bluetoothState], in SpringBoard, where the same failed -_attach leaves BluetoothManager nil). SpringBoard starts
 *     at ~9 s, before btd: the cust's /private/var/local/inject.conf (read by the kernel at ~6.6 s, after the cust
 *     overlay) adds "/private/var/local/lib/libbtsb.dylib SpringBoard", a byte copy of this library under another name
 *     (btd's own entry, "libbtshim ... bluetoothd BlueTool Preferences", is only appended at ~44 s and skips itself
 *     when "libbtshim" is already there). In SpringBoard: the -_attach completion of btshim 11, deferred until btd's
 *     relay has served a client (/private/var/run/btshim-runs >= 1) + 8 s, -_attach returning YES with _available 1
 *     meanwhile (what it does while MobileBluetooth's own delayed attach runs); os_log untouched, no served IOService;
 *     lines go to stderr AND to /private/var/local/btshim-SpringBoard.log (sweetnull has no room for SpringBoard).
 *     /private/var/local/btshim-nosb present -> nothing done in SpringBoard. Pairing path logged in Settings and
 *     SpringBoard: bluetoothState changes, setPowered:, connectDevice:(withServices:), acceptSSP:forDevice:,
 *     setDevicePairingEnabled:, cancelPairing and the names of BluetoothManager's notifications (never device names,
 *     addresses or codes).
 *   - btshim 13 (bt12: SpringBoard's session attached, powerState 2 and notifications there, but no line ever said
 *     what the Control Center button reads, since the CC drew no module: nothing called available / bluetoothState
 *     in SpringBoard): after each attach made here (Settings and SpringBoard), the state the button reads is PROBED on
 *     the main queue at +3, +15, +60 and +180 s: available, powerState, enabled, bluetoothState ("CC STATE" lines; in
 *     Settings the same probe gives the values of a green switch, to compare). In SpringBoard,
 *     -[CCUIBluetoothModuleViewController _currentState] is also logged (first calls and changes) once ControlCenterUI
 *     has the class: that line appears only when the CC really draws its Bluetooth module.
 * Every step is one "BT: shim[pid name]: ..." line on stderr; launchd points it at /dev/null, which kernel 0048 copies
 * to the console as "|bluetoothd| BT: shim..." / "|BlueTool| BT: shim..." when both names are in boot-arg sweetnull.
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
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/un.h>
#include <termios.h>
#include <unistd.h>
#include <mach/mach.h>
#include <pthread.h>
#include <dispatch/dispatch.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dlfcn.h>
#include <stdbool.h>
#include <mach-o/loader.h>
#include <objc/runtime.h>
#include <objc/message.h>

/* libxpc (prototypes of xpc/xpc.h and xpc/connection.h, C view: objects are opaque pointers) */
typedef void *btshim_xpc_t;
typedef void (^btshim_xpc_handler_t)(btshim_xpc_t);
struct _xpc_type_s;
extern const struct _xpc_type_s _xpc_type_dictionary;
extern const struct _xpc_type_s *xpc_get_type(btshim_xpc_t object);
extern btshim_xpc_t xpc_connection_send_message_with_reply_sync(btshim_xpc_t connection, btshim_xpc_t message);
extern void xpc_connection_send_message_with_reply(btshim_xpc_t connection, btshim_xpc_t message,
						   dispatch_queue_t replyq, btshim_xpc_handler_t handler);
extern const char *xpc_connection_get_name(btshim_xpc_t connection);
extern btshim_xpc_t xpc_dictionary_create(const char *const *keys, const btshim_xpc_t *values, size_t count);
extern const char *xpc_dictionary_get_string(btshim_xpc_t xdict, const char *key);
extern btshim_xpc_t xpc_dictionary_get_value(btshim_xpc_t xdict, const char *key);
extern void xpc_dictionary_set_int64(btshim_xpc_t xdict, const char *key, int64_t value);
extern void xpc_dictionary_set_string(btshim_xpc_t xdict, const char *key, const char *string);
extern void xpc_release(btshim_xpc_t object);

/* IOKit (no IOKit headers in the iPhoneOS SDK: prototypes of IOKitLib.h) */
typedef mach_port_t btshim_io_object_t;
extern CFMutableDictionaryRef IOServiceNameMatching(const char *name);
extern btshim_io_object_t IOServiceGetMatchingService(mach_port_t mainPort, CFDictionaryRef matching);
extern CFTypeRef IORegistryEntrySearchCFProperty(btshim_io_object_t entry, const char *plane, CFStringRef key,
						 CFAllocatorRef allocator, uint32_t options);
extern CFTypeRef IORegistryEntryCreateCFProperty(btshim_io_object_t entry, CFStringRef key, CFAllocatorRef allocator,
						 uint32_t options);
extern btshim_io_object_t IORegistryGetRootEntry(mach_port_t mainPort);
extern kern_return_t IOObjectRelease(btshim_io_object_t object);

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
static int g_pref; /* btshim 10: loaded into Preferences (Settings): os_log untouched, NanoRegistry answered */
static int g_sb;   /* btshim 12: loaded into SpringBoard (Control Center button): BluetoothManager only */
static int g_logfd = -1;
static unsigned long g_logn;
static struct termios g_tio;
static int g_tio_set, g_n_access, g_n_sockopt;

static void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *fmt, ...)
{
	char b[300];
	int n = snprintf(b, sizeof(b), "BT: shim[%d %s]: ", getpid(), getprogname());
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
	/* btshim 12: SpringBoard is not in sweetnull: its lines also go to a file (128 KB per boot at most) */
	if (g_logfd >= 0 && g_logn + (unsigned long)n <= 131072) {
		g_logn += (unsigned long)n;
		(void)write(g_logfd, b, (size_t)n);
	}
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

/* ---- btshim 4: BD address through the IORegistry path of bluetoothd's FindLocalMacAddress ---- */
static uint8_t g_addr[6];
static char g_addr_s[24];
static CFMutableDictionaryRef g_btdict;	/* last IOServiceNameMatching("marconi-bt" | "bluetooth") */
static char g_btname[16];
static btshim_io_object_t g_btsvc;	/* entry handed out for that matching (registry root) */
static int g_btsvc_refs, g_n_match, g_n_prop;

static int is_bt_service_name(const char *n)
{
	return n && (strcmp(n, "bluetooth") == 0 || strcmp(n, "marconi-bt") == 0);
}

static CFMutableDictionaryRef my_IOServiceNameMatching(const char *name)
{
	CFMutableDictionaryRef d = IOServiceNameMatching(name);
	if (is_bt_service_name(name)) {
		g_btdict = d;
		strncpy(g_btname, name, sizeof(g_btname) - 1);
		g_btname[sizeof(g_btname) - 1] = 0;
	}
	if (g_n_match++ < 12)
		say("IOServiceNameMatching(\"%s\")%s", name ? name : "(null)",
		    is_bt_service_name(name) ? " : bluetooth service, served by btshim if absent" : "");
	return d;
}
DYLD_INTERPOSE(my_IOServiceNameMatching, IOServiceNameMatching)

static btshim_io_object_t my_IOServiceGetMatchingService(mach_port_t port, CFDictionaryRef matching)
{
	int ours = matching && matching == (CFDictionaryRef)g_btdict;
	if (ours)
		g_btdict = NULL;
	btshim_io_object_t r = IOServiceGetMatchingService(port, matching); /* consumes the dictionary */
	if (!ours || g_sb) /* btshim 12: SpringBoard gets no served service (only -_attach is completed there) */
		return r;
	if (r) {
		say("IOServiceGetMatchingService(\"%s\") -> 0x%x : a real service exists, left as is", g_btname, r);
		return r;
	}
	r = IORegistryGetRootEntry(port);
	if (r) {
		g_btsvc = r;
		g_btsvc_refs++;
	}
	say("IOServiceGetMatchingService(\"%s\") -> 0x%x (registry root standing for the absent service ; "
	    "local-mac-address = %s)", g_btname, r, g_addr_s);
	return r;
}
DYLD_INTERPOSE(my_IOServiceGetMatchingService, IOServiceGetMatchingService)

static int key_is(CFStringRef key, char *buf, size_t bl)
{
	buf[0] = 0;
	if (!key || CFGetTypeID(key) != CFStringGetTypeID())
		return 0;
	return CFStringGetCString(key, buf, (CFIndex)bl, kCFStringEncodingUTF8) ? 1 : 0;
}

static CFTypeRef served_property(const char *fn, btshim_io_object_t entry, CFStringRef key)
{
	char k[64];
	key_is(key, k, sizeof(k));
	if (strcmp(k, "local-mac-address") == 0) {
		CFDataRef d = CFDataCreate(kCFAllocatorDefault, g_addr, 6);
		say("%s(0x%x, \"local-mac-address\") -> %s (6 bytes)", fn, entry, g_addr_s);
		return d;
	}
	if (g_n_prop++ < 12)
		say("%s(0x%x, \"%s\") -> NULL (property absent from the served bluetooth service)", fn, entry, k);
	return NULL;
}

static CFTypeRef my_IORegistryEntrySearchCFProperty(btshim_io_object_t entry, const char *plane, CFStringRef key,
						    CFAllocatorRef alloc, uint32_t options)
{
	if (g_btsvc && entry == g_btsvc && g_btsvc_refs > 0)
		return served_property("IORegistryEntrySearchCFProperty", entry, key);
	return IORegistryEntrySearchCFProperty(entry, plane, key, alloc, options);
}
DYLD_INTERPOSE(my_IORegistryEntrySearchCFProperty, IORegistryEntrySearchCFProperty)

static CFTypeRef my_IORegistryEntryCreateCFProperty(btshim_io_object_t entry, CFStringRef key, CFAllocatorRef alloc,
						    uint32_t options)
{
	if (g_btsvc && entry == g_btsvc && g_btsvc_refs > 0)
		return served_property("IORegistryEntryCreateCFProperty", entry, key);
	return IORegistryEntryCreateCFProperty(entry, key, alloc, options);
}
DYLD_INTERPOSE(my_IORegistryEntryCreateCFProperty, IORegistryEntryCreateCFProperty)

static kern_return_t my_IOObjectRelease(btshim_io_object_t o)
{
	if (g_btsvc && o == g_btsvc && g_btsvc_refs > 0 && --g_btsvc_refs == 0)
		g_btsvc = 0;
	return IOObjectRelease(o);
}
DYLD_INTERPOSE(my_IOObjectRelease, IOObjectRelease)

/* ---- btshim 5: BlueTool's chip boot answered here (btd has booted the WCN3990 already) ---- */
#define BTSHIM_BLUETOOL "com.apple.BlueTool"
#define BTSHIM_FW "BCM4378B1_23.5.549.4090_PCIE_Hei_OS_MUR_20260107.bin" /* /usr/share/firmware/bluetooth, iPhone12,3 */
#define BTSHIM_MANUF 0x6d757261LL /* 'mura': BlueTool getManufacturer() fourcc for a Murata module (0x100044754) */
static int g_n_bluetool;

static int is_bluetool(btshim_xpc_t c)
{
	const char *n = c ? xpc_connection_get_name(c) : NULL;
	return n && strcmp(n, BTSHIM_BLUETOOL) == 0;
}

static btshim_xpc_t bluetool_reply(btshim_xpc_t msg, const char *how)
{
	const char *id = NULL, *script = NULL;
	if (msg && xpc_get_type(msg) == &_xpc_type_dictionary) {
		id = xpc_dictionary_get_string(msg, "kMsgId");
		btshim_xpc_t a = xpc_dictionary_get_value(msg, "kMsgArgs");
		if (a && xpc_get_type(a) == &_xpc_type_dictionary)
			script = xpc_dictionary_get_string(a, "script");
	}
	btshim_xpc_t r = xpc_dictionary_create(NULL, NULL, 0);
	xpc_dictionary_set_int64(r, "result", 0);
	xpc_dictionary_set_int64(r, "manufacturer", BTSHIM_MANUF);
	xpc_dictionary_set_string(r, "firmware", BTSHIM_FW);
	if (g_n_bluetool++ < 16)
		say("BlueTool %s \"%s\" (%s) answered here: result 0, manufacturer mura, firmware %s", id ? id : "(no kMsgId)",
		    script ? script : "-", how, BTSHIM_FW);
	return r;
}

static btshim_xpc_t my_xpc_connection_send_message_with_reply_sync(btshim_xpc_t c, btshim_xpc_t msg)
{
	if (is_bluetool(c))
		return bluetool_reply(msg, "sync");
	return xpc_connection_send_message_with_reply_sync(c, msg);
}
DYLD_INTERPOSE(my_xpc_connection_send_message_with_reply_sync, xpc_connection_send_message_with_reply_sync)

static void my_xpc_connection_send_message_with_reply(btshim_xpc_t c, btshim_xpc_t msg, dispatch_queue_t q,
						      btshim_xpc_handler_t h)
{
	if (!is_bluetool(c) || !h) {
		xpc_connection_send_message_with_reply(c, msg, q, h);
		return;
	}
	btshim_xpc_t r = bluetool_reply(msg, "async");
	dispatch_async(q ? q : dispatch_get_global_queue(0, 0), ^{
		h(r);
		xpc_release(r);
	});
}
DYLD_INTERPOSE(my_xpc_connection_send_message_with_reply, xpc_connection_send_message_with_reply)

static int hexn(char c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

/* "aa:bb:cc:dd:ee:ff" -> 6 bytes, nonzero; 0 if malformed */
static int parse_addr(const char *t, uint8_t *o)
{
	unsigned nz = 0;
	for (int i = 0; i < 6; i++) {
		int h = hexn(t[3 * i]), l = hexn(t[3 * i + 1]);
		if (h < 0 || l < 0 || (i < 5 && t[3 * i + 2] != ':'))
			return 0;
		o[i] = (uint8_t)(h << 4 | l);
		nz |= o[i];
	}
	return nz != 0;
}

/* ---- btshim 6: what bluetoothd logs, and how it ends ---- */
/* declared here rather than through <os/log.h> / <mach-o/dyld.h> (they clash with the private xpc prototypes above) */
extern void _os_log_impl(void *dso, void *log, uint8_t type, const char *format, uint8_t *buf, uint32_t size);
extern void _os_log_error_impl(void *dso, void *log, uint8_t type, const char *format, uint8_t *buf, uint32_t size);
extern void _os_log_fault_impl(void *dso, void *log, uint8_t type, const char *format, uint8_t *buf, uint32_t size);
extern intptr_t _dyld_get_image_vmaddr_slide(uint32_t image_index);
extern void abort_with_payload(uint32_t reason_namespace, uint64_t reason_code, void *payload, uint32_t payload_size,
			       const char *reason_string, uint64_t reason_flags) __attribute__((noreturn));
#define BTSHIM_RUNS "/private/var/run/btshim-runs"
static int g_runs = 99;
static volatile int g_n_oslog;

static unsigned long long st_addr(const void *a)
{
	unsigned long long v = (unsigned long long)(uintptr_t)a & 0x0000000FFFFFFFFFULL;
	unsigned long long s = (unsigned long long)_dyld_get_image_vmaddr_slide(0);
	unsigned long long u = v - s;
	return (u >= 0x100000000ULL && u < 0x101000000ULL) ? u : v | 0x8000000000000000ULL;
}

static void frames(char *o, size_t ol, const void *fp0)
{
	size_t l = 0;
	o[0] = 0;
	pthread_t t = pthread_self();
	uintptr_t top = (uintptr_t)pthread_get_stackaddr_np(t), bot = top - pthread_get_stacksize_np(t);
	uintptr_t fp = (uintptr_t)fp0;
	for (int k = 0; k < 5 && l + 24 < ol; k++) {
		if (fp < bot || fp + 16 > top || (fp & 15))
			break;
		const void *lr = ((const void *const *)fp)[1];
		int w = snprintf(o + l, ol - l, " %llx", st_addr(lr));
		if (w <= 0)
			break;
		l += (size_t)w;
		fp = ((const uintptr_t *)fp)[0];
	}
}

static volatile int g_n_oslog_err;
/* btshim 9: bt8's bluetoothd stayed alive but its 400 information lines ran out 0.5 s after launch (50.865 s), before
 * the stack started: why it stayed in state "Unknown" for its XPC clients could not be read. Now each format string
 * has its own budget (6 lines; 300 for those about states, power, the stack, XPC, TCC, sessions, scanning), under a
 * total of 4000 information / 600 error lines for the first 3 launches (40 / 30 after), ~1 MB in the 4 MiB log ring. */
#define FMTN 2048
static const char *volatile g_fmt_p[FMTN];
static volatile unsigned short g_fmt_n[FMTN];
static int fmt_budget(const char *fmt)
{
	if (!fmt)
		return 1;
	static const char *const keys[] = { "tate", "ower", "tack", "XPC", "TCC", "ession", "can", "iscover", "Ignor",
					    "ttach", "nquiry", "ontroller", "ailed" };
	int imp = 0;
	for (unsigned k = 0; k < sizeof(keys) / sizeof(keys[0]) && !imp; k++)
		imp = strstr(fmt, keys[k]) != NULL;
	uintptr_t h = ((uintptr_t)fmt >> 1) * 2654435761u;
	for (unsigned k = 0; k < 32; k++) {
		unsigned i = (unsigned)((h + k) & (FMTN - 1));
		const char *cur = g_fmt_p[i];
		if (!cur && __sync_bool_compare_and_swap((const char **)&g_fmt_p[i], (const char *)0, fmt))
			cur = fmt;
		else
			cur = g_fmt_p[i];
		if (cur == fmt)
			return __sync_add_and_fetch(&g_fmt_n[i], 1) <= (imp ? 300 : 6);
	}
	return 0;
}

static void oslog_line(const char *lvl, const char *fmt, const uint8_t *buf, uint32_t size, const void *ra)
{
	/* btshim 7: errors and faults have their own budget; btshim 9: and every format string its own (fmt_budget) */
	if (!fmt_budget(fmt))
		return;
	if (lvl[0] == 'E' || lvl[0] == 'F') {
		if (__sync_add_and_fetch(&g_n_oslog_err, 1) > (g_runs <= 3 ? 600 : 30))
			return;
	} else {
		if (__sync_add_and_fetch(&g_n_oslog, 1) > (g_runs <= 3 ? 4000 : 40))
			return;
	}
	char a[160];
	size_t al = 0;
	a[0] = 0;
	if (buf && size >= 2) {
		unsigned cnt = buf[1];
		uint32_t o = 2;
		for (unsigned k = 0; k < cnt && k < 8 && o + 2 <= size && al + 72 < sizeof(a); k++) {
			uint8_t d = buf[o], sz = buf[o + 1];
			o += 2;
			if (o + sz > size)
				break;
			unsigned t = d >> 4;
			int w = 0;
			if ((t == 0 || t == 1 || t == 6) && sz >= 1 && sz <= 8) {
				uint64_t v = 0;
				memcpy(&v, buf + o, sz);
				long long sv = sz == 1 ? (long long)(int8_t)v : sz == 2 ? (long long)(int16_t)v : sz == 4 ? (long long)(int32_t)v : (long long)v;
				w = snprintf(a + al, sizeof(a) - al, " %lld", sv);
			} else if (t == 2 && sz == 8) {
				const char *str;
				memcpy(&str, buf + o, 8);
				w = snprintf(a + al, sizeof(a) - al, " \"%.60s\"", str ? str : "(null)");
			} else {
				w = snprintf(a + al, sizeof(a) - al, " <t%u:%u>", t, sz);
			}
			if (w > 0)
				al += (size_t)w;
			if (al >= sizeof(a))
				al = sizeof(a) - 1;
			o += sz;
		}
	}
	say("log %s @%llx: %.140s |%s", lvl, st_addr(ra), fmt ? fmt : "(null)", a);
}

static void my_os_log_impl(void *dso, void *log, uint8_t type, const char *format, uint8_t *buf, uint32_t size)
{
	if (!g_pref)
		oslog_line(type == 0x10 ? "E" : type == 0x11 ? "F" : type == 0x01 ? "i" : type == 0x02 ? "d" : "-", format, buf, size,
		   __builtin_return_address(0));
	_os_log_impl(dso, log, type, format, buf, size);
}
DYLD_INTERPOSE(my_os_log_impl, _os_log_impl)

static void my_os_log_error_impl(void *dso, void *log, uint8_t type, const char *format, uint8_t *buf,
				 uint32_t size)
{
	if (!g_pref)
		oslog_line("E", format, buf, size, __builtin_return_address(0));
	_os_log_error_impl(dso, log, type, format, buf, size);
}
DYLD_INTERPOSE(my_os_log_error_impl, _os_log_error_impl)

static void my_os_log_fault_impl(void *dso, void *log, uint8_t type, const char *format, uint8_t *buf,
				 uint32_t size)
{
	if (!g_pref)
		oslog_line("F", format, buf, size, __builtin_return_address(0));
	_os_log_fault_impl(dso, log, type, format, buf, size);
}
DYLD_INTERPOSE(my_os_log_fault_impl, _os_log_fault_impl)

static void my__exit(int code)
{
	char f[96];
	frames(f, sizeof(f), __builtin_frame_address(0));
	say("_exit(%d) called from %llx ; frames%s", code, st_addr(__builtin_return_address(0)), f);
	_exit(code);
}
DYLD_INTERPOSE(my__exit, _exit)

static void my_exit(int code)
{
	char f[96];
	frames(f, sizeof(f), __builtin_frame_address(0));
	say("exit(%d) called from %llx ; frames%s", code, st_addr(__builtin_return_address(0)), f);
	exit(code);
}
DYLD_INTERPOSE(my_exit, exit)

static void my_abort_with_payload(uint32_t ns, uint64_t code, void *payload, uint32_t psize, const char *why,
				  uint64_t flags)
{
	char f[96];
	frames(f, sizeof(f), __builtin_frame_address(0));
	say("abort_with_payload(ns %u, code 0x%llx, \"%.120s\") called from %llx ; frames%s", ns, (unsigned long long)code,
	    why ? why : "", st_addr(__builtin_return_address(0)), f);
	abort_with_payload(ns, code, payload, psize, why, flags);
}
DYLD_INTERPOSE(my_abort_with_payload, abort_with_payload)

/* btshim 7: abort() (bt6: bluetoothd's AssertFail 0x1000fb708 ends in abort, seen only as a kernel CRASH sig 6 line):
 * the caller and 5 frames, static bluetoothd addresses (0x1000fb750 = AssertFail, the next frame = the asserting parser) */
static void my_abort(void)
{
	char f[96];
	frames(f, sizeof(f), __builtin_frame_address(0));
	say("abort() called from %llx ; frames%s", st_addr(__builtin_return_address(0)), f);
	abort();
}
DYLD_INTERPOSE(my_abort, abort)

/* btshim 8: bluetoothd's sandbox cannot create or write /private/var/run/btshim-runs (bt7: open failed, "launch 99",
 * 40 os_log lines): btd 8 keeps it (number of relay clients so far, 0 when the relay starts), libbtshim only reads it.
 * Absent file (bluetoothd launched before the relay is ready): launch 1. */
static void count_runs(void)
{
	int fd = open(BTSHIM_RUNS, O_RDONLY);
	if (fd < 0) {
		g_runs = 1;
		return;
	}
	char b[16];
	ssize_t n = read(fd, b, sizeof(b) - 1);
	int v = 0;
	if (n > 0) {
		b[n] = 0;
		v = atoi(b);
	}
	close(fd);
	g_runs = v + 1;
}

/* ---- btshim 10: Settings (Preferences) -- NanoRegistry answered here (nanoregistryd absent) ---- */
static volatile int g_n_ispaired, g_n_getpaired, g_n_shared, g_nr_done;

/* +sharedInstance -> nil: its -init (initWithBoost:disconnected:) waits for nanoregistryd in syncGrabRegistryWithReadBlock: */
static id my_nr_sharedInstance(id self, SEL cmd)
{
	if (__sync_add_and_fetch(&g_n_shared, 1) <= 6)
		say("+[NRPairedDeviceRegistry sharedInstance] -> nil here (its init waits for the absent nanoregistryd forever)");
	return (id)0;
}

static bool my_nr_isPaired(id self, SEL cmd)
{
	if (__sync_add_and_fetch(&g_n_ispaired, 1) <= 6)
		say("-[NRPairedDeviceRegistry isPaired] -> NO here (nanoregistryd absent: Settings used to wait for it forever)");
	return false;
}

static id my_nr_getPairedDevices(id self, SEL cmd)
{
	if (__sync_add_and_fetch(&g_n_getpaired, 1) <= 6)
		say("-[NRPairedDeviceRegistry getPairedDevices] -> empty array here (nanoregistryd absent)");
	return ((id(*)(id, SEL))objc_msgSend)((id)objc_getClass("NSArray"), sel_registerName("array"));
}

static int nr_patch(const char *how)
{
	if (g_nr_done)
		return 1;
	Class c = objc_getClass("NRPairedDeviceRegistry");
	if (!c)
		return 0;
	Method m0 = class_getClassMethod(c, sel_registerName("sharedInstance"));
	Method m1 = class_getInstanceMethod(c, sel_registerName("isPaired"));
	Method m2 = class_getInstanceMethod(c, sel_registerName("getPairedDevices"));
	if (m0)
		method_setImplementation(m0, (IMP)my_nr_sharedInstance);
	if (m1)
		method_setImplementation(m1, (IMP)my_nr_isPaired);
	if (m2)
		method_setImplementation(m2, (IMP)my_nr_getPairedDevices);
	g_nr_done = 1;
	say("NanoRegistry answered here (%s): +sharedInstance %s, isPaired %s, getPairedDevices %s", how,
	    m0 ? "replaced" : "ABSENT", m1 ? "replaced" : "ABSENT", m2 ? "replaced" : "ABSENT");
	return 1;
}

extern void _dyld_register_func_for_add_image(void (*func)(const struct mach_header *mh, intptr_t vmaddr_slide));

/* ---- btshim 11: Settings -- BluetoothManager attached although MobileBluetooth's IOKit test fails (see the header) ----
 * Static addresses of the iOS 26.5.2 (23F84) iPhone12,3 dyld cache, read with ipsw (periph/bt/analyse-bt11). The whole
 * cache slides by one amount, so slide = runtime IMP of -[BluetoothManager _attach] - C_BM_ATTACH, and every other address
 * is checked against the instruction words seen in the cache before anything is used. */
#define C_BM_ATTACH 0x2481da298ULL	 /* -[BluetoothManager _attach]: ldr w8, [x0, #0x18] (_available) */
#define C_BM_CB_ADRP 0x2481da3acULL /* in -_attach: adrp x1 / add x1, #0xb30 = &_SessionCallbacks */
#define C_BM_CB 0x284ef1b30ULL	 /* _SessionCallbacks (BluetoothManager): its first pointer = session event callback */
#define C_MB_ATTACHQ 0x1db4a1fa4ULL /* BTSessionAttachWithQueue (MobileBluetooth, exported) */
#define C_MB_ERR9 0x1db4a200cULL	 /* mov w0, #9 (no marconi-bt / bluetooth IOService, or no "bluetooth" gestalt) */
#define C_MB_ASYNCREF 0x1db4a21c8ULL /* adrp x16 / add x16, #0x308 / paciza x16 = _MBTAsyncAttach for dispatch_after_f */
#define C_MB_ASYNC 0x1db4a2308ULL	 /* _MBTAsyncAttach (static) */
#define C_VA_MASK 0x7fffffffffULL

static IMP g_bm_attach_orig, g_bm_avail_orig, g_bm_power_orig, g_bm_scan_orig, g_bts_disc_orig;
static uintptr_t g_bm_slide;
static ptrdiff_t g_bm_off_avail = -1;
static int g_bm_ok = -1, g_bm_done, g_bts_done, g_bm_tries, g_bm_last_avail = -1, g_bm_last_power = -1;
static volatile int g_n_bmlog, g_n_disc;

static int code_is(uintptr_t a, const uint32_t *w, int n)
{
	for (int i = 0; i < n; i++)
		if (((const volatile uint32_t *)a)[i] != w[i])
			return 0;
	return 1;
}

/* 1 when every address used below matches the running cache, else 0 (logged once) */
static int bm_check(void)
{
	if (g_bm_ok >= 0)
		return g_bm_ok;
	g_bm_ok = 0;
	uintptr_t imp = (uintptr_t)g_bm_attach_orig & C_VA_MASK;
	uintptr_t s = imp - (uintptr_t)C_BM_ATTACH;
	void *q = dlsym(RTLD_DEFAULT, "BTSessionAttachWithQueue");
	static const uint32_t w_attach[] = { 0xb9401808, 0x34000068 };			/* ldr w8,[x0,#0x18] ; cbz w8 */
	static const uint32_t w_cb[] = { 0xf01e68a1, 0x912cc021, 0xaa1403e0, 0xaa1303e2 }; /* adrp x1 ; add x1 ; mov x0 ; mov x2 */
	static const uint32_t w_q[] = { 0xd503237f, 0xd10183ff, 0xa9025ff8 };		/* pacibsp ; sub sp,#0x60 ; stp x24,x23 */
	static const uint32_t w_e9[] = { 0x52800120 };					/* mov w0, #9 */
	static const uint32_t w_ref[] = { 0x90000010, 0x910c2210 };			/* adrp x16 ; add x16,#0x308 */
	/* then paciza x16 (0xdac123f0) in the IPSW cache, a nop (0xd503201f) once tools/de-pac-arm64e.py has run */
	static const uint32_t w_paciza[] = { 0xdac123f0 }, w_nop[] = { 0xd503201f };
	static const uint32_t w_as[] = { 0xd503237f, 0xd10283ff, 0xa90757f6, 0xa9084ff4 };	/* _MBTAsyncAttach prologue */
	const char *bad = NULL;
	if (!imp)
		bad = "no -[BluetoothManager _attach]";
	else if (!q || ((uintptr_t)q & C_VA_MASK) != (uintptr_t)C_MB_ATTACHQ + s)
		bad = "BTSessionAttachWithQueue not at the 23F84 place";
	else if (!code_is(imp, w_attach, 2))
		bad = "-_attach code differs";
	else if (!code_is((uintptr_t)C_BM_CB_ADRP + s, w_cb, 4))
		bad = "-_attach callbacks reference differs";
	else if (!code_is((uintptr_t)C_MB_ATTACHQ + s, w_q, 3) || !code_is((uintptr_t)C_MB_ERR9 + s, w_e9, 1))
		bad = "BTSessionAttachWithQueue code differs";
	else if (!code_is((uintptr_t)C_MB_ASYNCREF + s, w_ref, 2) ||
		 !(code_is((uintptr_t)C_MB_ASYNCREF + s + 8, w_paciza, 1) || code_is((uintptr_t)C_MB_ASYNCREF + s + 8, w_nop, 1)) ||
		 !code_is((uintptr_t)C_MB_ASYNC + s, w_as, 4))
		bad = "_MBTAsyncAttach differs";
	else if (g_bm_off_avail != 0x18)
		bad = "_available ivar not at 0x18";
	if (bad) {
		say("BluetoothManager: cache layout check FAILED (%s): -_attach left as is (bt10 behaviour)", bad);
		return 0;
	}
	g_bm_slide = s;
	g_bm_ok = 1;
	return 1;
}

/* what BTSessionAttachWithQueue (MobileBluetooth 0x1db4a2088..0x1db4a21e8) does once its IOKit test has passed */
static int bm_session_attach(const char *name, const void *const *callbacks, void *userdata, dispatch_queue_t queue,
			     int64_t delay_ns)
{
	uint8_t *s = calloc(1, 0x60);
	if (!s)
		return 1;
	*(char **)(s + 0x08) = strdup(name);
	*(const void **)(s + 0x10) = callbacks[0];
	*(void **)(s + 0x18) = userdata;
	dispatch_queue_t q = queue ? queue : dispatch_get_main_queue();
	*(dispatch_queue_t *)(s + 0x20) = q;
	dispatch_retain(q);
	/* _MBTGetAsyncAttachQueue: the session queue, or the QOS 0x19 global queue when it is the main queue */
	dispatch_queue_t aq = q == dispatch_get_main_queue() ? dispatch_get_global_queue(0x19, 0) : q;
	dispatch_function_t fn = (dispatch_function_t)((uintptr_t)C_MB_ASYNC + g_bm_slide);
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, delay_ns), aq, s, fn);
	return 0;
}

/* btshim 12: SpringBoard creates BluetoothManager long before bluetoothd is on the relay (~50 s): the session is attached
 * once btd's relay has served a client (/private/var/run/btshim-runs >= 1, kept by btd) and 8 s more have passed */
struct sb_pending {
	id self;
	const void *const *cb;
	dispatch_queue_t q;
	int waited, armed;
	char name[160];
};

static long g_boot_s = -1;

/* btd's relay clients so far this boot: -1 = no file yet, -2 = file left by an earlier boot (btd rewrites it at ~44 s) */
static int relay_clients(void)
{
	if (g_boot_s < 0) {
		struct timeval bt;
		size_t bl = sizeof(bt);
		g_boot_s = sysctlbyname("kern.boottime", &bt, &bl, NULL, 0) == 0 ? (long)bt.tv_sec : 0;
	}
	int fd = open(BTSHIM_RUNS, O_RDONLY);
	if (fd < 0)
		return -1;
	struct stat st;
	if (fstat(fd, &st) == 0 && (long)st.st_mtime < g_boot_s) {
		close(fd);
		return -2;
	}
	char b[16];
	ssize_t n = read(fd, b, sizeof(b) - 1);
	close(fd);
	if (n <= 0)
		return -1;
	b[n] = 0;
	return atoi(b);
}

static void sb_try_attach(void *ctx);
/* ---- btshim 13: the state the Control Center button reads, probed on the main queue after an attach made here ---- */
static volatile int g_probe_armed;
static void bm_probe(void *ctx)
{
	long step = (long)ctx; /* 0..3 -> +3, +15, +60, +180 s */
	static const int at[4] = { 3, 15, 60, 180 };
	Class c = objc_getClass("BluetoothManager");
	id bm = c ? ((id(*)(id, SEL))objc_msgSend)((id)c, sel_registerName("sharedInstance")) : nil;
	if (!bm) {
		say("CC STATE (%s, +%d s): [BluetoothManager sharedInstance] nil", g_sb ? "SpringBoard" : "Settings", at[step]);
	} else {
		SEL s_av = sel_registerName("available"), s_ps = sel_registerName("powerState"),
		    s_en = sel_registerName("enabled"), s_st = sel_registerName("bluetoothState");
		long av = class_getInstanceMethod(c, s_av) ? (((long (*)(id, SEL))objc_msgSend)(bm, s_av) & 1) : -1;
		long ps = class_getInstanceMethod(c, s_ps) ? (long)(int)((long (*)(id, SEL))objc_msgSend)(bm, s_ps) : -1;
		long en = class_getInstanceMethod(c, s_en) ? (((long (*)(id, SEL))objc_msgSend)(bm, s_en) & 1) : -1;
		long st = class_getInstanceMethod(c, s_st) ? (long)(int)((long (*)(id, SEL))objc_msgSend)(bm, s_st) : -1;
		int iv = g_bm_off_avail >= 0 ? *(int *)((char *)bm + g_bm_off_avail) : -1;
		say("CC STATE (%s, +%d s after the attach): BluetoothManager available %ld (_available %d), powerState %ld, "
		    "enabled %ld, bluetoothState %ld = what -[CCUIBluetoothModuleViewController _currentState] returns -> %s",
		    g_sb ? "SpringBoard" : "Settings", at[step], av, iv, ps, en, st,
		    av == 1 && ps == 2 ? "attached and powered (button expected ON)" :
		    av == 1 ? "attached, radio not reported on" : "NOT available (button greyed)");
	}
	if (step < 3)
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(at[step + 1] - at[step]) * 1000000000LL),
				 dispatch_get_main_queue(), (void *)(step + 1), bm_probe);
}
static void bm_probe_arm(void)
{
	if (__sync_lock_test_and_set(&g_probe_armed, 1))
		return;
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 3000000000LL), dispatch_get_main_queue(), (void *)0, bm_probe);
}

static void sb_try_attach(void *ctx)
{
	struct sb_pending *p = ctx;
	int n = relay_clients();
	if (n < 1 && p->waited < 240) {
		p->waited += 2;
		if (p->waited == 2 || p->waited % 30 == 0)
			say("-[BluetoothManager _attach] in SpringBoard: waiting for btd's relay to serve bluetoothd (%d s, "
			    "clients %d)", p->waited, n);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 2000000000LL), dispatch_get_global_queue(0x19, 0), p,
				 sb_try_attach);
		return;
	}
	if (!p->armed) {
		p->armed = 1;
		say("-[BluetoothManager _attach] in SpringBoard: relay clients %d after %d s: session attached in 8 s", n,
		    p->waited);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 8000000000LL), dispatch_get_global_queue(0x19, 0), p,
				 sb_try_attach);
		return;
	}
	int r = bm_session_attach(p->name, p->cb, (void *)p->self, p->q, 0);
	say("-[BluetoothManager _attach] in SpringBoard: session \"%s\" attached by libbtshim (deferred %d s) -> %s", p->name,
	    p->waited + 8, r ? "allocation FAILED" : "0, _available 2 once bluetoothd answers");
	if (!r)
		bm_probe_arm(); /* btshim 13 */
	free(p);
}

static bool my_bm_attach(id self, SEL cmd)
{
	bool r = ((bool (*)(id, SEL))g_bm_attach_orig)(self, cmd);
	int av = g_bm_off_avail >= 0 ? *(int *)((char *)self + g_bm_off_avail) : -1;
	if (r) {
		if (__sync_add_and_fetch(&g_n_bmlog, 1) <= 30)
			say("-[BluetoothManager _attach] -> YES by itself (_available %d): nothing to add", av);
		bm_probe_arm(); /* btshim 13 */
		return r;
	}
	if (!bm_check())
		return r;
	if (g_bm_tries >= 8) {
		if (g_bm_tries++ == 8)
			say("-[BluetoothManager _attach]: 8 attaches made here already, no more (left failing)");
		return r;
	}
	/* name as -_attach builds it: "<bundle id>-<pid>" */
	char bid[128], name[160];
	strcpy(bid, getprogname());
	CFBundleRef b = CFBundleGetMainBundle();
	CFStringRef bs = b ? CFBundleGetIdentifier(b) : NULL;
	if (bs)
		CFStringGetCString(bs, bid, sizeof(bid), kCFStringEncodingUTF8);
	snprintf(name, sizeof(name), "%s-%u", bid, (unsigned)getpid());
	dispatch_queue_t q = ((dispatch_queue_t(*)(id, SEL))objc_msgSend)((id)objc_getClass("BluetoothManager"),
									   sel_registerName("sharedInstanceQueue"));
	const void *const *cb = (const void *const *)((uintptr_t)C_BM_CB + g_bm_slide);
	if (g_sb && relay_clients() < 1) {
		struct sb_pending *p = calloc(1, sizeof(*p));
		if (!p)
			return r;
		g_bm_tries++;
		p->self = self, p->cb = cb, p->q = q ? q : dispatch_get_main_queue();
		dispatch_retain(p->q);
		strcpy(p->name, name);
		*(int *)((char *)self + g_bm_off_avail) = 1;
		say("-[BluetoothManager _attach]: BTSessionAttachWithQueue failed here (no marconi-bt / bluetooth IOService) "
		    "-> YES with _available 1, session \"%s\" deferred until btd's relay serves bluetoothd (attempt %d, queue %s)",
		    name, g_bm_tries, p->q == dispatch_get_main_queue() ? "main" : "other");
		sb_try_attach(p);
		return true;
	}
	int64_t delay = g_bm_tries ? (int64_t)(100000000LL << (g_bm_tries < 6 ? g_bm_tries : 6)) : 0; /* 0, 0.2 s .. 6.4 s */
	g_bm_tries++;
	if (bm_session_attach(name, cb, (void *)self, q, delay)) {
		say("-[BluetoothManager _attach]: session allocation failed");
		return r;
	}
	*(int *)((char *)self + g_bm_off_avail) = 1; /* what -_attach does after BTSessionAttachWithQueue returned 0 */
	bm_probe_arm(); /* btshim 13 */
	say("-[BluetoothManager _attach]: BTSessionAttachWithQueue failed here (no marconi-bt / bluetooth IOService ; "
	    "MobileBluetooth's IOKit calls bypass the interposition) -> session \"%s\" attached by libbtshim (attempt %d, "
	    "delay %lld ms, queue %s) ; _available 1, 2 once bluetoothd answers",
	    name, g_bm_tries, (long long)(delay / 1000000), q == dispatch_get_main_queue() ? "main" : "other");
	return true;
}

static long my_bm_available(id self, SEL cmd)
{
	long r = ((long (*)(id, SEL))g_bm_avail_orig)(self, cmd);
	int v = (int)(r & 1);
	if (v != g_bm_last_avail) {
		g_bm_last_avail = v;
		if (__sync_add_and_fetch(&g_n_bmlog, 1) <= 30)
			say("[BluetoothManager available] -> %s (Settings switch %s)", v ? "YES" : "NO",
			    v ? "enabled" : "greyed");
	}
	return r;
}

static long my_bm_powerState(id self, SEL cmd)
{
	long r = ((long (*)(id, SEL))g_bm_power_orig)(self, cmd);
	int v = (int)r;
	if (v != g_bm_last_power) {
		g_bm_last_power = v;
		if (__sync_add_and_fetch(&g_n_bmlog, 1) <= 30)
			say("[BluetoothManager powerState] -> %d (%s)", v,
			    v == 2 ? "on: switch green" : v == 1 ? "changing" : "off/unknown: switch off");
	}
	return r;
}

static void my_bm_setScan(id self, SEL cmd, long on)
{
	if (__sync_add_and_fetch(&g_n_bmlog, 1) <= 30)
		say("[BluetoothManager setDeviceScanningEnabled:%s] (classic discovery for \"Other Devices\")",
		    (on & 1) ? "YES" : "NO");
	((void (*)(id, SEL, long))g_bm_scan_orig)(self, cmd, on);
}

static void my_bts_discovered(id self, SEL cmd, id note)
{
	int n = __sync_add_and_fetch(&g_n_disc, 1);
	if (n <= 3 || n == 5 || n == 10 || n == 20 || n == 50 || n == 100 || n == 200)
		say("-[BTSDevicesController deviceDiscoveredHandler:] #%d (a device found by BluetoothManager ; names and "
		    "addresses not logged)", n);
	((void (*)(id, SEL, id))g_bts_disc_orig)(self, cmd, note);
}

static IMP imp_swap(Class c, const char *sel, IMP repl, int *ok)
{
	Method m = c ? class_getInstanceMethod(c, sel_registerName(sel)) : NULL;
	if (!m) {
		*ok = 0;
		return NULL;
	}
	return method_setImplementation(m, repl);
}

/* ---- btshim 12: the pairing path, logged (Settings and SpringBoard): method names, states, notification names,
 * never a device name, address or code. Each wrapper passes x0..x3 through and returns x0 (void / BOOL / long). ---- */
static IMP g_bm_state_orig, g_bm_setpow_orig, g_bm_conn_orig, g_bm_connsv_orig, g_bm_ssp_orig, g_bm_pairen_orig,
	g_bm_cancel_orig, g_bm_post_orig;
static long g_bm_last_state = -99;
static volatile int g_n_pair, g_n_post;

static long my_bm_bluetoothState(id self, SEL cmd)
{
	long r = ((long (*)(id, SEL))g_bm_state_orig)(self, cmd);
	if (r != g_bm_last_state) {
		g_bm_last_state = r;
		if (__sync_add_and_fetch(&g_n_pair, 1) <= 60)
			say("[BluetoothManager bluetoothState] -> %ld (Control Center button state ; available %d, powerState %d)",
			    r, g_bm_last_avail, g_bm_last_power);
	}
	return r;
}

static long my_bm_setPowered(id self, SEL cmd, long on)
{
	long r = ((long (*)(id, SEL, long))g_bm_setpow_orig)(self, cmd, on);
	if (__sync_add_and_fetch(&g_n_pair, 1) <= 60)
		say("[BluetoothManager setPowered:%s] -> %ld (a tap on a Bluetooth switch or button)", (on & 1) ? "YES" : "NO",
		    r & 0xff);
	return r;
}

static long my_bm_connectDevice(id self, SEL cmd, id dev)
{
	if (__sync_add_and_fetch(&g_n_pair, 1) <= 60)
		say("[BluetoothManager connectDevice:] (a tap on a device: connection / pairing asked ; device not named here)");
	return ((long (*)(id, SEL, id))g_bm_conn_orig)(self, cmd, dev);
}

static long my_bm_connectDeviceSv(id self, SEL cmd, id dev, long sv)
{
	if (__sync_add_and_fetch(&g_n_pair, 1) <= 60)
		say("[BluetoothManager connectDevice:withServices:0x%lx] (connection asked)", (unsigned long)(sv & 0xffffffff));
	return ((long (*)(id, SEL, id, long))g_bm_connsv_orig)(self, cmd, dev, sv);
}

static long my_bm_acceptSSP(id self, SEL cmd, long code, id dev)
{
	if (__sync_add_and_fetch(&g_n_pair, 1) <= 60)
		say("[BluetoothManager acceptSSP:%ld forDevice:] (Secure Simple Pairing answered: 0 = accepted)", code);
	return ((long (*)(id, SEL, long, id))g_bm_ssp_orig)(self, cmd, code, dev);
}

static long my_bm_setPairingEnabled(id self, SEL cmd, long on)
{
	if (__sync_add_and_fetch(&g_n_pair, 1) <= 60)
		say("[BluetoothManager setDevicePairingEnabled:%s] (pairing agent)", (on & 1) ? "YES" : "NO");
	return ((long (*)(id, SEL, long))g_bm_pairen_orig)(self, cmd, on);
}

static long my_bm_cancelPairing(id self, SEL cmd)
{
	if (__sync_add_and_fetch(&g_n_pair, 1) <= 60)
		say("[BluetoothManager cancelPairing]");
	return ((long (*)(id, SEL))g_bm_cancel_orig)(self, cmd);
}

static long my_bm_postNotification(id self, SEL cmd, id name)
{
	char n[96];
	n[0] = 0;
	if (name && ((bool (*)(id, SEL, Class))objc_msgSend)(name, sel_registerName("isKindOfClass:"),
							      (Class)objc_getClass("NSString")))
		CFStringGetCString((CFStringRef)name, n, sizeof(n), kCFStringEncodingUTF8);
	/* scanning floods BluetoothDeviceDiscoveredNotification: 3 of them, then only the others */
	static volatile int ndisc;
	int disc = strstr(n, "Discovered") != NULL;
	if ((!disc || __sync_add_and_fetch(&ndisc, 1) <= 3) && __sync_add_and_fetch(&g_n_post, 1) <= 120)
		say("BluetoothManager notification %s", n[0] ? n : "(not a string)");
	return ((long (*)(id, SEL, id))g_bm_post_orig)(self, cmd, name);
}

static int bm_patch(const char *how)
{
	if (g_bm_done)
		return 1;
	Class c = objc_getClass("BluetoothManager");
	if (!c)
		return 0;
	g_bm_done = 1;
	Ivar iv = class_getInstanceVariable(c, "_available");
	g_bm_off_avail = iv ? ivar_getOffset(iv) : -1;
	int ok = 1;
	g_bm_attach_orig = imp_swap(c, "_attach", (IMP)my_bm_attach, &ok);
	g_bm_avail_orig = imp_swap(c, "available", (IMP)my_bm_available, &ok);
	g_bm_power_orig = imp_swap(c, "powerState", (IMP)my_bm_powerState, &ok);
	g_bm_scan_orig = imp_swap(c, "setDeviceScanningEnabled:", (IMP)my_bm_setScan, &ok);
	int ok2 = 1;
	g_bm_state_orig = imp_swap(c, "bluetoothState", (IMP)my_bm_bluetoothState, &ok2);
	g_bm_setpow_orig = imp_swap(c, "setPowered:", (IMP)my_bm_setPowered, &ok2);
	g_bm_conn_orig = imp_swap(c, "connectDevice:", (IMP)my_bm_connectDevice, &ok2);
	g_bm_connsv_orig = imp_swap(c, "connectDevice:withServices:", (IMP)my_bm_connectDeviceSv, &ok2);
	g_bm_ssp_orig = imp_swap(c, "acceptSSP:forDevice:", (IMP)my_bm_acceptSSP, &ok2);
	g_bm_pairen_orig = imp_swap(c, "setDevicePairingEnabled:", (IMP)my_bm_setPairingEnabled, &ok2);
	g_bm_cancel_orig = imp_swap(c, "cancelPairing", (IMP)my_bm_cancelPairing, &ok2);
	g_bm_post_orig = imp_swap(c, "_postNotification:", (IMP)my_bm_postNotification, &ok2);
	say("BluetoothManager answered here (%s): -_attach completed by libbtshim when MobileBluetooth fails, available / "
	    "powerState / setDeviceScanningEnabled: logged%s ; _available ivar at 0x%lx ; pairing path logged%s",
	    how, ok ? "" : " (a method is MISSING)", (unsigned long)g_bm_off_avail, ok2 ? "" : " (a pairing method is MISSING)");
	if (g_bm_attach_orig)
		(void)bm_check(); /* logs a layout mismatch now, before the pane opens */
	return 1;
}

static int bts_patch(void)
{
	if (g_bts_done)
		return 1;
	Class c = objc_getClass("BTSDevicesController");
	if (!c)
		return 0;
	g_bts_done = 1;
	int ok = 1;
	g_bts_disc_orig = imp_swap(c, "deviceDiscoveredHandler:", (IMP)my_bts_discovered, &ok);
	say("BTSDevicesController (Bluetooth pane) loaded: discovered devices counted%s", ok ? "" : " (method MISSING)");
	return 1;
}

static volatile int g_bts_pending;

static void pref_add_image(const struct mach_header *mh, intptr_t slide)
{
	if (!g_nr_done)
		nr_patch("when NanoRegistry was loaded");
	if (!g_bm_done)
		bm_patch("when BluetoothManager was loaded");
	if (!g_bts_done && !bts_patch() && !g_bts_pending) {
		/* the bundle's classes may be registered after this notification: try again on the main queue (one pending) */
		g_bts_pending = 1;
		dispatch_async(dispatch_get_main_queue(), ^{
			g_bts_pending = 0;
			bts_patch();
		});
	}
}

static void pref_init(void)
{
	g_pref = 1;
	void *h = dlopen("/System/Library/PrivateFrameworks/NanoRegistry.framework/NanoRegistry", RTLD_NOW | RTLD_GLOBAL);
	if (h)
		nr_patch("NanoRegistry loaded by libbtshim");
	void *hb = dlopen("/System/Library/PrivateFrameworks/BluetoothManager.framework/BluetoothManager",
			  RTLD_NOW | RTLD_GLOBAL);
	if (hb)
		bm_patch("BluetoothManager loaded by libbtshim");
	_dyld_register_func_for_add_image(pref_add_image);
	say("btshim 13 loaded in Settings: NanoRegistry %s ; BluetoothManager %s ; \"bluetooth\" IOService served for "
	    "BluetoothManager ; os_log untouched",
	    g_nr_done ? "answered" : (h ? "loaded, class missing: waiting" : "not loaded yet: waiting"),
	    g_bm_done ? "attach completed here" : (hb ? "loaded, class missing: waiting" : "not loaded yet: waiting"));
}

/* btshim 12: SpringBoard (Control Center Bluetooth button) -- BluetoothManager only */
/* btshim 13: -[CCUIBluetoothModuleViewController _currentState] logged (the CC draws its button from it) */
static IMP g_cc_state_orig;
static volatile int g_cc_done, g_n_cc;
static long g_cc_last = -99;
static long my_cc_currentState(id self, SEL cmd)
{
	long r = ((long (*)(id, SEL))g_cc_state_orig)(self, cmd);
	int n = __sync_add_and_fetch(&g_n_cc, 1);
	if ((int)r != g_cc_last || n <= 2) {
		long was = g_cc_last;
		g_cc_last = (int)r;
		static volatile int nlog;
		if (__sync_add_and_fetch(&nlog, 1) <= 40)
			say("CC MODULE: -[CCUIBluetoothModuleViewController _currentState] -> %d (call #%d, was %ld): the Control "
			    "Center draws its Bluetooth button from this", (int)r, n, was);
	}
	return r;
}
static void cc_patch(void)
{
	if (g_cc_done)
		return;
	Class c = objc_getClass("CCUIBluetoothModuleViewController");
	if (!c)
		return;
	g_cc_done = 1;
	int ok = 1;
	g_cc_state_orig = imp_swap(c, "_currentState", (IMP)my_cc_currentState, &ok);
	say("CC MODULE: CCUIBluetoothModuleViewController present: _currentState %s", ok ? "logged" : "MISSING");
}
static void sb_add_image(const struct mach_header *mh, intptr_t slide)
{
	if (!g_bm_done)
		bm_patch("when BluetoothManager was loaded");
	if (!g_cc_done)
		cc_patch();
}

static void sb_init(void)
{
	g_pref = 1; /* os_log untouched, as in Settings */
	g_sb = 1;
	if (access("/private/var/local/btshim-nosb", F_OK) == 0) {
		say("btshim 13 in SpringBoard: /private/var/local/btshim-nosb present: nothing done");
		return;
	}
	/* own log file, emptied at the first SpringBoard of each boot (file older than the boot) */
	const char *lp = "/private/var/local/btshim-SpringBoard.log";
	struct timeval bt;
	size_t bl = sizeof(bt);
	int fresh = 0;
	struct stat st;
	if (sysctlbyname("kern.boottime", &bt, &bl, NULL, 0) == 0 && stat(lp, &st) == 0 && st.st_mtime < bt.tv_sec)
		fresh = 1;
	g_logfd = open(lp, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC | (fresh ? O_TRUNC : 0), 0666);
	if (g_logfd < 0)
		g_logfd = open("/private/var/mobile/Library/Logs/btshim-SpringBoard-mobile.log",
			       O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC | (fresh ? O_TRUNC : 0), 0666);
	void *hb = dlopen("/System/Library/PrivateFrameworks/BluetoothManager.framework/BluetoothManager",
			  RTLD_NOW | RTLD_GLOBAL);
	if (hb)
		bm_patch("BluetoothManager loaded by libbtshim");
	cc_patch(); /* btshim 13: ControlCenterUI may already be there */
	_dyld_register_func_for_add_image(sb_add_image);
	say("btshim 13 loaded in SpringBoard (Control Center button): BluetoothManager %s ; -_attach deferred until btd's "
	    "relay serves bluetoothd ; os_log untouched, no served IOService ; relay clients now %d ; log file %s",
	    g_bm_done ? "attach completed here" : (hb ? "loaded, class missing: waiting" : "not loaded yet: waiting"),
	    relay_clients(), g_logfd >= 0 ? "open" : "NOT open (stderr only)");
}

__attribute__((constructor)) static void btshim_init(void)
{
	char addr[24];
	const char *from = "default (ADT mac-address-bluetooth0)";
	strcpy(addr, BTSHIM_DEFADDR);
	int fd = open(BTSHIM_ADDRFILE, O_RDONLY);
	if (fd >= 0) {
		char b[24];
		ssize_t n = read(fd, b, 17);
		close(fd);
		uint8_t t[6];
		if (n == 17) {
			b[17] = 0;
			if (parse_addr(b, t)) {
				memcpy(addr, b, 18);
				from = BTSHIM_ADDRFILE " (written by btd)";
			}
		}
	}
	if (!parse_addr(addr, g_addr)) {
		strcpy(addr, BTSHIM_DEFADDR);
		parse_addr(addr, g_addr);
	}
	strcpy(g_addr_s, addr);
	/* btshim 10: in Settings, only the NanoRegistry answers and the served "bluetooth" IOService (no env changes) */
	if (strcmp(getprogname(), "Preferences") == 0) {
		pref_init();
		return;
	}
	/* btshim 12: in SpringBoard (inserted as libbtsb.dylib by the cust's inject.conf), BluetoothManager only */
	if (strcmp(getprogname(), "SpringBoard") == 0) {
		sb_init();
		return;
	}
	/* release bluetoothd clears an address read from BT_DEVICE_ADDRESS (see the header): never leave it set */
	const char *env = getenv("BT_DEVICE_ADDRESS");
	char envw[64];
	envw[0] = 0;
	if (env) {
		snprintf(envw, sizeof(envw), " ; BT_DEVICE_ADDRESS=%.20s removed", env);
		unsetenv("BT_DEVICE_ADDRESS");
	}
	if (!getenv("BT_HCI_TRANSPORT"))
		setenv("BT_HCI_TRANSPORT", BTSHIM_TRANSPORT, 1);
	if (strcmp(getprogname(), "bluetoothd") == 0)
		count_runs();
	say("btshim 13 loaded: address %s from %s%s ; %s ; BlueTool answered here ; launch %d, os_log + exit + abort traced, "
	    "os_log budget per format (6 / 300 lines, 4000 in all)",
	    addr, from, envw, getenv("BT_HCI_TRANSPORT"), g_runs);
}
