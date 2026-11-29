/*
 * libhot_cc.dylib — rendu4 (Xiaomi Mi 9T "davinci", iOS 26.5.2 23F84 on IOS-26-Hot).
 *
 * Why: the Control Center showed only its "+" and power buttons. -[CCSModuleRepository _queue_filterModuleMetadataByGestalt:]
 * (ControlCenterServices 23F84) asks MGCopyMultipleAnswers for every UIRequiredDeviceCapabilities entry of the module bundles
 * and keeps a module only when its -requiredDeviceCapabilities set -isSubsetOfSet: the YES answers. All 54 bundles of
 * /System/Library/ControlCenter/Bundles require "arm64e" and MobileGestalt answers arm64e = NO on this plain arm64 kernel (no
 * PAC on the SM7150; every arm64e binary of the root runs, PAC emulated + de-PAC offline): no module survives.
 *
 * rendu3 replaced -[CCSModuleMetadata requiredDeviceCapabilities] from HotMetal2, which SpringBoard only loads when it opens its
 * Metal device (~25 s), i.e. AFTER the repository had filtered, then posted the Darwin notification the repository listens to
 * (com.apple.springboard.appIconVisibilityPreferencesChanged): the phone logged 0 capability set read after it (the repository
 * does not filter by MobileGestalt again on that path). rendu4 is inserted into SpringBoard by the kernel at exec
 * (/private/var/local/inject.conf: "/usr/local/lib/libhot_cc.dylib SpringBoard"), so the getter is replaced BEFORE the first
 * filter: no refilter is needed.
 *
 * What, in SpringBoard only:
 *  1. -[CCSModuleMetadata requiredDeviceCapabilities] answers its set without "arm64e" (any other capability -- camera-flash,
 *     NFC, low power... -- still goes to MobileGestalt).
 *  2. -[CCSModuleRepository _queue_filterModuleMetadataByGestalt:] is wrapped to journal "N module(s) in, M kept" (the proof).
 *  3. /var/mobile/Library/ControlCenter: every file is listed and dumped (XML) to /private/var/tmp/hot_cc-avant.txt before
 *     SpringBoard's main(), again to /private/var/tmp/hot_cc-apres.txt at +150 s; a ControlsIconState.plist (the iOS 26 layout,
 *     +[CCSModuleSettingsProvider _configurationDirectoryURL]) or ModuleConfiguration*.plist that names no
 *     module at all (no "com.apple." string: saved while every module was filtered out) is renamed <name>.rendu4-vide so the
 *     Control Center builds its default layout again. A file that names modules is never touched.
 *  4. +60 s / +150 s: -[CCSModuleRepository loadableModuleIdentifiers] count of the repository seen by the filter.
 * Off switch: /var/local/hot-cc-off exists -> nothing is changed (journal says so).
 *
 * Journal: "hot: SpringBoard[pid]: cc4 ..." on stderr (kernel console with sweetnull=SpringBoard), os_log, and appended to
 * /private/var/tmp/hot_cc-SpringBoard.txt.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dirent.h>
#include <dispatch/dispatch.h>
#include <errno.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

extern id objc_autorelease(id);
extern id objc_retain(id);

#define CC_DIR "/var/mobile/Library/ControlCenter"
#define CC_OFF "/var/local/hot-cc-off"

typedef id (*cc_getter_fn)(id, SEL);
typedef id (*cc_filter_fn)(id, SEL, id);

static cc_getter_fn cc_caps_orig;
static cc_filter_fn cc_filter_orig;
static atomic_int cc_hooked;
static atomic_ulong cc_caps_calls, cc_caps_stripped, cc_filter_calls;
static int cc_off;
static int cc_pid;
static int cc_fd = -2;
static id cc_repo; /* retained: the repository seen by the filter (lives as long as SpringBoard) */

static void
say(const char *format, ...)
{
	char line[420];
	char body[360];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(body, sizeof(body), format, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	n = snprintf(line, sizeof(line), "hot: SpringBoard[%d]: cc4 %s\n", cc_pid, body);
	if (n < 0) {
		return;
	}
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
		line[n - 1] = '\n';
	}
	(void)write(2, line, (size_t)n);
	os_log(OS_LOG_DEFAULT, "%{public}s", line);
	if (cc_fd == -2) {
		cc_fd = open("/private/var/tmp/hot_cc-SpringBoard.txt", O_WRONLY | O_CREAT | O_APPEND, 0644);
	}
	if (cc_fd >= 0) {
		(void)write(cc_fd, line, (size_t)n);
	}
}

static BOOL
cc_responds(id o, const char *sel)
{
	if (o == nil) {
		return NO;
	}
	return ((BOOL (*)(id, SEL, SEL))objc_msgSend)(o, sel_registerName("respondsToSelector:"), sel_registerName(sel));
}

static unsigned long
cc_count(id o)
{
	if (!cc_responds(o, "count")) {
		return (unsigned long)-1;
	}
	return ((unsigned long (*)(id, SEL))objc_msgSend)(o, sel_registerName("count"));
}

static void
cc_module_name(id md, char *out, size_t cap)
{
	strlcpy(out, "?", cap);
	if (!cc_responds(md, "moduleIdentifier")) {
		return;
	}
	id s = ((id (*)(id, SEL))objc_msgSend)(md, sel_registerName("moduleIdentifier"));
	if (s == nil || CFGetTypeID((CFTypeRef)s) != CFStringGetTypeID()) {
		return;
	}
	if (!CFStringGetCString((CFStringRef)s, out, (CFIndex)cap, kCFStringEncodingUTF8)) {
		strlcpy(out, "?", cap);
	}
}

/* 1. -[CCSModuleMetadata requiredDeviceCapabilities] without "arm64e" */
static id
cc_caps(id self, SEL cmd)
{
	id caps = cc_caps_orig ? cc_caps_orig(self, cmd) : nil;

	atomic_fetch_add(&cc_caps_calls, 1);
	if (caps == nil || cc_off) {
		return caps;
	}
	Class set = objc_getClass("NSSet");
	if (set == Nil || !((BOOL (*)(id, SEL, Class))objc_msgSend)(caps, sel_registerName("isKindOfClass:"), set)) {
		return caps;
	}
	if (!((BOOL (*)(id, SEL, id))objc_msgSend)(caps, sel_registerName("containsObject:"), (id)CFSTR("arm64e"))) {
		return caps;
	}
	id rest = ((id (*)(id, SEL))objc_msgSend)(caps, sel_registerName("mutableCopy"));
	if (rest == nil) {
		return caps;
	}
	((void (*)(id, SEL, id))objc_msgSend)(rest, sel_registerName("removeObject:"), (id)CFSTR("arm64e"));
	unsigned long n = atomic_fetch_add(&cc_caps_stripped, 1) + 1;
	if (n <= 3 || n % 54 == 0) {
		char name[120];
		cc_module_name(self, name, sizeof(name));
		say("capability set #%lu answered without arm64e (%s ; %lu left)", n, name, cc_count(rest));
	}
	return objc_autorelease(rest);
}

/* 2. the MobileGestalt filter of the repository, journaled */
static id
cc_filter(id self, SEL cmd, id md)
{
	unsigned long before = atomic_load(&cc_caps_stripped);
	id r = cc_filter_orig(self, cmd, md);
	unsigned long n = atomic_fetch_add(&cc_filter_calls, 1) + 1;

	if (cc_repo == nil && self != nil) {
		cc_repo = objc_retain(self);
	}
	if (n <= 12 || n % 20 == 0) {
		say("MobileGestalt filter #%lu (repository %p): %lu module(s) in, %lu kept (%lu capability sets answered without arm64e)",
		    n, (void *)self, cc_count(md), cc_count(r), atomic_load(&cc_caps_stripped) - before);
	}
	return r;
}

static int
cc_try_hook(void)
{
	if (atomic_load(&cc_hooked)) {
		return 1;
	}
	Class md = objc_getClass("CCSModuleMetadata");
	Class repo = objc_getClass("CCSModuleRepository");
	if (md == Nil || repo == Nil) {
		return 0;
	}
	int expected = 0;
	if (!atomic_compare_exchange_strong(&cc_hooked, &expected, 1)) {
		return 1;
	}
	Method mc = class_getInstanceMethod(md, sel_registerName("requiredDeviceCapabilities"));
	Method mf = class_getInstanceMethod(repo, sel_registerName("_queue_filterModuleMetadataByGestalt:"));
	if (mf != NULL) {
		cc_filter_orig = (cc_filter_fn)method_getImplementation(mf);
		(void)method_setImplementation(mf, (IMP)cc_filter);
	}
	if (mc != NULL) {
		cc_caps_orig = (cc_getter_fn)method_getImplementation(mc);
		(void)method_setImplementation(mc, (IMP)cc_caps);
	}
	say("hook live before the first filter: -[CCSModuleMetadata requiredDeviceCapabilities] %s, "
	    "-[CCSModuleRepository _queue_filterModuleMetadataByGestalt:] %s%s (%lu filter(s) before)",
	    mc ? "answers without arm64e" : "NOT FOUND", mf ? "journaled" : "NOT FOUND",
	    cc_off ? " ; OFF by " CC_OFF ": sets unchanged" : "", atomic_load(&cc_filter_calls));
	return 1;
}

static void
cc_image_added(const struct mach_header *mh, intptr_t slide)
{
	(void)mh;
	(void)slide;
	if (!atomic_load(&cc_hooked)) {
		(void)cc_try_hook();
	}
}

/* 3. /var/mobile/Library/ControlCenter */
static char cc_sample[200];

static unsigned long
cc_count_strings(CFTypeRef v, unsigned long *all)
{
	unsigned long n = 0;
	if (v == NULL) {
		return 0;
	}
	CFTypeID t = CFGetTypeID(v);
	if (t == CFStringGetTypeID()) {
		char b[160];
		(*all)++;
		if (CFStringGetCString((CFStringRef)v, b, sizeof(b), kCFStringEncodingUTF8) && strstr(b, "com.apple.") != NULL) {
			n++;
			if (strlen(cc_sample) + strlen(b) + 3 < sizeof(cc_sample)) {
				if (cc_sample[0] != '\0') {
					strlcat(cc_sample, ", ", sizeof(cc_sample));
				}
				strlcat(cc_sample, b, sizeof(cc_sample));
			}
		}
	} else if (t == CFArrayGetTypeID()) {
		CFIndex c = CFArrayGetCount((CFArrayRef)v);
		for (CFIndex i = 0; i < c; i++) {
			n += cc_count_strings(CFArrayGetValueAtIndex((CFArrayRef)v, i), all);
		}
	} else if (t == CFDictionaryGetTypeID()) {
		CFIndex c = CFDictionaryGetCount((CFDictionaryRef)v);
		if (c > 0 && c < 4096) {
			const void **k = calloc((size_t)c, sizeof(void *));
			const void **o = calloc((size_t)c, sizeof(void *));
			if (k != NULL && o != NULL) {
				CFDictionaryGetKeysAndValues((CFDictionaryRef)v, k, o);
				for (CFIndex i = 0; i < c; i++) {
					n += cc_count_strings(k[i], all);
					n += cc_count_strings(o[i], all);
				}
			}
			free(k);
			free(o);
		}
	}
	return n;
}

static void
cc_write(int fd, const char *s)
{
	if (fd >= 0) {
		(void)write(fd, s, strlen(s));
	}
}

static void
cc_dump(const char *out_path, const char *when, int fix)
{
	int fd = open(out_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	char line[600];
	DIR *d = opendir(CC_DIR);
	int files = 0;

	snprintf(line, sizeof(line), "# libhot_cc rendu4 : %s (%s), SpringBoard pid %d\n", CC_DIR, when, cc_pid);
	cc_write(fd, line);
	if (d == NULL) {
		say("%s %s: absent (errno %d): no saved layout, the Control Center starts from its default", when, CC_DIR, errno);
		cc_write(fd, "# absent\n");
		if (fd >= 0) {
			close(fd);
		}
		return;
	}
	struct dirent *e;
	while ((e = readdir(d)) != NULL) {
		if (e->d_name[0] == '.') {
			continue;
		}
		char p[512];
		struct stat st;
		snprintf(p, sizeof(p), "%s/%s", CC_DIR, e->d_name);
		if (lstat(p, &st) != 0) {
			continue;
		}
		files++;
		snprintf(line, sizeof(line), "== %s %lld o mode %o uid %d mtime %ld\n", e->d_name, (long long)st.st_size,
		    (unsigned)st.st_mode & 07777, (int)st.st_uid, (long)st.st_mtime);
		cc_write(fd, line);
		if (!S_ISREG(st.st_mode) || st.st_size <= 0 || st.st_size > 512 * 1024) {
			say("%s ControlCenter/%s: %lld o (%s)", when, e->d_name, (long long)st.st_size, S_ISDIR(st.st_mode) ? "dir" : "not read");
			continue;
		}
		int in = open(p, O_RDONLY);
		if (in < 0) {
			say("%s ControlCenter/%s: %lld o, unreadable (errno %d)", when, e->d_name, (long long)st.st_size, errno);
			continue;
		}
		UInt8 *buf = malloc((size_t)st.st_size);
		ssize_t got = buf ? read(in, buf, (size_t)st.st_size) : -1;
		close(in);
		if (got <= 0) {
			free(buf);
			continue;
		}
		CFDataRef data = CFDataCreate(kCFAllocatorDefault, buf, (CFIndex)got);
		free(buf);
		CFPropertyListRef pl = data ? CFPropertyListCreateWithData(kCFAllocatorDefault, data, kCFPropertyListImmutable, NULL, NULL) : NULL;
		if (data) {
			CFRelease(data);
		}
		if (pl == NULL) {
			say("%s ControlCenter/%s: %lld o, not a property list", when, e->d_name, (long long)st.st_size);
			continue;
		}
		unsigned long all = 0, ids;
		cc_sample[0] = '\0';
		ids = cc_count_strings(pl, &all);
		long keys = CFGetTypeID(pl) == CFDictionaryGetTypeID() ? (long)CFDictionaryGetCount((CFDictionaryRef)pl) : -1;
		CFDataRef xml = CFPropertyListCreateData(kCFAllocatorDefault, pl, kCFPropertyListXMLFormat_v1_0, 0, NULL);
		if (xml != NULL) {
			if (fd >= 0) {
				(void)write(fd, CFDataGetBytePtr(xml), (size_t)CFDataGetLength(xml));
			}
			CFRelease(xml);
		}
		CFRelease(pl);
		int moved = 0;
		/* iOS 26: +[CCSModuleSettingsProvider _configurationDirectoryURL] holds ControlsIconState.plist (the Control Center's
		 * icon-list layout, ControlCenterUI) and the older ModuleConfiguration.plist (_configurationFileURL). */
		int layout = strcmp(e->d_name, "ControlsIconState.plist") == 0 ||
		    (strncmp(e->d_name, "ModuleConfiguration", 19) == 0 && strstr(e->d_name, ".plist") != NULL);
		if (fix && ids == 0 && layout && strstr(e->d_name, ".rendu4-vide") == NULL) {
			char q[560];
			snprintf(q, sizeof(q), "%s.rendu4-vide", p);
			moved = rename(p, q) == 0 ? 1 : -errno;
		}
		say("%s ControlCenter/%s: %lld o, %ld top-level keys, %lu strings, %lu com.apple ids (%.120s)%s%s", when, e->d_name,
		    (long long)st.st_size, keys, all, ids, cc_sample,
		    moved == 1 ? " -> EMPTY layout renamed .rendu4-vide (default layout rebuilt)" : "",
		    moved < 0 ? " -> empty layout, rename FAILED" : "");
	}
	closedir(d);
	if (files == 0) {
		say("%s %s: empty directory", when, CC_DIR);
	}
	if (fd >= 0) {
		close(fd);
	}
}

/* 4. what the repository holds later */
static void
cc_report(const char *when)
{
	id r = cc_repo;
	unsigned long loadable = (unsigned long)-1;
	if (r != nil && cc_responds(r, "loadableModuleIdentifiers")) {
		id s = ((id (*)(id, SEL))objc_msgSend)(r, sel_registerName("loadableModuleIdentifiers"));
		loadable = cc_count(s);
	}
	say("%s: %lu MobileGestalt filter(s), %lu capability sets read, %lu answered without arm64e ; repository %p: %ld loadable module(s)",
	    when, atomic_load(&cc_filter_calls), atomic_load(&cc_caps_calls), atomic_load(&cc_caps_stripped), (void *)r,
	    loadable == (unsigned long)-1 ? -1L : (long)loadable);
}

__attribute__((constructor)) static void
cc_init(void)
{
	const char *name = getprogname();
	struct stat st;

	if (name == NULL || strcmp(name, "SpringBoard") != 0) {
		return;
	}
	cc_pid = (int)getpid();
	cc_off = stat(CC_OFF, &st) == 0;
	cc_dump("/private/var/tmp/hot_cc-avant.txt", "before main", !cc_off);
	if (!cc_try_hook()) {
		say("loaded before ControlCenterServices: waiting for its image");
		_dyld_register_func_for_add_image(cc_image_added);
	}
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 60 * (int64_t)NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
		cc_report("+60 s");
	});
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 150 * (int64_t)NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
		cc_report("+150 s");
		cc_dump("/private/var/tmp/hot_cc-apres.txt", "+150 s", 0);
	});
}
