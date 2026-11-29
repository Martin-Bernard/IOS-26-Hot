/*
 * libhot_widgets.dylib — widgets4 (Xiaomi Mi 9T "davinci", iOS 26.5.2 23F84 on IOS-26-Hot).
 *
 * Why: the app extensions of the system apps (widgets, intents, share, posters...) are dropped with
 *   -[MIBundle _filterExtensionBundles:forValidationFlags:]: Ignoring app extension com.apple.Batteries.BatteriesAvocadoWidgetExtension
 *   because it is not applicable to this device's capabilities: ... MismatchedCapabilities = { arm64e = 0; }
 * Their Info.plist asks UIRequiredDeviceCapabilities = (arm64e). MobileGestalt answers "arm64e" as
 *   CFEqual(MGGetStringAnswer("CPUArchitecture"), "arm64e") and CPUArchitecture = NXGetLocalArchInfo()->name
 * (libMobileGestalt 23F84: question table entry 0x1f16a4938 -> 0x1b1c3f504 -> 0x1b1c2b670 ; CPUArchitecture -> 0x1b1c37de0).
 * The davinci kernel is plain arm64 (no PAC on the SM7150), so the host CPU subtype is not ARM64E and the answer is
 * false, although every arm64e binary of the root runs (PAC emulated + de-PAC offline). LaunchServices then has no
 * record of the extension and chronod logs "Ignoring restricted or unknown extension": the home-screen widgets stay
 * empty (white plates).
 *
 * widgets3 wrapped the check in installd only. The w3 run showed that on iOS 26 the system content is NOT enumerated by
 * installd: lsd does it itself ("Force rebuilding LaunchServices database", then 639 x "Ignoring app extension ...
 * arm64e = 0" logged by lsd[101], 0 by installd). MIBundle and MICapabilitiesManager both live in
 * InstalledContentLibrary (23F84: -[MIBundle isApplicableToCurrentDeviceCapabilitiesWithError:] 0x1b3320618,
 * -[MICapabilitiesManager checkCapabilities:withOptions:error:] 0x1b3341848), which lsd links.
 *
 * What: in lsd and installd only, -[MICapabilitiesManager checkCapabilities:withOptions:error:] is wrapped through the
 * ObjC runtime. The original runs first; when its answer is CapabilitiesMatch = NO and the ONLY mismatched capability is
 * arm64e, the answer becomes CapabilitiesMatch = YES (MismatchedCapabilities removed). Every other mismatch is kept.
 * Nothing else is touched; in any other process the library does nothing.
 *
 * Journal: "hot: <prog>[pid]: widgets4 ..." on stderr (kernel console with sweetnull=<prog>), in the unified log
 * (os_log, default level) and appended to /private/var/tmp/hot_widgets-<prog>.txt (best effort): once at load, once
 * at the first check (proves the hook is live even when the log stream starts later), one line per relaxed bundle for
 * the first 40, then a count every 100 checks.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

extern id objc_autorelease(id);

typedef CFDictionaryRef (*w4_check_fn)(id, SEL, id, id, id *);

static w4_check_fn w4_orig;
static volatile int w4_hooked;
static unsigned long w4_relaxed, w4_kept, w4_calls;
static const char *w4_prog = "?";
static int w4_pid;
static int w4_fd = -2;

static void
say(const char *format, ...)
{
	char line[400];
	char body[340];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(body, sizeof(body), format, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	n = snprintf(line, sizeof(line), "hot: %s[%d]: widgets4 %s\n", w4_prog, w4_pid, body);
	if (n < 0) {
		return;
	}
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
	}
	(void)write(2, line, (size_t)n);
	os_log(OS_LOG_DEFAULT, "%{public}s", line);
	if (w4_fd == -2) {
		char path[96];
		snprintf(path, sizeof(path), "/private/var/tmp/hot_widgets-%s.txt", w4_prog);
		w4_fd = open(path, O_WRONLY | O_CREAT | O_APPEND, 0644);
	}
	if (w4_fd >= 0) {
		(void)write(w4_fd, line, (size_t)n);
	}
}

static int
w4_bool_false(CFTypeRef v)
{
	if (v == NULL) {
		return 0;
	}
	if (CFGetTypeID(v) == CFBooleanGetTypeID()) {
		return !CFBooleanGetValue((CFBooleanRef)v);
	}
	if (CFGetTypeID(v) == CFNumberGetTypeID()) {
		long long x = 1;
		if (CFNumberGetValue((CFNumberRef)v, kCFNumberLongLongType, &x)) {
			return x == 0;
		}
	}
	return 0;
}

static void
w4_caps_text(CFTypeRef caps, char *out, size_t cap)
{
	out[0] = '\0';
	if (caps == NULL) {
		strlcpy(out, "(nil)", cap);
		return;
	}
	CFStringRef d = CFCopyDescription(caps);
	if (d == NULL) {
		return;
	}
	if (!CFStringGetCString(d, out, (CFIndex)cap, kCFStringEncodingUTF8)) {
		strlcpy(out, "(?)", cap);
	}
	CFRelease(d);
	for (char *p = out; *p; p++) {
		if (*p == '\n' || *p == '\r' || *p == '\t') {
			*p = ' ';
		}
	}
}

static CFDictionaryRef
w4_check(id self, SEL _cmd, id caps, id opts, id *err)
{
	CFDictionaryRef r = w4_orig(self, _cmd, caps, opts, err);

	w4_calls++;
	if (w4_calls == 1) {
		say("first capability check: hook live");
	} else if (w4_calls % 100 == 0) {
		say("%lu checks, %lu arm64e-only mismatches accepted, %lu other mismatches kept", w4_calls, w4_relaxed, w4_kept);
	}
	if (r == NULL || CFGetTypeID(r) != CFDictionaryGetTypeID()) {
		return r;
	}
	if (!w4_bool_false(CFDictionaryGetValue(r, CFSTR("CapabilitiesMatch")))) {
		return r;
	}
	CFTypeRef mm = CFDictionaryGetValue(r, CFSTR("MismatchedCapabilities"));
	if (mm == NULL || CFGetTypeID(mm) != CFDictionaryGetTypeID() || CFDictionaryGetCount((CFDictionaryRef)mm) != 1 ||
	    !CFDictionaryContainsKey((CFDictionaryRef)mm, CFSTR("arm64e"))) {
		w4_kept++;
		if (w4_kept <= 20) {
			char t[200];
			w4_caps_text(mm, t, sizeof(t));
			say("kept mismatch %s", t);
		}
		return r;
	}
	CFMutableDictionaryRef n = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, r);
	if (n == NULL) {
		return r;
	}
	CFDictionarySetValue(n, CFSTR("CapabilitiesMatch"), kCFBooleanTrue);
	CFDictionaryRemoveValue(n, CFSTR("MismatchedCapabilities"));
	if (err != NULL) {
		*err = nil;
	}
	w4_relaxed++;
	if (w4_relaxed <= 40) {
		char t[200];
		w4_caps_text((CFTypeRef)caps, t, sizeof(t));
		say("arm64e accepted #%lu (required %s)", w4_relaxed, t);
	}
	return (CFDictionaryRef)objc_autorelease((id)n);
}

static int
w4_try_hook(void)
{
	if (w4_hooked) {
		return 1;
	}
	Class c = objc_getClass("MICapabilitiesManager");
	if (c == Nil) {
		return 0;
	}
	SEL s = sel_registerName("checkCapabilities:withOptions:error:");
	Method m = class_getInstanceMethod(c, s);
	if (m == NULL) {
		say("MICapabilitiesManager without checkCapabilities:withOptions:error: (nothing done)");
		w4_hooked = 1;
		return 1;
	}
	const char *types = method_getTypeEncoding(m);
	w4_orig = (w4_check_fn)method_setImplementation(m, (IMP)w4_check);
	w4_hooked = 1;
	say("1 loaded, -[MICapabilitiesManager checkCapabilities:withOptions:error:] wrapped (%s): arm64e-only mismatches accepted",
	    types ? types : "?");
	return 1;
}

static void
w4_image_added(const struct mach_header *mh, intptr_t slide)
{
	(void)mh;
	(void)slide;
	if (!w4_hooked) {
		(void)w4_try_hook();
	}
}

__attribute__((constructor)) static void
w4_init(void)
{
	const char *name = getprogname();

	if (name == NULL || (strcmp(name, "lsd") != 0 && strcmp(name, "installd") != 0)) {
		return;
	}
	w4_prog = name;
	w4_pid = (int)getpid();
	if (!w4_try_hook()) {
		say("1 loaded, MICapabilitiesManager not loaded yet: waiting for its image");
		_dyld_register_func_for_add_image(w4_image_added);
	}
}
