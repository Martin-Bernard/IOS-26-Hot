/*
 * libhot_widgets.dylib — widgets3 (Xiaomi Mi 9T "davinci", iOS 26.5.2 23F84 on IOS-26-Hot).
 *
 * Why: installd drops EVERY app extension of the system apps (widgets, intents, share, posters...) with
 *   -[MIBundle _filterExtensionBundles:forValidationFlags:]: Ignoring app extension com.apple.Batteries.BatteriesAvocadoWidgetExtension
 *   because it is not applicable to this device's capabilities: ... MismatchedCapabilities = { arm64e = 0; }
 * Their Info.plist asks UIRequiredDeviceCapabilities = (arm64e). MobileGestalt answers "arm64e" as
 *   CFEqual(MGGetStringAnswer("CPUArchitecture"), "arm64e") and CPUArchitecture = NXGetLocalArchInfo()->name
 * (libMobileGestalt 23F84: question table entry 0x1f16a4938 -> 0x1b1c3f504 -> 0x1b1c2b670 ; CPUArchitecture -> 0x1b1c37de0).
 * The davinci kernel is plain arm64 (no PAC on the SM7150), so the host CPU subtype is not ARM64E and the answer is
 * false, although every arm64e binary of the root runs (PAC emulated + de-PAC offline). LaunchServices then refuses
 * the extension ("Cannot register app extension without MobileInstallation data", -10817) and chronod logs
 * "Ignoring restricted or unknown extension": the home-screen widgets stay empty.
 *
 * What: in installd only, -[MICapabilitiesManager checkCapabilities:withOptions:error:] (InstalledContentLibrary, the
 * single check behind -[MIBundle isApplicableToCurrentDeviceCapabilitiesWithError:]) is wrapped through the ObjC
 * runtime. The original runs first; when its answer is CapabilitiesMatch = NO and the ONLY mismatched capability is
 * arm64e, the answer becomes CapabilitiesMatch = YES (MismatchedCapabilities removed). Every other mismatch is kept.
 * Nothing else is touched; outside installd the library does nothing.
 *
 * Journal (stderr -> kernel console, as libhot_sysfix): "hot: installd: widgets3 ..." once at load, then one line
 * per relaxed bundle for the first 40 and a count every 100.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <mach-o/dyld.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

extern id objc_autorelease(id);

typedef CFDictionaryRef (*w3_check_fn)(id, SEL, id, id, id *);

static w3_check_fn w3_orig;
static volatile int w3_hooked;
static unsigned long w3_relaxed, w3_kept, w3_calls;

static void
say(const char *format, ...)
{
	char line[320];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
	}
	(void)write(2, line, (size_t)n);
	os_log(OS_LOG_DEFAULT, "%{public}s", line);
}

static int
w3_bool_false(CFTypeRef v)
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
w3_caps_text(CFTypeRef caps, char *out, size_t cap)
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
w3_check(id self, SEL _cmd, id caps, id opts, id *err)
{
	CFDictionaryRef r = w3_orig(self, _cmd, caps, opts, err);

	w3_calls++;
	if (r == NULL || CFGetTypeID(r) != CFDictionaryGetTypeID()) {
		return r;
	}
	if (!w3_bool_false(CFDictionaryGetValue(r, CFSTR("CapabilitiesMatch")))) {
		return r;
	}
	CFTypeRef mm = CFDictionaryGetValue(r, CFSTR("MismatchedCapabilities"));
	if (mm == NULL || CFGetTypeID(mm) != CFDictionaryGetTypeID() || CFDictionaryGetCount((CFDictionaryRef)mm) != 1 ||
	    !CFDictionaryContainsKey((CFDictionaryRef)mm, CFSTR("arm64e"))) {
		w3_kept++;
		if (w3_kept <= 20) {
			char t[200];
			w3_caps_text(mm, t, sizeof(t));
			say("hot: installd: widgets3 kept mismatch %s\n", t);
		}
		return r;
	}
	CFMutableDictionaryRef n = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, r);
	if (n == NULL) {
		return r;
	}
	CFDictionarySetValue(n, CFSTR("CapabilitiesMatch"), kCFBooleanTrue);
	CFDictionaryRemoveValue(n, CFSTR("MismatchedCapabilities"));
	w3_relaxed++;
	if (w3_relaxed <= 40 || w3_relaxed % 100 == 0) {
		char t[200];
		w3_caps_text((CFTypeRef)caps, t, sizeof(t));
		say("hot: installd: widgets3 arm64e accepted #%lu (required %s)\n", w3_relaxed, t);
	}
	return (CFDictionaryRef)objc_autorelease((id)n);
}

static int
w3_try_hook(void)
{
	if (w3_hooked) {
		return 1;
	}
	Class c = objc_getClass("MICapabilitiesManager");
	if (c == Nil) {
		return 0;
	}
	SEL s = sel_registerName("checkCapabilities:withOptions:error:");
	Method m = class_getInstanceMethod(c, s);
	if (m == NULL) {
		say("hot: installd: widgets3 MICapabilitiesManager without checkCapabilities:withOptions:error: (nothing done)\n");
		w3_hooked = 1;
		return 1;
	}
	const char *types = method_getTypeEncoding(m);
	w3_orig = (w3_check_fn)method_setImplementation(m, (IMP)w3_check);
	w3_hooked = 1;
	say("hot: installd: widgets3 1 loaded, -[MICapabilitiesManager checkCapabilities:withOptions:error:] wrapped (%s): "
	    "arm64e-only mismatches accepted\n", types ? types : "?");
	return 1;
}

static void
w3_image_added(const struct mach_header *mh, intptr_t slide)
{
	(void)mh;
	(void)slide;
	if (!w3_hooked) {
		(void)w3_try_hook();
	}
}

__attribute__((constructor)) static void
w3_init(void)
{
	const char *name = getprogname();

	if (name == NULL || strcmp(name, "installd") != 0) {
		return;
	}
	if (!w3_try_hook()) {
		say("hot: installd: widgets3 1 loaded, MICapabilitiesManager not loaded yet: waiting for its image\n");
		_dyld_register_func_for_add_image(w3_image_added);
	}
}
