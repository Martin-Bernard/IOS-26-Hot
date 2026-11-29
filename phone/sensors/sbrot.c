/*
 * libsbrot.dylib (capteurs5) - SpringBoard half of the Mi 9T "davinci" orientation bridge.
 *
 * capteurs4: sensord classifies gravity and publishes the device orientation on the Darwin notification
 * com.apple.backboardd.rawOrientation (notify state = orientation, read back 3 = landscape), yet the Calculator stayed
 * portrait. In the 23F84 dyld cache (SpringBoard.framework 4557.5.7.101, BackBoardServices 735.5.1):
 *   -[BKSAccelerometer _orientationDidChange] (0x1869731a4) = [delegate accelerometer:self
 *       didChangeDeviceOrientation:[self currentDeviceOrientation]] (currentDeviceOrientation = notify_get_state);
 *   -[BKSAccelerometer setOrientationEventsEnabled:] (0x186937f44): YES registers for rawOrientation
 *       (_registerForOrientationNotifications 0x1869387fc, notify_register_dispatch), NO = notify_cancel;
 *   -[SBTraitsEmbeddedDisplayPipelineManager _updateOrientationEventsEnabledState] (0x223b2b2c0):
 *       enabled = [self _isBacklightOn] || [[SBPlatformController sharedInstance] prefersAlwaysOnOrientation];
 *   ivars: _accelerometer +0x30, _backlightIsOn +0x40 (class-dump of the same cache).
 * vphone-cli (springboard_orientation_stuck.md, iPadOS 26.6.2) read the same code: setupDefaultPipelineForArbiter:
 * computes the enabled state BEFORE it seeds _backlightIsOn and never recomputes; only a backlight animation
 * (backlightController:willAnimateBacklightToFactor:source:) does, and while _isBacklightOn is NO the arbiter is also
 * told to defer orientation updates (_updateOrientationInputsDeferralAnimated:). On the Mi 9T the panel is on from the
 * first frame (no off->on animation SpringBoard would see): orientation events stay off, nothing is delivered.
 *
 * What this library does in SpringBoard (inserted by the cust's /private/var/local/inject.conf), ObjC runtime only:
 *  1. -_isBacklightOn answers YES while the real ivar says NO and force is on (default; file
 *     /private/var/local/sbrot-noforce = off): a screen SpringBoard believes dark keeps orientation events and the
 *     arbiter enabled (a real turned-off panel only gets an orientation it cannot show);
 *  2. after setupDefaultPipelineForArbiter: and after every backlight animation: _updateOrientationEventsEnabledState
 *     and _updateOrientationInputsDeferralAnimated:NO again (the recompute the original never does);
 *  3. bridge: its own notify_register_dispatch on com.apple.backboardd.rawOrientation (main queue); when the state
 *     changes and BKSAccelerometer has not delivered that value within 500 ms, it calls the original
 *     accelerometer:didChangeDeviceOrientation: itself (file /private/var/local/sbrot-nobridge = off);
 *  4. logs (never touches os_log): native deliveries, bridge deliveries, the gate state at 10/30/60/120/250/265/300/600 s
 *     (_backlightIsOn, screenIsOn, orientationEventsEnabled, currentDeviceOrientation, user lock, deferral, the
 *     interface orientation SpringBoard reports) to stderr and /private/var/local/sbrot-SpringBoard.log
 *     (fallback /private/var/mobile/Library/Logs/sbrot-SpringBoard-mobile.log), emptied at the first SpringBoard of a boot.
 * Every selector/ivar is looked up at run time; anything missing is logged and left alone.
 */
#include <dispatch/dispatch.h>
#include <errno.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <notify.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define RAW_NAME "com.apple.backboardd.rawOrientation"
#define PM_CLASS "SBTraitsEmbeddedDisplayPipelineManager"

static int g_logfd = -1;
static int g_force = 1, g_bridge = 1;
static id g_mgr;                         /* the embedded display pipeline manager (never released: lives as long as SB) */
static int g_installed;
static long long g_native_n, g_native_last, g_bridge_n, g_bridge_last, g_raw_last, g_force_n, g_fix_n;
static int g_in_bridge;
static ptrdiff_t g_off_bl = -1, g_off_acc = -1;

static IMP o_setup, o_isbl, o_didchange, o_willanim, o_updenabled;

static double
up_s(void)
{
	return (double)clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) / 1e9;
}

static void
say(const char *fmt, ...)
{
	char b[900];
	int n = snprintf(b, sizeof(b), "[%9.3f] SBROT[%d]: ", up_s(), getpid());
	va_list ap;
	va_start(ap, fmt);
	n += vsnprintf(b + n, sizeof(b) - (size_t)n - 2, fmt, ap);
	va_end(ap);
	if (n > (int)sizeof(b) - 2)
		n = (int)sizeof(b) - 2;
	b[n++] = '\n';
	(void)write(2, b, (size_t)n);
	if (g_logfd >= 0)
		(void)write(g_logfd, b, (size_t)n);
}

static const char *
oname(long long o)
{
	switch (o) {
	case 0: return "unknown";
	case 1: return "portrait";
	case 2: return "upside down";
	case 3: return "landscape left";
	case 4: return "landscape right";
	case 5: return "face up";
	case 6: return "face down";
	default: return "?";
	}
}

static bool
responds(id o, const char *sel)
{
	return o != nil && class_respondsToSelector(object_getClass(o), sel_registerName(sel));
}

static id
msg_id(id o, const char *sel)
{
	return responds(o, sel) ? ((id(*)(id, SEL))objc_msgSend)(o, sel_registerName(sel)) : nil;
}

static int
msg_bool(id o, const char *sel)
{
	return responds(o, sel) ? (int)((bool(*)(id, SEL))objc_msgSend)(o, sel_registerName(sel)) : -1;
}

static long long
msg_ll(id o, const char *sel)
{
	return responds(o, sel) ? ((long long(*)(id, SEL))objc_msgSend)(o, sel_registerName(sel)) : -1;
}

static int
ivar_bl(id m)
{
	return (m != nil && g_off_bl >= 0) ? (int)*((uint8_t *)(void *)m + g_off_bl) : -1;
}

static id
ivar_acc(id m)
{
	return (m != nil && g_off_acc >= 0) ? *(id *)((uint8_t *)(void *)m + g_off_acc) : nil;
}

static uint64_t
raw_state(void)
{
	static int tok = -1;
	uint64_t s = 0;
	if (tok < 0 && notify_register_check(RAW_NAME, &tok) != 0)
		tok = -1;
	if (tok >= 0)
		(void)notify_get_state(tok, &s);
	return s;
}

static void
status(const char *why)
{
	id m = g_mgr;
	id acc = ivar_acc(m);
	id blc = ((id(*)(id, SEL))objc_msgSend)((id)objc_getClass("SBBacklightController"), sel_registerName("sharedInstanceIfExists"));
	id olm = (id)objc_getClass("SBOrientationLockManager");
	olm = olm ? msg_id(olm, "sharedInstance") : nil;
	id dum = (m != nil) ? object_getIvar(m, class_getInstanceVariable(object_getClass(m), "_systemOrientationLockManager")) : nil;
	id app = (id)objc_getClass("UIApplication");
	app = app ? msg_id(app, "sharedApplication") : nil;
	say("status %s: manager %s, _backlightIsOn %d (answered %s), screenIsOn %d, orientationEventsEnabled %d, "
	    "accelerometer currentDeviceOrientation %lld, rawOrientation state %llu ; user lock %d (effective %d), deferring %d ; "
	    "interface orientation %lld ; native deliveries %lld (last %lld %s), bridge deliveries %lld (last %lld), "
	    "forced backlight answers %lld, recomputes %lld",
	    why, m ? "found" : "NOT found", ivar_bl(m), g_force ? "YES (force)" : "as is", msg_bool(blc, "screenIsOn"),
	    msg_bool(acc, "orientationEventsEnabled"), msg_ll(acc, "currentDeviceOrientation"),
	    (unsigned long long)raw_state(), msg_bool(olm, "isUserLocked"), msg_bool(olm, "isEffectivelyLocked"),
	    msg_bool(dum, "isCurrentlyDeferringOrientationUpdates"), msg_ll(app, "activeInterfaceOrientation"),
	    g_native_n, g_native_last, oname(g_native_last), g_bridge_n, g_bridge_last, g_force_n, g_fix_n);
}

/* the recompute the original setup never does (vphone), then the inputs deferral off when the gate says on */
static void
fix(id m, const char *why)
{
	if (m == nil)
		return;
	id acc = ivar_acc(m);
	int before = msg_bool(acc, "orientationEventsEnabled");
	if (responds(m, "_updateOrientationEventsEnabledState"))
		((void (*)(id, SEL))objc_msgSend)(m, sel_registerName("_updateOrientationEventsEnabledState"));
	if (responds(m, "_updateOrientationInputsDeferralAnimated:"))
		((void (*)(id, SEL, bool))objc_msgSend)(m, sel_registerName("_updateOrientationInputsDeferralAnimated:"), false);
	g_fix_n++;
	if (g_fix_n <= 12)
		say("recompute after %s: orientationEventsEnabled %d -> %d (_backlightIsOn ivar %d)", why, before,
		    msg_bool(acc, "orientationEventsEnabled"), ivar_bl(m));
}

static void
capture(id self, const char *why)
{
	if (g_mgr == nil && self != nil) {
		g_mgr = self;
		say("pipeline manager %p captured (%s)", (void *)self, why);
	}
}

static void
bridge_deliver(long long o, const char *why)
{
	id m = g_mgr;
	if (m == nil || o_didchange == NULL || !g_bridge)
		return;
	g_in_bridge = 1;
	((void (*)(id, SEL, id, long long))o_didchange)(m, sel_registerName("accelerometer:didChangeDeviceOrientation:"),
							   ivar_acc(m), o);
	g_in_bridge = 0;
	g_bridge_n++;
	g_bridge_last = o;
	if (g_bridge_n <= 20)
		say("bridge: accelerometer:didChangeDeviceOrientation:%lld (%s) delivered by libsbrot (%s ; native deliveries %lld, last %lld)",
		    o, oname(o), why, g_native_n, g_native_last);
}

/* ---- hooks ---- */
static void
h_setup(id self, SEL cmd, id arbiter)
{
	((void (*)(id, SEL, id))o_setup)(self, cmd, arbiter);
	capture(self, "setupDefaultPipelineForArbiter:");
	status("after setupDefaultPipelineForArbiter:");
	fix(self, "setupDefaultPipelineForArbiter:");
	uint64_t s = raw_state();
	if (s >= 1 && s <= 6 && g_native_n == 0)
		bridge_deliver((long long)s, "orientation already published at setup");
}

static bool
h_isbl(id self, SEL cmd)
{
	bool r = ((bool (*)(id, SEL))o_isbl)(self, cmd);
	capture(self, "_isBacklightOn");
	if (!r && g_force) {
		g_force_n++;
		if (g_force_n <= 5 || g_force_n % 200 == 0)
			say("_isBacklightOn: SpringBoard says NO (ivar %d) -> YES (answer #%lld, force on ; sbrot-noforce turns it off)",
			    ivar_bl(self), g_force_n);
		return true;
	}
	return r;
}

static void
h_didchange(id self, SEL cmd, id acc, long long o)
{
	capture(self, "accelerometer:didChangeDeviceOrientation:");
	if (!g_in_bridge) {
		g_native_n++;
		g_native_last = o;
		if (g_native_n <= 20 || g_native_n % 50 == 0)
			say("native: BKSAccelerometer -> accelerometer:didChangeDeviceOrientation:%lld (%s) (#%lld)", o, oname(o), g_native_n);
	}
	((void (*)(id, SEL, id, long long))o_didchange)(self, cmd, acc, o);
}

static void
h_willanim(id self, SEL cmd, id ctl, float factor, long long source)
{
	((void (*)(id, SEL, id, float, long long))o_willanim)(self, cmd, ctl, factor, source);
	capture(self, "backlightController:willAnimateBacklightToFactor:source:");
	static int n;
	if (++n <= 20)
		say("backlight animates to %.2f (source %lld): _backlightIsOn ivar %d", (double)factor, source, ivar_bl(self));
	fix(self, "backlight animation");
	if (factor > 0.0f) {
		uint64_t s = raw_state();
		if (s >= 1 && s <= 6)
			bridge_deliver((long long)s, "screen on: current orientation handed over");
	}
}

static void
h_updenabled(id self, SEL cmd)
{
	((void (*)(id, SEL))o_updenabled)(self, cmd);
	capture(self, "_updateOrientationEventsEnabledState");
}

static IMP
hook(Class c, const char *sel, IMP repl)
{
	Method m = c ? class_getInstanceMethod(c, sel_registerName(sel)) : NULL;
	if (m == NULL) {
		say("hook: -[%s %s] NOT found (left alone)", PM_CLASS, sel);
		return NULL;
	}
	return method_setImplementation(m, repl);
}

static void
install(const char *when)
{
	if (g_installed)
		return;
	Class c = objc_getClass(PM_CLASS);
	if (c == Nil)
		return;
	g_installed = 1;
	Ivar ib = class_getInstanceVariable(c, "_backlightIsOn");
	Ivar ia = class_getInstanceVariable(c, "_accelerometer");
	g_off_bl = ib ? ivar_getOffset(ib) : -1;
	g_off_acc = ia ? ivar_getOffset(ia) : -1;
	o_setup = hook(c, "setupDefaultPipelineForArbiter:", (IMP)h_setup);
	o_didchange = hook(c, "accelerometer:didChangeDeviceOrientation:", (IMP)h_didchange);
	o_willanim = hook(c, "backlightController:willAnimateBacklightToFactor:source:", (IMP)h_willanim);
	o_updenabled = hook(c, "_updateOrientationEventsEnabledState", (IMP)h_updenabled);
	if (g_force)
		o_isbl = hook(c, "_isBacklightOn", (IMP)h_isbl);
	say("hooks on %s installed (%s): setup %s, didChangeDeviceOrientation %s, willAnimateBacklight %s, "
	    "updateOrientationEventsEnabledState %s, _isBacklightOn %s ; ivars _backlightIsOn +0x%lx, _accelerometer +0x%lx",
	    PM_CLASS, when, o_setup ? "ok" : "MISSING", o_didchange ? "ok" : "MISSING", o_willanim ? "ok" : "MISSING",
	    o_updenabled ? "ok" : "MISSING", g_force ? (o_isbl ? "ok (force)" : "MISSING") : "not hooked (noforce)",
	    (long)g_off_bl, (long)g_off_acc);
}

static void
add_image(const struct mach_header *mh, intptr_t slide)
{
	(void)mh;
	(void)slide;
	if (!g_installed)
		install("image added");
}

static void
on_raw(int tok)
{
	uint64_t s = 0;
	(void)notify_get_state(tok, &s);
	static long long n;
	n++;
	if ((long long)s != g_raw_last || n <= 3) {
		say("rawOrientation posted: state %llu (%s), was %lld (post #%lld seen here ; native deliveries %lld)",
		    (unsigned long long)s, oname((long long)s), g_raw_last, n, g_native_n);
	}
	if ((long long)s == g_raw_last)
		return;
	g_raw_last = (long long)s;
	if (s < 1 || s > 6)
		return;
	long long want = (long long)s, nat0 = g_native_n;
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 500 * NSEC_PER_MSEC), dispatch_get_main_queue(), ^{
		if (g_native_n > nat0 && g_native_last == want)
			return; /* BKSAccelerometer delivered it */
		if (g_raw_last == want)
			bridge_deliver(want, "no native delivery within 500 ms");
	});
}

__attribute__((constructor)) static void
sbrot_init(void)
{
	if (strcmp(getprogname(), "SpringBoard") != 0)
		return;
	const char *lp = "/private/var/local/sbrot-SpringBoard.log";
	struct timeval bt;
	size_t bl = sizeof(bt);
	struct stat st;
	int fresh = 0;
	if (sysctlbyname("kern.boottime", &bt, &bl, NULL, 0) == 0 && stat(lp, &st) == 0 && st.st_mtime < bt.tv_sec)
		fresh = 1;
	g_logfd = open(lp, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC | (fresh ? O_TRUNC : 0), 0666);
	if (g_logfd < 0)
		g_logfd = open("/private/var/mobile/Library/Logs/sbrot-SpringBoard-mobile.log",
			       O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC | (fresh ? O_TRUNC : 0), 0666);
	if (access("/private/var/local/sbrot-noforce", F_OK) == 0)
		g_force = 0;
	if (access("/private/var/local/sbrot-nobridge", F_OK) == 0)
		g_bridge = 0;
	say("libsbrot (capteurs5) loaded in SpringBoard: force backlight %s, bridge %s, log file %s",
	    g_force ? "on" : "off (sbrot-noforce)", g_bridge ? "on" : "off (sbrot-nobridge)",
	    g_logfd >= 0 ? "open" : "NOT open (stderr only)");
	install("constructor");
	if (!g_installed) {
		say("%s not loaded yet: waiting for its image", PM_CLASS);
		_dyld_register_func_for_add_image(add_image);
	}
	int tok;
	uint32_t r = notify_register_dispatch(RAW_NAME, &tok, dispatch_get_main_queue(), ^(int t) { on_raw(t); });
	say("own registration on %s: %u (state now %llu)", RAW_NAME, r, (unsigned long long)raw_state());
	static const int at[] = { 10, 30, 60, 120, 250, 265, 300, 600 };
	double now = up_s();
	int past = 0;
	for (size_t i = 0; i < sizeof(at) / sizeof(at[0]); i++) {
		double d = (double)at[i] - now;
		int when = at[i];
		if (d <= 0) {
			past = 1; /* SpringBoard (re)started after this time */
			continue;
		}
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(d * 1e9)), dispatch_get_main_queue(), ^{
			char w[32];
			snprintf(w, sizeof(w), "%d s", when);
			status(w);
		});
	}
	if (past)
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 5 * (int64_t)NSEC_PER_SEC), dispatch_get_main_queue(), ^{
			status("5 s after a late start");
		});
}
