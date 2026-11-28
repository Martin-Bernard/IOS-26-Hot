/*
 * gnss-ios - davinci (Mi 9T) gps2: hands the fixes of the modem's GNSS engine (read by wland, phone/wifi/gnss.c) to
 * iOS's locationd, through locationd's own simulation service.
 *
 *   wland --(Unix datagram /private/var/run/gnss-ios.sock: "FIX lat lon alt hunc speed course sats")--> gnss-ios
 *   gnss-ios --(NSXPC com.apple.locationd.simulation, CLSimulationLocationProtocol)--> locationd --> apps
 *
 * locationd 26.5.2 (read in /usr/libexec/locationd, periph/gps/ETUDE-ios.md section 3): NSXPCListener on the Mach
 * service com.apple.locationd.simulation, client accepted when its entitlement com.apple.locationd.simulation is true;
 * appendSimulatedLocations: takes {NSArray, CLLocation}; setLocationRepeatBehavior:1 repeats the last fix with the
 * current time (no "location unavailable" between two fixes); setLocationDeliveryBehavior:0 = direct delivery.
 * Timestamps: [NSDate date] at reception (the phone's clock is not the GNSS time).
 *
 * Started by wland (posix_spawn, stdout/stderr = a pipe wland relays as "GPS: -> locationd <line>"): every line here
 * is short and NEVER carries a coordinate. argv[1] = socket path (default /private/var/run/gnss-ios.sock).
 * Lookup: first the default (per-user redirect, locationd runs in user/501), then NSXPCConnectionPrivileged.
 *
 * gps3: "NET lat lon ..." lines = the IP geolocation (approximate) wland hands over while no GNSS fix was sent: same
 * path, so an app sees a position indoors. At start, Location Services are switched on if off and Maps
 * (com.apple.Maps) and Weather (com.apple.weather) are allowed "while in use" (CLLocationManager class methods Settings uses, entitlement
 * com.apple.locationd.authorizeapplications): no prompt to answer by hand in a gesture scenario. Lines say the state
 * before and after; davincigpsauth=0 (boot-arg) leaves both alone.
 */
#import <Foundation/Foundation.h>
#import <CoreLocation/CoreLocation.h>
#import <objc/message.h>
#include <sys/sysctl.h>
#include <mach-o/dyld.h>
#include <signal.h>
#include <spawn.h>
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

@protocol CLSimulationLocationProtocol
- (void)startLocationSimulation;
- (void)stopLocationSimulation;
- (void)appendSimulatedLocations:(NSArray *)locations;
- (void)clearSimulatedLocations;
- (void)setLocationDeliveryBehavior:(unsigned char)behavior;
- (void)setLocationRepeatBehavior:(unsigned char)behavior;
@end

/*
 * -[NSXPCConnection initWithMachServiceName:options:] is marked unavailable on iOS in the SDK but exists in the
 * runtime (iOS daemons use it): called through objc_msgSend. init returns self (+1, consuming the alloc): ARC's view
 * (+0 result retained, `a` released) balances to one owner. NSXPCConnectionPrivileged = 1 << 12.
 */
static NSXPCConnection *mach_connection(NSString *name, NSUInteger options)
{
	id a = [NSXPCConnection alloc];
	NSXPCConnection *(*f)(id, SEL, NSString *, NSUInteger) = (NSXPCConnection * (*)(id, SEL, NSString *, NSUInteger))objc_msgSend;
	return f(a, NSSelectorFromString(@"initWithMachServiceName:options:"), name, options);
}

static NSXPCConnection *conn;
static int started, lookup_privileged, connects, invalidations;
static unsigned long sent, sent_said, xpc_errors;
static CFAbsoluteTime last_sent, connected_at;

static void say(const char *fmt, ...)
{
	char l[200];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(l, sizeof(l), fmt, ap);
	va_end(ap);
	printf("%s\n", l);
	fflush(stdout);
}

static id<CLSimulationLocationProtocol> proxy(void)
{
	if (!conn) {
		connects++;
		conn = mach_connection(@"com.apple.locationd.simulation", lookup_privileged ? (NSUInteger)1 << 12 : 0);
		NSXPCInterface *i = [NSXPCInterface interfaceWithProtocol:@protocol(CLSimulationLocationProtocol)];
		NSSet *cls = [NSSet setWithObjects:[NSArray class], [CLLocation class], nil];
		[i setClasses:cls forSelector:@selector(appendSimulatedLocations:) argumentIndex:0 ofReply:NO];
		conn.remoteObjectInterface = i;
		NSXPCConnection *me = conn;
		conn.interruptionHandler = ^{
			dispatch_async(dispatch_get_main_queue(), ^{
				say("xpc interrupted (locationd restarted?): reconnect at the next fix");
				if (conn == me) {
					[me invalidate];
					conn = nil;
					started = 0;
				}
			});
		};
		conn.invalidationHandler = ^{
			dispatch_async(dispatch_get_main_queue(), ^{
				if (conn != me)
					return;
				invalidations++;
				say("xpc invalidated after %.1f s (%s lookup, %lu sent): refused or no such service; next: %s lookup",
				    CFAbsoluteTimeGetCurrent() - connected_at, lookup_privileged ? "privileged" : "default", sent,
				    lookup_privileged ? "default" : "privileged");
				conn = nil;
				started = 0;
				lookup_privileged = !lookup_privileged;
			});
		};
		[conn resume];
		connected_at = CFAbsoluteTimeGetCurrent();
		id<CLSimulationLocationProtocol> p = [conn remoteObjectProxyWithErrorHandler:^(NSError *e) {
			xpc_errors++;
			if (xpc_errors <= 3)
				say("xpc error %ld (%s)", (long)e.code, e.domain.UTF8String);
		}];
		[p stopLocationSimulation];
		[p clearSimulatedLocations];
		[p setLocationDeliveryBehavior:0];
		[p setLocationRepeatBehavior:1];
		say("xpc com.apple.locationd.simulation opened (%s lookup, connection %d): direct delivery, repeat the last fix",
		    lookup_privileged ? "privileged" : "default", connects);
		NSXPCConnection *c0 = conn;
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
			if (conn == c0)
				say("xpc still open 5 s later: locationd accepted the client (entitlement seen)");
		});
	}
	return [conn remoteObjectProxyWithErrorHandler:^(NSError *e) {
		xpc_errors++;
		if (xpc_errors <= 3)
			say("xpc error %ld (%s)", (long)e.code, e.domain.UTF8String);
	}];
}

static int net_said;

static void on_fix(const char *l)
{
	double lat, lon, alt, hunc, spd, crs;
	unsigned sats = 0;
	int net = !strncmp(l, "NET ", 4);
	if (!net && strncmp(l, "FIX ", 4))
		return;
	if (sscanf(l + 4, "%lf %lf %lf %lf %lf %lf %u", &lat, &lon, &alt, &hunc, &spd, &crs, &sats) < 6)
		return;
	if (!(lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180))
		return;
	BOOL has_alt = alt > -99000.0;
	CLLocation *loc = [[CLLocation alloc] initWithCoordinate:CLLocationCoordinate2DMake(lat, lon)
							altitude:has_alt ? alt : 0
					      horizontalAccuracy:hunc > 0 ? hunc : 50
						verticalAccuracy:has_alt ? (hunc > 0 ? hunc * 1.5 : 75) : -1
							  course:crs >= 0 && crs < 360 && spd > 0.5 ? crs : -1
							   speed:spd >= 0 ? spd : -1
						       timestamp:[NSDate date]];
	id<CLSimulationLocationProtocol> p = proxy();
	[p appendSimulatedLocations:@[ loc ]];
	if (!started) {
		[p startLocationSimulation];
		started = 1;
		if (net)
			say("network position sent (IP geolocation, approximate +-%.0f km): simulation started", hunc / 1000.0);
		else
			say("first location of this connection sent (%u satellites used): simulation started", sats);
	} else if (net && !net_said) {
		say("network position sent again (approximate)");
	}
	if (net)
		net_said = 1;
	sent++;
	last_sent = CFAbsoluteTimeGetCurrent();
}

/* Location Services on + Maps/Weather allowed while in use (what Settings does). Run in a CHILD process
 * (`gnss-ios --auth`, 30 s at most): a hang or a crash in CoreLocation never stops the feeder of locationd. Selectors looked
 * up at run time: absent ones are said, never called. Its lines go to the same pipe (wland relays them). */
extern char **environ;

static void authorize(void)
{
	char args[1024] = "";
	size_t n = sizeof(args) - 1;
	sysctlbyname("kern.bootargs", args, &n, NULL, 0);
	if (strstr(args, "davincigpsauth=0")) {
		say("authorization: left alone (davincigpsauth=0)");
		return;
	}
	char self[1024];
	uint32_t sn = sizeof(self);
	if (_NSGetExecutablePath(self, &sn)) {
		say("authorization: own path unknown: not done");
		return;
	}
	char *av[] = { self, "--auth", NULL };
	pid_t pid;
	int e = posix_spawn(&pid, self, NULL, NULL, av, environ);
	if (e)
		say("authorization: child not started: %s", strerror(e));
}

static void authorize_child(void)
{
	alarm(30);
	{
		Class C = [CLLocationManager class];
		BOOL on = [CLLocationManager locationServicesEnabled];
		SEL sen = NSSelectorFromString(@"setLocationServicesEnabled:");
		if (!on && [C respondsToSelector:sen]) {
			((void (*)(id, SEL, BOOL))objc_msgSend)(C, sen, YES);
			usleep(1500000);
			say("location services: were off, switched on -> %s", [CLLocationManager locationServicesEnabled] ? "on" : "STILL OFF");
		} else {
			say("location services: %s%s", on ? "on" : "off", on ? "" : " (setLocationServicesEnabled: absent)");
		}
		SEL sget = NSSelectorFromString(@"authorizationStatusForBundleIdentifier:");
		SEL sset = NSSelectorFromString(@"setAuthorizationStatusByType:forBundleIdentifier:");
		for (NSString *bid in @[ @"com.apple.Maps", @"com.apple.weather" ]) {	/* Plans, Meteo */
			int before = -1, after = -1;
			if ([C respondsToSelector:sget])
				before = ((int (*)(id, SEL, NSString *))objc_msgSend)(C, sget, bid);
			if (before != 3 && before != 4 && [C respondsToSelector:sset]) {
				((void (*)(id, SEL, int, NSString *))objc_msgSend)(C, sset, 4, bid);	/* 4 = when in use */
				usleep(1000000);
				if ([C respondsToSelector:sget])
					after = ((int (*)(id, SEL, NSString *))objc_msgSend)(C, sget, bid);
				say("%s authorization %d -> %d (4 = while in use)", bid.UTF8String, before, after);
			} else {
				say("%s authorization %d (3 always, 4 while in use)%s", bid.UTF8String, before,
				    [C respondsToSelector:sset] ? "" : "; setAuthorizationStatusByType:forBundleIdentifier: absent");
			}
		}
	}
}

int main(int argc, char **argv)
{
	@autoreleasepool {
		setvbuf(stdout, NULL, _IOLBF, 0);
		if (argc > 1 && !strcmp(argv[1], "--auth")) {
			authorize_child();
			return 0;
		}
		signal(SIGCHLD, SIG_IGN);	/* the --auth child is reaped by the kernel */
		const char *path = argc > 1 ? argv[1] : "/private/var/run/gnss-ios.sock";
		int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
		struct sockaddr_un a;
		memset(&a, 0, sizeof(a));
		a.sun_family = AF_UNIX;
		snprintf(a.sun_path, sizeof(a.sun_path), "%s", path);
		unlink(path);
		if (fd < 0 || bind(fd, (struct sockaddr *)&a, sizeof(a))) {
			say("cannot listen on %s: %s", path, strerror(errno));
			return 1;
		}
		chmod(path, 0600);
		say("gnss-ios gps2 up (pid %d, uid %d): listening on %s", (int)getpid(), (int)getuid(), path);
		(void)proxy();		/* open the XPC at once: its lines prove the path before any fix */
		authorize();
		dispatch_source_t rd = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, (uintptr_t)fd, 0,
							      dispatch_get_main_queue());
		dispatch_source_set_event_handler(rd, ^{
			char b[256];
			ssize_t r;
			while ((r = recv(fd, b, sizeof(b) - 1, MSG_DONTWAIT)) > 0) {
				b[r] = 0;
				on_fix(b);
			}
		});
		dispatch_resume(rd);
		dispatch_source_t tick = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
		dispatch_source_set_timer(tick, dispatch_time(DISPATCH_TIME_NOW, 60 * NSEC_PER_SEC), 60 * NSEC_PER_SEC,
					  NSEC_PER_SEC);
		dispatch_source_set_event_handler(tick, ^{
			if (sent != sent_said) {
				say("%lu locations sent (%lu this minute), last %.0f s ago; xpc %s, %d invalidation(s)", sent,
				    sent - sent_said, CFAbsoluteTimeGetCurrent() - last_sent, conn ? "open" : "closed",
				    invalidations);
				sent_said = sent;
			}
		});
		dispatch_resume(tick);
		dispatch_main();
	}
	return 0;
}
