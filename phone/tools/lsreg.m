/*
 * lsreg: LaunchServices registration on the phone (no uicache on iOS).
 *   lsreg APP_PATH...        register apps (e.g. /Applications/Calculator.app)
 *   lsreg -u APP_PATH...     unregister
 *   lsreg -r                 rebuild the app databases (system + internal + user)
 *   lsreg -l                 list installed apps: bundle id, type, path
 *   lsreg -p APPEX...        register plugins (.appex) by themselves
 *   lsreg -n APP_PATH...     davinci: register ONE new app from a dictionary (registerApplicationDictionary:, the
 *                            uicache/TrollStore way: Info.plist + the executable's own entitlements, System app,
 *                            not containerized), then look it up. On iOS 26 `lsreg APP` returns 0 for an app
 *                            LaunchServices does not know yet (upstream HANDOFF), so a new app needed `lsreg -r`
 *                            (a full rebuild: ~35 s on the Mi 9T, SpringBoard frozen meanwhile).
 *   lsreg -q BUNDLE_ID...    davinci: look an app up (LSApplicationRecord, no placeholder): exit 0 when all known
 * Signed with com.apple.migrationpluginwrapper's entitlements.
 */
#import <Foundation/Foundation.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <dlfcn.h>
#include <sys/time.h>
#include <libkern/OSByteOrder.h>
#include <mach-o/fat.h>
#include <mach-o/loader.h>
#include <objc/runtime.h>

@interface LSApplicationWorkspace : NSObject
+ (instancetype)defaultWorkspace;
- (BOOL)registerApplication:(NSURL *)url;
- (BOOL)registerApplicationDictionary:(NSDictionary *)dict;
- (BOOL)unregisterApplication:(NSURL *)url;
- (BOOL)registerPlugin:(NSURL *)url;
- (BOOL)_LSPrivateRebuildApplicationDatabasesForSystemApps:(BOOL)s internal:(BOOL)i user:(BOOL)u;
- (NSArray *)allInstalledApplications;
@end

@interface LSApplicationProxy : NSObject
+ (instancetype)applicationProxyForIdentifier:(NSString *)bid;
- (NSString *)applicationIdentifier;
- (NSString *)applicationType;
- (NSURL *)bundleURL;
- (BOOL)isPlaceholder;
@end

@interface LSApplicationRecord : NSObject
- (instancetype)initWithBundleIdentifier:(NSString *)bid allowPlaceholder:(BOOL)p error:(NSError **)e;
- (NSURL *)URL;
@end

static long long now_ms(void)
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	return (long long)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

/* the entitlements XML blob (0xfade7171) of a thin arm64 or fat Mach-O, or nil */
static NSDictionary *read_entitlements(NSString *exe)
{
	NSData *d = [NSData dataWithContentsOfFile:exe options:NSDataReadingMappedIfSafe error:nil];
	const uint8_t *b = d.bytes;
	size_t n = d.length, base = 0;
	if (n < sizeof(struct mach_header_64)) return nil;
	uint32_t magic = *(const uint32_t *)b;
	if (magic == FAT_CIGAM || magic == FAT_MAGIC) {
		uint32_t nfat = OSSwapBigToHostInt32(((const struct fat_header *)b)->nfat_arch);
		const struct fat_arch *fa = (const struct fat_arch *)(b + sizeof(struct fat_header));
		if (nfat > 16 || sizeof(struct fat_header) + nfat * sizeof(struct fat_arch) > n) return nil;
		for (uint32_t i = 0; i < nfat; i++) {
			if ((cpu_type_t)OSSwapBigToHostInt32((uint32_t)fa[i].cputype) == CPU_TYPE_ARM64) {
				base = OSSwapBigToHostInt32(fa[i].offset);
				break;
			}
		}
	}
	if (base + sizeof(struct mach_header_64) > n) return nil;
	const struct mach_header_64 *mh = (const struct mach_header_64 *)(b + base);
	if (mh->magic != MH_MAGIC_64) return nil;
	size_t off = base + sizeof(*mh);
	uint64_t csOff = 0, csSize = 0;
	for (uint32_t i = 0; i < mh->ncmds && off + sizeof(struct load_command) <= n; i++) {
		const struct load_command *lc = (const struct load_command *)(b + off);
		if (lc->cmdsize < sizeof(struct load_command)) return nil;
		if (lc->cmd == LC_CODE_SIGNATURE && off + sizeof(struct linkedit_data_command) <= n) {
			const struct linkedit_data_command *l = (const struct linkedit_data_command *)lc;
			csOff = base + l->dataoff;
			csSize = l->datasize;
		}
		off += lc->cmdsize;
	}
	if (csSize < 12 || csOff + csSize > n) return nil;
	const uint8_t *sb = b + csOff;
	if (OSSwapBigToHostInt32(*(const uint32_t *)sb) != 0xfade0cc0) return nil;
	uint32_t count = OSSwapBigToHostInt32(*(const uint32_t *)(sb + 8));
	if (count > 64 || 12 + (uint64_t)count * 8 > csSize) return nil;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t bo = OSSwapBigToHostInt32(*(const uint32_t *)(sb + 12 + i * 8 + 4));
		if ((uint64_t)bo + 8 > csSize) continue;
		if (OSSwapBigToHostInt32(*(const uint32_t *)(sb + bo)) != 0xfade7171) continue;
		uint32_t bl = OSSwapBigToHostInt32(*(const uint32_t *)(sb + bo + 4));
		if (bl < 8 || (uint64_t)bo + bl > csSize) return nil;
		NSData *xml = [NSData dataWithBytes:sb + bo + 8 length:bl - 8];
		id pl = [NSPropertyListSerialization propertyListWithData:xml options:0 format:NULL error:nil];
		return [pl isKindOfClass:[NSDictionary class]] ? pl : nil;
	}
	return nil;
}

static NSString *slug(NSString *raw)
{
	NSMutableString *out = [NSMutableString string];
	for (NSUInteger i = 0; i < raw.length; i++) {
		unichar c = [raw characterAtIndex:i];
		BOOL ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
		[out appendFormat:@"%C", ok ? c : (unichar)'_'];
	}
	return out.length ? out : @"app";
}

/* 1 = LaunchServices knows the app (not as a placeholder), with its path in *where */
static int lookup(NSString *bid, NSString **where)
{
	Class R = NSClassFromString(@"LSApplicationRecord");
	if (R && [R instancesRespondToSelector:@selector(initWithBundleIdentifier:allowPlaceholder:error:)]) {
		NSError *e = nil;
		id rec = [[R alloc] initWithBundleIdentifier:bid allowPlaceholder:NO error:&e];
		if (rec) {
			NSURL *u = [rec respondsToSelector:@selector(URL)] ? [rec URL] : nil;
			if (where) *where = u.path ?: @"?";
			return 1;
		}
		if (where) *where = [NSString stringWithFormat:@"absent (%@ %ld)", e.domain ?: @"", (long)e.code];
		return 0;
	}
	LSApplicationProxy *p = [NSClassFromString(@"LSApplicationProxy") applicationProxyForIdentifier:bid];
	if (p.bundleURL && !p.isPlaceholder) {
		if (where) *where = p.bundleURL.path;
		return 1;
	}
	if (where) *where = @"absent (proxy)";
	return 0;
}

static int register_dict(LSApplicationWorkspace *ws, const char *arg)
{
	NSString *path = [[NSString stringWithUTF8String:arg] stringByStandardizingPath];
	NSDictionary *info = [NSDictionary dictionaryWithContentsOfFile:[path stringByAppendingPathComponent:@"Info.plist"]];
	NSString *bid = [info[@"CFBundleIdentifier"] isKindOfClass:[NSString class]] ? info[@"CFBundleIdentifier"] : nil;
	NSString *exe = [info[@"CFBundleExecutable"] isKindOfClass:[NSString class]] ? info[@"CFBundleExecutable"] : nil;
	if (!bid || !exe) {
		printf("register-dict %s -> 0 (no CFBundleIdentifier/CFBundleExecutable)\n", arg);
		return 0;
	}
	if (![ws respondsToSelector:@selector(registerApplicationDictionary:)]) {
		printf("register-dict %s -> 0 (registerApplicationDictionary: missing)\n", arg);
		return 0;
	}
	NSMutableDictionary *d = [NSMutableDictionary dictionary];
	NSDictionary *ents = read_entitlements([path stringByAppendingPathComponent:exe]);
	if (ents) d[@"Entitlements"] = ents;
	d[@"ApplicationType"] = @"System";		/* it lives in /Applications, as lsreg -r registers it */
	d[@"CFBundleIdentifier"] = bid;
	d[@"CodeInfoIdentifier"] = bid;
	d[@"CompatibilityState"] = @0;
	d[@"IsContainerized"] = @NO;
	NSString *cont = [@"/private/var/mobile/Containers/Data/Application" stringByAppendingPathComponent:slug(bid)];
	if ([[NSFileManager defaultManager] fileExistsAtPath:cont]) d[@"Container"] = cont;	/* made by hotstored */
	d[@"EnvironmentVariables"] = @{ @"CFFIXED_USER_HOME": @"/var/mobile", @"HOME": @"/var/mobile", @"TMPDIR": @"/var/tmp" };
	d[@"IsDeletable"] = @NO;			/* removal goes through HotStore, not installd */
	d[@"Path"] = path;
	d[@"SignerOrganization"] = @"Apple Inc.";
	d[@"SignatureVersion"] = @132352;
	d[@"SignerIdentity"] = @"Apple iPhone OS Application Signing";
	d[@"IsAdHocSigned"] = @YES;
	d[@"LSInstallType"] = @1;
	d[@"HasMIDBasedSINF"] = @0;
	d[@"MissingSINF"] = @0;
	d[@"FamilyID"] = @0;
	d[@"IsOnDemandInstallCapable"] = @0;
	NSMutableDictionary *groups = [NSMutableDictionary dictionary];
	id gl = ents[@"com.apple.security.application-groups"];
	for (id g in ([gl isKindOfClass:[NSArray class]] ? gl : @[])) {
		if (![g isKindOfClass:[NSString class]]) continue;
		NSString *gp = [@"/private/var/mobile/Containers/Shared/AppGroup" stringByAppendingPathComponent:slug(g)];
		if ([[NSFileManager defaultManager] fileExistsAtPath:gp]) groups[g] = gp;
	}
	if (groups.count) d[@"GroupContainers"] = groups;
	long long t0 = now_ms();
	BOOL ok = [ws registerApplicationDictionary:d];
	long long t1 = now_ms();
	NSString *where = nil;
	int found = lookup(bid, &where);
	printf("register-dict %s (%s, uid %d, %lu entitlements) -> %d in %lld ms ; lookup -> %s %s (%lld ms)\n", path.UTF8String,
	       bid.UTF8String, (int)getuid(), (unsigned long)ents.count, ok, t1 - t0, found ? "found" : "NOT found",
	       where.UTF8String, now_ms() - t1);
	return found;
}

int main(int argc, char **argv)
{
	@autoreleasepool {
		if (getenv("LSREG_UID")) {	/* e.g. 501 = mobile, whose database SpringBoard uses */
			setgid(atoi(getenv("LSREG_UID")));
			setuid(atoi(getenv("LSREG_UID")));
		}
		LSApplicationWorkspace *ws = [NSClassFromString(@"LSApplicationWorkspace") defaultWorkspace];
		if (argc < 2) {
			fprintf(stderr, "usage: lsreg [-u] APP... | -n APP... | -q BUNDLE_ID... | -r | -l | -p APPEX...\n");
			return 2;
		}
		if (!strcmp(argv[1], "-r")) {
			long long t0 = now_ms();
			BOOL ok = [ws _LSPrivateRebuildApplicationDatabasesForSystemApps:YES internal:YES user:YES];
			printf("rebuild -> %d (uid %d, %lld ms)\n", ok, (int)getuid(), now_ms() - t0);
			return !ok;
		}
		if (!strcmp(argv[1], "-l")) {
			for (LSApplicationProxy *p in [ws allInstalledApplications])
				printf("%-45s %-8s %s%s\n", p.applicationIdentifier.UTF8String, p.applicationType.UTF8String,
				       p.bundleURL.path.UTF8String, p.isPlaceholder ? " (placeholder)" : "");
			return 0;
		}
		if (!strcmp(argv[1], "-p")) {
			int bad = 0;
			for (int i = 2; i < argc; i++) {
				NSURL *u = [NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[i]]];
				BOOL ok = [ws respondsToSelector:@selector(registerPlugin:)] ? [ws registerPlugin:u] : NO;
				printf("register plugin %s -> %d\n", argv[i], ok);
				bad += !ok;
			}
			return bad != 0;
		}
		if (!strcmp(argv[1], "-n")) {
			int bad = 0;
			for (int i = 2; i < argc; i++) bad += !register_dict(ws, argv[i]);
			return bad != 0;
		}
		if (!strcmp(argv[1], "-q")) {
			int bad = 0;
			for (int i = 2; i < argc; i++) {
				NSString *where = nil;
				int found = lookup([NSString stringWithUTF8String:argv[i]], &where);
				printf("lookup %s (uid %d) -> %s %s\n", argv[i], (int)getuid(), found ? "found" : "NOT found", where.UTF8String);
				bad += !found;
			}
			return bad != 0;
		}
		BOOL un = !strcmp(argv[1], "-u");
		int bad = 0;
		for (int i = un ? 2 : 1; i < argc; i++) {
			NSURL *u = [NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[i]]];
			BOOL ok = un ? [ws unregisterApplication:u] : [ws registerApplication:u];
			printf("%s %s -> %d\n", un ? "unregister" : "register", argv[i], ok);
			bad += !ok;
		}
		return bad != 0;
	}
}
