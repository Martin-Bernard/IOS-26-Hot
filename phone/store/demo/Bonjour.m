/*
 * Bonjour: tiny open-source demo app for the Mi 9T "davinci" port (IOS-26-Hot fork).
 * Plain UIKit, no Metal of its own, no network, no account, no data kept.
 * Built unencrypted (cryptid 0) by phone/store/demo/build.sh into Bonjour.ipa, so that HotStore /
 * hotstored (Wi-Fi dropzone :29172 or "Install from Device Storage") can install and open it.
 * Same licence as the repository.
 */
#import <UIKit/UIKit.h>
#include <unistd.h>

@interface BJViewController : UIViewController
@property (nonatomic, strong) UILabel *clock;
@property (nonatomic, strong) UILabel *counter;
@property (nonatomic, assign) NSUInteger taps;
@property (nonatomic, strong) NSTimer *timer;
@end

@implementation BJViewController

- (void)viewDidLoad
{
	[super viewDidLoad];
	self.view.backgroundColor = [UIColor colorWithRed:0.05 green:0.42 blue:0.30 alpha:1.0];

	UILabel *title = [[UILabel alloc] init];
	title.text = @"Bonjour davinci";
	title.font = [UIFont systemFontOfSize:40 weight:UIFontWeightBold];
	title.textColor = [UIColor whiteColor];
	title.textAlignment = NSTextAlignmentCenter;
	title.adjustsFontSizeToFitWidth = YES;

	UILabel *sub = [[UILabel alloc] init];
	sub.text = @"App libre installee sans compte Apple\n(HotStore, Mi 9T sous iOS 26)";
	sub.numberOfLines = 0;
	sub.font = [UIFont systemFontOfSize:18 weight:UIFontWeightMedium];
	sub.textColor = [UIColor colorWithWhite:1.0 alpha:0.85];
	sub.textAlignment = NSTextAlignmentCenter;

	_clock = [[UILabel alloc] init];
	_clock.font = [UIFont monospacedDigitSystemFontOfSize:44 weight:UIFontWeightSemibold];
	_clock.textColor = [UIColor whiteColor];
	_clock.textAlignment = NSTextAlignmentCenter;

	_counter = [[UILabel alloc] init];
	_counter.font = [UIFont systemFontOfSize:20 weight:UIFontWeightRegular];
	_counter.textColor = [UIColor whiteColor];
	_counter.textAlignment = NSTextAlignmentCenter;
	_counter.text = @"Touches : 0";

	UIButton *btn = [UIButton buttonWithType:UIButtonTypeSystem];
	[btn setTitle:@"Toucher" forState:UIControlStateNormal];
	btn.titleLabel.font = [UIFont systemFontOfSize:24 weight:UIFontWeightSemibold];
	[btn setTitleColor:[UIColor colorWithRed:0.05 green:0.42 blue:0.30 alpha:1.0] forState:UIControlStateNormal];
	btn.backgroundColor = [UIColor whiteColor];
	btn.layer.cornerRadius = 28;
	[btn addTarget:self action:@selector(tapped) forControlEvents:UIControlEventTouchUpInside];

	UIStackView *stack = [[UIStackView alloc] initWithArrangedSubviews:@[ title, sub, _clock, _counter, btn ]];
	stack.axis = UILayoutConstraintAxisVertical;
	stack.spacing = 24;
	stack.alignment = UIStackViewAlignmentFill;
	stack.translatesAutoresizingMaskIntoConstraints = NO;
	[self.view addSubview:stack];
	[NSLayoutConstraint activateConstraints:@[
		[stack.centerYAnchor constraintEqualToAnchor:self.view.centerYAnchor],
		[stack.leadingAnchor constraintEqualToAnchor:self.view.leadingAnchor constant:28],
		[stack.trailingAnchor constraintEqualToAnchor:self.view.trailingAnchor constant:-28],
		[btn.heightAnchor constraintEqualToConstant:56],
	]];

	[self tick];
	_timer = [NSTimer scheduledTimerWithTimeInterval:1.0 target:self selector:@selector(tick) userInfo:nil repeats:YES];
	NSLog(@"BONJOUR: demo app on screen (pid %d)", getpid());
}

- (void)tick
{
	NSDateFormatter *f = [[NSDateFormatter alloc] init];
	f.dateFormat = @"HH:mm:ss";
	self.clock.text = [f stringFromDate:[NSDate date]];
}

- (void)tapped
{
	self.taps++;
	self.counter.text = [NSString stringWithFormat:@"Touches : %lu", (unsigned long)self.taps];
	CGFloat h = (CGFloat)((self.taps * 47) % 360) / 360.0;
	self.view.backgroundColor = [UIColor colorWithHue:h saturation:0.75 brightness:0.45 alpha:1.0];
}

@end

@interface BJAppDelegate : UIResponder <UIApplicationDelegate>
@property (nonatomic, strong) UIWindow *window;
@end

@implementation BJAppDelegate

- (BOOL)application:(UIApplication *)application didFinishLaunchingWithOptions:(NSDictionary *)launchOptions
{
	(void)application; (void)launchOptions;
	self.window = [[UIWindow alloc] initWithFrame:[UIScreen mainScreen].bounds];
	self.window.rootViewController = [[BJViewController alloc] init];
	[self.window makeKeyAndVisible];
	return YES;
}

@end

int main(int argc, char *argv[])
{
	@autoreleasepool {
		return UIApplicationMain(argc, argv, nil, NSStringFromClass([BJAppDelegate class]));
	}
}
