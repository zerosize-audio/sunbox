// Opens the installed Audio Unit's editor the way Logic does and drags the
// resize grip outward and back in: au_resize <subtype> <manufacturer>
#import <AudioToolbox/AudioToolbox.h>
#import <AudioUnit/AUCocoaUIView.h>
#import <Cocoa/Cocoa.h>
#import <objc/runtime.h>

// CI's virtual Mac has no graphics card, and the editor asks for one: here
// the software renderer has to do.
static id (*pixelFormat)(id, SEL, const uint32_t *);
static id anyRenderer(id self, SEL name, const uint32_t *wanted) {
    uint32_t attributes[64] = {0};
    for (int n = 0; *wanted && n < 63; wanted++)
        if (*wanted != NSOpenGLPFAAccelerated) attributes[n++] = *wanted;
    return pixelFormat(self, name, attributes);
}

static void check(BOOL ok, NSString *what) {
    printf("%s: %s\n", ok ? "ok" : "FAILED", what.UTF8String);
    if (!ok) exit(1);
}

static void run(double seconds) {
    [NSRunLoop.currentRunLoop runUntilDate:[NSDate dateWithTimeIntervalSinceNow:seconds]];
}

static OSType code(const char *s) {
    return (OSType)s[0] << 24 | (OSType)s[1] << 16 | (OSType)s[2] << 8 | (OSType)s[3];
}

// `at` is measured from the editor's top left corner, as the pointer would be.
static NSPoint inWindow(NSView *view, NSPoint at) {
    if (!view.isFlipped) at.y = view.bounds.size.height - at.y;
    return [view convertPoint:at toView:nil];
}

static NSEvent *mouse(NSEventType type, NSView *view, NSPoint at) {
    return [NSEvent mouseEventWithType:type
                              location:inWindow(view, at)
                         modifierFlags:0
                             timestamp:NSProcessInfo.processInfo.systemUptime
                          windowNumber:view.window.windowNumber
                               context:nil
                           eventNumber:0
                            clickCount:1
                              pressure:1];
}

static NSEvent *leaving(NSView *view, NSPoint at) {
    return [NSEvent enterExitEventWithType:NSEventTypeMouseExited
                                  location:inWindow(view, at)
                             modifierFlags:0
                                 timestamp:NSProcessInfo.processInfo.systemUptime
                              windowNumber:view.window.windowNumber
                                   context:nil
                               eventNumber:0
                            trackingNumber:0
                                  userData:NULL];
}

static void drag(NSView *outer, NSView *editor, double factor) {
    NSSize from = outer.frame.size;
    NSPoint grip = {from.width - 5, from.height - 5};
    NSPoint to = {round(from.width * factor), round(from.height * factor)};
    [editor mouseMoved:mouse(NSEventTypeMouseMoved, editor, grip)];
    run(0.2);
    [editor mouseDown:mouse(NSEventTypeLeftMouseDown, editor, grip)];
    run(0.1);
    for (int i = 1; i <= 12; i++) {
        double k = i / 12.0;
        NSPoint at = {grip.x + (to.x - grip.x) * k, grip.y + (to.y - grip.y) * k};
        // macOS says so once the pointer is over the edge, button or not.
        if (i == 2 && factor > 1) [editor mouseExited:leaving(editor, at)];
        [editor mouseDragged:mouse(NSEventTypeLeftMouseDragged, editor, at)];
        run(0.05);
    }
    // Held still, the size has to stay where it is.
    run(0.5);
    NSSize size = outer.frame.size, inner = editor.frame.size;
    [editor mouseUp:mouse(NSEventTypeLeftMouseUp, editor, to)];
    run(0.3);
    printf("%g x %g, dragged to %g x %g: %g x %g, editor %g x %g\n", from.width, from.height, to.x,
           to.y, size.width, size.height, inner.width, inner.height);
    check(fabs(size.width - to.x) <= 3 && fabs(size.height - to.y) <= 3, @"the corner is under the pointer");
    check(NSEqualSizes(size, inner), @"the editor fills the host's view");
    check(NSEqualSizes(size, outer.frame.size), @"the size stays after the release");
    check(NSEqualSizes(size, outer.window.contentView.frame.size), @"the host's window follows");
}

int main(int argc, char **argv) {
    @autoreleasepool {
        Method method = class_getInstanceMethod(NSOpenGLPixelFormat.class, @selector(initWithAttributes:));
        pixelFormat = (void *)method_setImplementation(method, (IMP)anyRenderer);
        [NSApplication sharedApplication];
        NSApp.activationPolicy = NSApplicationActivationPolicyAccessory;

        AudioComponentDescription wanted = {kAudioUnitType_MusicDevice, code(argv[1]), code(argv[2]), 0, 0};
        AudioComponent component = AudioComponentFindNext(NULL, &wanted);
        check(component != NULL, @"the component is registered");
        AudioUnit unit;
        check(AudioComponentInstanceNew(component, &unit) == noErr, @"it opens");
        check(AudioUnitInitialize(unit) == noErr, @"it initializes");

        AudioUnitCocoaViewInfo info;
        UInt32 bytes = sizeof info;
        check(AudioUnitGetProperty(unit, kAudioUnitProperty_CocoaUI, kAudioUnitScope_Global, 0, &info, &bytes) == noErr,
              @"it has an editor");
        NSBundle *bundle = [NSBundle bundleWithURL:(__bridge NSURL *)info.mCocoaAUViewBundleLocation];
        Class factory = [bundle classNamed:(__bridge NSString *)info.mCocoaAUViewClass[0]];
        NSView *outer = [[factory new] uiViewForAudioUnit:unit withSize:NSMakeSize(800, 600)];
        check(outer != nil, @"the editor opens");

        NSWindow *window = [[NSWindow alloc] initWithContentRect:outer.frame
                                                       styleMask:NSWindowStyleMaskBorderless
                                                         backing:NSBackingStoreBuffered
                                                           defer:NO];
        window.releasedWhenClosed = NO;
        window.contentView.autoresizesSubviews = NO;
        [window.contentView addSubview:outer];
        // Logic's window follows the view's frame.
        outer.postsFrameChangedNotifications = YES;
        [NSNotificationCenter.defaultCenter addObserverForName:NSViewFrameDidChangeNotification
                                                        object:outer
                                                         queue:nil
                                                    usingBlock:^(NSNotification *note) {
                                                        [window setContentSize:outer.frame.size];
                                                    }];
        [window orderFrontRegardless];
        run(1.5);

        NSView *editor = outer.subviews.firstObject;
        check(editor != nil && NSEqualSizes(editor.frame.size, outer.frame.size), @"the editor fills the view");
        drag(outer, editor, 1.25);
        drag(outer, editor, 0.8);

        [outer removeFromSuperview];
        outer = nil;
        run(0.3);
        AudioUnitUninitialize(unit);
        check(AudioComponentInstanceDispose(unit) == noErr, @"it closes");
    }
    return 0;
}
