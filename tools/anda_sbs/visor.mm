// Recibe PNG completos por SSH. Nunca abre una ventana en la pantalla interna.
#import <Cocoa/Cocoa.h>
#include <initializer_list>

static NSScreen *viture() {
    for (NSScreen *s in NSScreen.screens)
        if ([s.localizedName.uppercaseString containsString:@"VITURE"] &&
            !CGDisplayIsBuiltin([s.deviceDescription[@"NSScreenNumber"] unsignedIntValue]))
            return s;
    return nil;
}

static bool ready(NSScreen *s,int h) {
    if (!s) return false;
    auto idn=[s.deviceDescription[@"NSScreenNumber"] unsignedIntValue];
    return !CGDisplayIsInMirrorSet(idn) && s.frame.size.width==3840 &&
        s.frame.size.height==h && s.backingScaleFactor==1;
}

int main(int argc,char **argv) {
    @autoreleasepool {
        [NSApplication sharedApplication];
        NSScreen *s=viture();
        if (argc==1) {
            if (!s) return 1;
            printf("%.0f %.0f\n",s.frame.size.width,s.frame.size.height);
            return 0;
        }
        if (!strcmp(argv[1],"extend")) {
            if (!s) return 1;
            auto target=[s.deviceDescription[@"NSScreenNumber"] unsignedIntValue];
            if (!CGDisplayIsInMirrorSet(target)) return 0;
            CGDirectDisplayID ids[3], internal=0;
            uint32_t n=0;
            if (CGGetOnlineDisplayList(3,ids,&n) || n!=2) return 3;
            for (auto d : {ids[0],ids[1]}) if (CGDisplayIsBuiltin(d)) internal=d;
            if (!internal) return 3;
            CGDisplayConfigRef cfg;
            if (CGBeginDisplayConfiguration(&cfg)) return 3;
            if (CGConfigureDisplayMirrorOfDisplay(cfg,internal,kCGNullDirectDisplay) ||
                CGConfigureDisplayMirrorOfDisplay(cfg,target,kCGNullDirectDisplay) ||
                CGConfigureDisplayOrigin(cfg,internal,0,0) ||
                CGConfigureDisplayOrigin(cfg,target,CGDisplayPixelsWide(internal),0)) {
                CGCancelDisplayConfiguration(cfg);
                return 3;
            }
            return CGCompleteDisplayConfiguration(cfg,kCGConfigureForSession)!=kCGErrorSuccess;
        }
        int h=atoi(argv[1]);
        if (!ready(s,h)) return 2;
        NSWindow *w=[[NSWindow alloc] initWithContentRect:NSMakeRect(0,0,3840,h)
            styleMask:NSWindowStyleMaskBorderless backing:NSBackingStoreBuffered defer:NO screen:s];
        w.backgroundColor=NSColor.blackColor;
        w.level=NSStatusWindowLevel+1;
        w.collectionBehavior=NSWindowCollectionBehaviorCanJoinAllSpaces;
        NSImageView *view=[[NSImageView alloc] initWithFrame:w.contentView.bounds];
        view.imageScaling=NSImageScaleAxesIndependently;
        w.contentView=view;
        [w orderFrontRegardless];
        [NSTimer scheduledTimerWithTimeInterval:.5 repeats:YES block:^(NSTimer *timer){
            if (!ready(w.screen,h) || w.screen!=viture()) [NSApp terminate:nil];
        }];
        dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED,0),^{
            uint32_t n;
            while (fread(&n,4,1,stdin)==1) {
                @autoreleasepool {
                    n=ntohl(n);
                    if (n>32000000) break;
                    NSMutableData *data=[NSMutableData dataWithLength:n];
                    if (fread(data.mutableBytes,1,n,stdin)!=n) break;
                    dispatch_sync(dispatch_get_main_queue(),^{
                        NSImage *image=[[NSImage alloc] initWithData:data];
                        if (!image || image.size.width!=3840 || image.size.height!=h)
                            [NSApp terminate:nil];
                        view.image=image;
                        [view display];
                    });
                }
            }
            dispatch_async(dispatch_get_main_queue(),^{ [NSApp terminate:nil]; });
        });
        [NSApp run];
    }
}
