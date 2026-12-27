// SPDX-License-Identifier: MIT
// WindowServer frame pacing for NativeAdrenoMetalV2 on pipa: the ca-triple-buffer=1 and ca-free-wakeup=1 hooks from UniXNU's
// drivers/AdrenoMetal/NativeAdrenoMetalPlugin.mm (MIT), which is not loaded when pipa-metal-v2=1 picks the V2 bundle. pipa
// additions: the triple buffer also turns on when /private/var/tmp/nmv2-triple exists, and both note themselves in
// /private/var/tmp/nmv2-pacing.txt.


#include <Foundation/Foundation.h>
#include <objc/runtime.h>
#include <mach/mach_time.h>
#include <os/log.h>
#include <sys/sysctl.h>
#include <atomic>
#include <cstdlib>
#include <cstring>
namespace publish {
static const char *bootArgToken(const char *args, const char *prefix) {
    const size_t length = strlen(prefix);
    for (const char *at = args; (at = strstr(at, prefix)); at += length)
        if (at == args || at[-1] == ' ') return at;
    return nullptr;
}
static bool bootArgSet(const char *key) {
    char args[1100] = {};
    size_t size = sizeof args - 1;
    if (sysctlbyname("kern.bootargs", args, &size, nullptr, 0) != 0) return false;
    const char *at = bootArgToken(args, key);
    const size_t length = strlen(key);
    return at && (at[length] == 0 || at[length] == ' ');
}
}  // namespace publish
#include <dlfcn.h>
#include <unistd.h>
#include <cstdio>
// WindowServer's frame pacing, as macOS-DroidVM's plugin (24af265, kc253-kc292), each behind its boot argument.
//
// ca-triple-buffer=1 sets QuartzCore's debug option CA_FORCE_TRIPLE_BUFFERED_LATENCY (read by IOMFBDisplay::can_update_):
// CoreAnimation renders a frame ahead instead of starting each frame only after the last one's buffer came back, which it otherwise
// does whenever a frame took longer than a refresh (DroidVM: a heavy window drag from 56-60 to 61-67 frames a second).
__attribute__((constructor)) static void tripleBufferFromBootArgs() {
    // pipa: also on when /private/var/tmp/nmv2-triple exists at WindowServer start (the boot arguments are full).
    if (strcmp(getprogname(), "WindowServer") || !(publish::bootArgSet("ca-triple-buffer=1") || access("/private/var/tmp/nmv2-triple", F_OK) == 0)) return;
    auto setOption = reinterpret_cast<void (*)(unsigned, bool)>(dlsym(RTLD_DEFAULT, "CASetDebugOption"));
    auto optionName = reinterpret_cast<const char *(*)(unsigned)>(dlsym(RTLD_DEFAULT, "CAGetDebugOptionEnvVariableName"));
    // The option's index differs between QuartzCore builds, so it is found by its name.
    unsigned index = ~0u;
    for (unsigned i = 0; optionName && i < 1024; ++i) {
        const char *name = optionName(i);
        if (!name) break;
        if (!strcmp(name, "CA_FORCE_TRIPLE_BUFFERED_LATENCY")) { index = i; break; }
    }
    const bool set = setOption && index != ~0u;
    if (set) setOption(index, true);
    os_log(OS_LOG_DEFAULT, "NativeAdrenoMetal: CA_FORCE_TRIPLE_BUFFERED_LATENCY %{public}s (option %u)", set ? "set" : "not found", index);
    if (FILE *f = fopen("/private/var/tmp/nmv2-pacing.txt", "a")) { fprintf(f, "triple-buffer %s option %u\n", set ? "set" : "not found", index); fclose(f); }
}

// pipa timeline (stats builds): while /private/var/tmp/nmv2-timeline exists and nmv2-timeline.txt does not, WindowServer
// records update starts (B), wakeup answers (W: answer, grid) and command buffers (C: commit, submit, done, draws), then
// writes 6000 events to /private/var/tmp/nmv2-timeline.txt. Delete the .txt (as root) to record again.
#include <mutex>
struct NMV2Ev { char k; double t, a, b; unsigned d; };
static NMV2Ev gEv[6000]; static unsigned gEvN; static std::mutex gEvM; static double gEvCheck; static bool gEvOn;
extern "C" __attribute__((visibility("default"))) void nmv2_pipa_event(char k, double t, double a, double b, unsigned d) {
    std::lock_guard<std::mutex> g(gEvM);
    if (t - gEvCheck > 1.0) {
        gEvCheck = t;
        gEvOn = access("/private/var/tmp/nmv2-timeline", F_OK) == 0 && access("/private/var/tmp/nmv2-timeline.txt", F_OK) != 0;
        if (!gEvOn) gEvN = 0;
    }
    if (!gEvOn) return;
    gEv[gEvN++] = {k, t, a, b, d};
    if (gEvN == sizeof gEv / sizeof gEv[0]) {
        if (FILE *f = fopen("/private/var/tmp/nmv2-timeline.txt", "w")) {
            for (unsigned i = 0; i < gEvN; ++i) fprintf(f, "%c %.6f %.6f %.6f %u\n", gEv[i].k, gEv[i].t, gEv[i].a, gEv[i].b, gEv[i].d);
            fclose(f);
        }
        gEvN = 0; gEvOn = false;
    }
}
static double nmv2Now() { return (double)clock_gettime_nsec_np(CLOCK_UPTIME_RAW) * 1e-9; }
// ca-free-wakeup=1: SkyLight starts each WindowServer update at -[CAWindowServerDisplay nextWakeupTime], which QuartzCore puts on the
// refresh grid (the last VBL plus a frame), so an update that took 13 ms is followed by one at 16.7 ms. This answers the earlier of that
// and a refresh after the last update's start (-beginExternalUpdate:usingSoftwareRenderer:): the display shows a swap when it comes,
// not at a VBL. SkyLight adds its updater delay (0.5 ms) and updates at once only when the last update is more than 1.25 frames before
// the answer, so before the due time the answer is the due time less that delay, after it the least time 1.25 frames past the last
// start. Without an update in the last second the grid's answer stands. The refresh is vsync='s (120 by default).
// (Free-wakeup is also logged under "free wakeup on".) DroidVM: a heavy window drag from 60 to 96 frames a second.
static std::atomic<uint64_t> gUpdateBegan{0}, gLastAsk{0};
static double hostSeconds(uint64_t t) {
    static mach_timebase_info_data_t base;
    if (!base.denom) mach_timebase_info(&base);
    return (double)t * base.numer / base.denom / 1e9;
}
static uint64_t hostTicks(double seconds) {
    static mach_timebase_info_data_t base;
    if (!base.denom) mach_timebase_info(&base);
    return (uint64_t)(seconds * 1e9 * base.denom / base.numer);
}
__attribute__((constructor)) static void freeWakeupFromBootArgs() {
    if (strcmp(getprogname(), "WindowServer") || !publish::bootArgSet("ca-free-wakeup=1")) return;
    char args[1100] = {};
    size_t size = sizeof args - 1;
    unsigned hz = 120;
    if (sysctlbyname("kern.bootargs", args, &size, nullptr, 0) == 0)
        if (const char *at = publish::bootArgToken(args, "vsync=")) {
            const int value = atoi(at + 6);
            if (value >= 30 && value <= 240) hz = (unsigned)value;
        }
    const double refresh = 1.0 / hz;
    Class display = objc_getClass("CAWindowServerDisplay");
    static SEL wakeSel = sel_registerName("nextWakeupTime"), beginSel = sel_registerName("beginExternalUpdate:usingSoftwareRenderer:");
    Method wake = display ? class_getInstanceMethod(display, wakeSel) : nullptr;
    Method begin = display ? class_getInstanceMethod(display, beginSel) : nullptr;
    if (!wake || !begin || method_getTypeEncoding(wake)[0] != 'd' || method_getNumberOfArguments(begin) != 4) {
        os_log(OS_LOG_DEFAULT, "NativeAdrenoMetal: free wakeup: CAWindowServerDisplay lacks %{public}s",
               !wake ? "nextWakeupTime" : "beginExternalUpdate:usingSoftwareRenderer:");
        return;
    }
    static auto wakeGrid = reinterpret_cast<double (*)(id, SEL)>(method_getImplementation(wake));
    static auto beginOriginal = reinterpret_cast<uint64_t (*)(id, SEL, void *, uint64_t)>(method_getImplementation(begin));
    method_setImplementation(begin, imp_implementationWithBlock(^uint64_t(id self, void *update, uint64_t software) {
        // The update's start is SkyLight's last ask before it, where its update callback began.
        const uint64_t now = mach_absolute_time(), asked = gLastAsk.load(std::memory_order_relaxed);
        gUpdateBegan.store(asked && now - asked < hostTicks(0.003) ? asked : now, std::memory_order_relaxed);
        nmv2_pipa_event('B', nmv2Now(), 0, 0, (unsigned)software);
        return beginOriginal(self, beginSel, update, software);
    }));
    method_setImplementation(wake, imp_implementationWithBlock(^double(id self) {
        const double grid = wakeGrid(self, wakeSel);
        nmv2_pipa_event('W', nmv2Now(), grid, 0, 0);
        gLastAsk.store(mach_absolute_time(), std::memory_order_relaxed);
        const uint64_t began = gUpdateBegan.load(std::memory_order_relaxed);
        if (grid <= 0 || !began) return grid;
        const double now = hostSeconds(mach_absolute_time()), start = hostSeconds(began);
        if (now - start > 1.0) return grid;
        const double due = start + refresh - 0.0005, ahead = start + 1.25 * refresh + 0.001;
        if (now < due) return due < grid ? due : grid;
        return now > ahead ? now : ahead;
    }));
    os_log(OS_LOG_DEFAULT, "NativeAdrenoMetal: free wakeup on (%.2f ms)", refresh * 1e3);
    if (FILE *f = fopen("/private/var/tmp/nmv2-pacing.txt", "a")) { fprintf(f, "free-wakeup on %.2f ms\n", refresh * 1e3); fclose(f); }
}
