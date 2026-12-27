// SPDX-License-Identifier: MIT
// GPU hand-off of WindowServer's frames for NativeAdrenoMetalV2 on pipa (boot-arg fb-gpu=1).
//
// With the old plugin, a thread in WindowServer serves the display driver's frames with the GPU (UniXNU
// drivers/AdrenoMetal/NativeMetalBridgePhase.h serveScanout + GpuScanoutClient.h), and the display retires each swap as
// soon as it is offered (NativeLegacyDisplay.cpp, early-retire). V2 replaces that plugin, so nobody served the frames:
// the display copied every 1800x2880 frame with the CPU and retired the swap only after the copy, and WindowServer waited
// for that before its next update. This file starts the same client on the V2 device.
// The client headers (unixnu-scanout/) are copied from UniXNU 1377404 (MIT / BSD-2-Clause-Patent); the tunnel helper
// below is the minimal part of NativeAdrenoUserTest.h's Gpu (MIT).
// Off when /private/var/tmp/nmv2-noscanout exists at WindowServer start. State in /private/var/tmp/nmv2-scanout.txt.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <IOKit/IOKitLib.h>
#include <mach/mach.h>
#include <pthread.h>
#include <sys/sysctl.h>
#include <cstdio>
#include <cstring>
#include "unixnu-scanout/GpuScanoutClient.h"

namespace {
constexpr uint32_t kTunnelMagic = 0x4e544e4c, kProbe = 0xffffffffu;

struct Link {
    io_connect_t conn = 0;
    uint32_t selector = 0;
    int method(uint32_t m, const void *in, size_t is, void *out, size_t os) {
        uint8_t buffer[8 + 256];
        if (is > 256) return -1;
        const uint32_t header[2] = {kTunnelMagic, m};
        memcpy(buffer, header, 8);
        if (is) memcpy(buffer + 8, in, is);
        size_t o = os;
        return IOConnectCallStructMethod(conn, selector, buffer, 8 + is, os ? out : nullptr, os ? &o : nullptr);
    }
    bool probe() {
        const uint32_t header[2] = {kTunnelMagic, kProbe};
        for (uint32_t s = 0; s < 256; ++s)
            if (IOConnectCallStructMethod(conn, s, header, sizeof header, nullptr, nullptr) == 0) { selector = s; return true; }
        return false;
    }
};

void note(const char *text) {
    if (FILE *f = fopen("/private/var/tmp/nmv2-scanout.txt", "a")) { fprintf(f, "%s\n", text); fclose(f); }
}

bool bootArgSet(const char *key) {
    char args[1100] = {};
    size_t size = sizeof args - 1;
    if (sysctlbyname("kern.bootargs", args, &size, nullptr, 0) != 0) return false;
    const size_t n = strlen(key);
    for (const char *at = args; (at = strstr(at, key)); at += n)
        if ((at == args || at[-1] == ' ') && (at[n] == 0 || at[n] == ' ')) return true;
    return false;
}

io_service_t findAccelerator() {
    io_iterator_t it = 0;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("IOAccelerator"), &it) != KERN_SUCCESS) return 0;
    io_service_t svc = IOIteratorNext(it);
    IOObjectRelease(it);
    return svc;
}

double gStopAt;   // 0: serve until the client stops
bool serveOn(id<MTLDevice> device) {   // true: it served and then stopped
    char line[128];
    @autoreleasepool {
        io_service_t svc = findAccelerator();
        Link link;
        const kern_return_t opened = svc ? IOServiceOpen(svc, mach_task_self(), 0x4148, &link.conn) : KERN_FAILURE;
        if (!device || opened != KERN_SUCCESS || !link.conn) {
            snprintf(line, sizeof line, "P0 device=%d open=%x", device != nil, opened); note(line); return false;
        }
        if (!link.probe()) { note("P1 no tunnel selector"); return false; }
        gpuscanout::Transport transport = {&link,
            [](void *c, uint32_t method, const void *in, size_t is, void *out, size_t os) -> int {
                return static_cast<Link *>(c)->method(0x7000 + method, in, is, out, os);
            },
            [](void *c, uint64_t *address, uint64_t *length) -> int {
                mach_vm_address_t a = 0; mach_vm_size_t l = 0;
                const int r = IOConnectMapMemory64(static_cast<Link *>(c)->conn, 0x5343, mach_task_self(), &a, &l, 0x101);
                *address = a; *length = l; return r;
            },
            [](void *, uint32_t) {}};
        gpuscanout::Stats st = {};
        gpuscanout::Client client;
        const bool ok = client.open(device, transport, &st);
        snprintf(line, sizeof line, "P%d e%x device=%s sel=%u", st.step, (unsigned)st.error, device.name.UTF8String, link.selector);
        note(line);
        if (!ok) return false;
        uint64_t reported = 0;
        while (true) {
            @autoreleasepool { if (!client.serveOne(500)) break; }
            if (gStopAt && (double)clock_gettime_nsec_np(CLOCK_UPTIME_RAW) * 1e-9 > gStopAt) break;
            if (st.frames + st.failures >= reported + 600 || (st.failures && reported == 0 && st.frames < 2)) {
                reported = st.frames + st.failures;
                snprintf(line, sizeof line, "PF %llu/%llu r%d t%u c%llu wrong %llu/%llu", (unsigned long long)st.frames, (unsigned long long)st.failures,
                         st.lastResult, st.lastMs, (unsigned long long)gpupresent::gCompressedFrames.load(),
                         (unsigned long long)gpupresent::gWrongPixels.load(), (unsigned long long)gpupresent::gCheckedPixels.load());
                note(line);
            }
        }
        snprintf(line, sizeof line, "PX %llu/%llu r%d e%x", (unsigned long long)st.frames, (unsigned long long)st.failures, st.lastResult,
                 (unsigned)st.error);
        note(line);
        IOServiceClose(link.conn);
        return true;
    }
}
void *serve(void *) {
    pthread_setname_np("nmv2-scanout");
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    sleep(3);
    // Start again if it stops: compressed frames reach the screen only through this thread.
    while (serveOn(MTLCreateSystemDefaultDevice())) sleep(1);
    return nullptr;
}
}  // namespace

// Test entry (nmv2-probe --scanout SECONDS): serve the display's frames from this process for a while.
extern "C" void nmv2_pipa_serve_scanout(id device, double seconds) {
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    gStopAt = (double)clock_gettime_nsec_np(CLOCK_UPTIME_RAW) * 1e-9 + seconds;
    serveOn((id<MTLDevice>)device);
}

__attribute__((constructor)) static void nmv2StartScanout() {
    if (strcmp(getprogname(), "WindowServer") || !bootArgSet("fb-gpu=1")) return;
    if (access("/private/var/tmp/nmv2-noscanout", F_OK) == 0) { note("off (nmv2-noscanout)"); return; }
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_t thread;
    if (pthread_create(&thread, &attr, serve, nullptr)) note("thread failed");
    pthread_attr_destroy(&attr);
}
