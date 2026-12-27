/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* /dev/pipa_slpi (root only, one opener, boot argument pipa-als=2): the sensor processor's two message channels and its shared buffer.
 * The protocols (QRTR, FastRPC file service, sensor messages) live in user space, tools/pipa-sensors.
 *   open              the first one starts the processor; it then runs until the tablet restarts
 *   read              one message: {uint32 channel, uint32 length, data}. Channel 0 QRTR, 1 FastRPC. A channel coming up or going
 *                     down is {channel | 0x80000000, up}. After a second without any: 0 bytes
 *   write             {uint32 channel, data}; EAGAIN while the queue is full
 *   pread, pwrite     at PIPA_SLPI_BUFFER_DSP and up: the shared buffer, at the address the processor uses
 *   kern.pipa_slpi    state of the bring-up (PipaAdsp.cpp's stats and text); write "start [PATH [MS]]" to try again after a failure */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOLib.h>
#include "PipaSlpi.h"
extern kern_return_t thread_terminate(thread_t);

#define RING (512u * 1024u)
static LCK_GRP_DECLARE(slpi_grp, "unixnu.slpi");
static LCK_MTX_DECLARE(slpi_lock, &slpi_grp);       /* the ring and the flags */
static struct {
    uint8_t *ring;
    uint32_t head, used, dropped;       /* bytes */
    int major, opened, begun, error;
    void *node;
} slpi = {.major = -1};

static void ring_copy_in(const void *from, uint32_t n)
{
    const uint8_t *p = from;
    uint32_t at = (slpi.head + slpi.used) % RING;
    for (uint32_t take; n; n -= take, p += take, at = (at + take) % RING, slpi.used += take) {
        take = MIN(n, RING - at);
        memcpy(slpi.ring + at, p, take);
    }
}
static void ring_copy_out(void *to, uint32_t n)
{
    uint8_t *p = to;
    for (uint32_t take; n; n -= take, p += take, slpi.head = (slpi.head + take) % RING, slpi.used -= take) {
        take = MIN(n, RING - slpi.head);
        memcpy(p, slpi.ring + slpi.head, take);
    }
}

void pipa_slpi_event(uint32_t channel, int up, const uint8_t *data, uint32_t length)
{
    const uint32_t header[2] = {up < 0 ? channel : channel | 0x80000000u, up < 0 ? length : (uint32_t)up};
    if (up >= 0) length = 0;
    lck_mtx_lock(&slpi_lock);
    if (!slpi.ring || slpi.used + sizeof header + length > RING) {
        slpi.dropped++;
    } else {
        ring_copy_in(header, sizeof header);
        if (length) ring_copy_in(data, length);
        wakeup(&slpi);
    }
    lck_mtx_unlock(&slpi_lock);
}

static int slpi_open(dev_t dev __unused, int flags __unused, int type __unused, struct proc *p __unused)
{
    int error = 0;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    lck_mtx_lock(&slpi_lock);
    if (slpi.opened) error = EBUSY;
    else slpi.opened = 1;
    const int begin = !error && !slpi.begun;
    if (begin) slpi.begun = 1;
    lck_mtx_unlock(&slpi_lock);
    if (begin) {
        slpi.ring = IOMallocData(RING);
        slpi.error = slpi.ring ? pipa_slpi_begin() : ENOMEM;
    }
    if (!error && slpi.error) {
        error = slpi.error;
        slpi.opened = 0;
    }
    return error;
}
static int slpi_close(dev_t dev __unused, int flags __unused, int type __unused, struct proc *p __unused)
{
    slpi.opened = 0;
    return 0;
}

static int slpi_window(struct uio *uio)
{
    const off_t at = uio_offset(uio) - PIPA_SLPI_BUFFER_DSP;
    if (at >= 0x40000000 && uio_rw(uio) == UIO_READ) {      /* diagnosis: physical addresses, see pipa_slpi_physical */
        const uint32_t n = (uint32_t)MIN(uio_resid(uio), 65536);
        void *bounce = IOMallocData(65536);
        int rc = bounce ? pipa_slpi_physical((uint64_t)uio_offset(uio), bounce, n) : ENOMEM;
        if (!rc) rc = uiomove(bounce, (int)n, uio);
        if (bounce) IOFreeData(bounce, 65536);
        return rc;
    }
    uint8_t *window = pipa_slpi_window();
    if (!window) return ENXIO;
    if (at < 0 || uio_resid(uio) < 0 || at + uio_resid(uio) > PIPA_SLPI_BUFFER) return EINVAL;
    const int error = uiomove((caddr_t)window + at, (int)uio_resid(uio), uio);
    __asm__ volatile("dsb sy" ::: "memory");
    return error;
}
static int slpi_read(dev_t dev __unused, struct uio *uio, int flags __unused)
{
    if (uio_offset(uio) >= PIPA_SLPI_BUFFER_DSP) return slpi_window(uio);
    uint8_t *packet = IOMallocData(8 + PIPA_SLPI_MAX_RECEIVE);
    uint32_t header[2], n = 0;
    int error = 0;
    if (!packet) return ENOMEM;
    lck_mtx_lock(&slpi_lock);
    if (!slpi.used) {
        struct timespec second = {1, 0};
        error = msleep(&slpi, &slpi_lock, PZERO | PCATCH, "slpi", &second);
        if (error == EWOULDBLOCK) error = 0;
    }
    if (!error && slpi.used) {
        ring_copy_out(header, sizeof header);
        const uint32_t length = header[0] & 0x80000000u ? 0 : header[1];
        memcpy(packet, header, sizeof header);
        if (length <= PIPA_SLPI_MAX_RECEIVE) ring_copy_out(packet + 8, length);
        n = 8 + length;
    }
    lck_mtx_unlock(&slpi_lock);
    if (!error && n) error = uio_resid(uio) < n ? EMSGSIZE : uiomove((caddr_t)packet, (int)n, uio);
    IOFreeData(packet, 8 + PIPA_SLPI_MAX_RECEIVE);
    return error;
}
static int slpi_write(dev_t dev __unused, struct uio *uio, int flags __unused)
{
    if (uio_offset(uio) >= PIPA_SLPI_BUFFER_DSP) return slpi_window(uio);
    const user_ssize_t n = uio_resid(uio);
    uint32_t channel;
    if (n <= 4 || n > 4 + PIPA_SLPI_MAX_SEND) return EINVAL;
    uint8_t *packet = IOMallocData(4 + PIPA_SLPI_MAX_SEND);
    if (!packet) return ENOMEM;
    int error = uiomove((caddr_t)packet, (int)n, uio);
    memcpy(&channel, packet, 4);
    if (!error) error = pipa_slpi_put(channel, packet + 4, (uint32_t)n - 4);
    IOFreeData(packet, 4 + PIPA_SLPI_MAX_SEND);
    return error;
}
static const struct cdevsw slpi_cdevsw = {
    .d_open = slpi_open, .d_close = slpi_close, .d_read = slpi_read, .d_write = slpi_write, .d_ioctl = eno_ioctl,
    .d_stop = eno_stop, .d_reset = eno_reset, .d_ttys = NULL, .d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat,
    .d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc, .d_type = 0,
};

static int slpi_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    char text[420];
    size_t at = 0;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    for (unsigned i = 0; i < 16; ++i) at += scnprintf(text + at, sizeof text - at, "%x ", (unsigned)pipa_slpi_stats[i]);
    at += scnprintf(text + at, sizeof text - at, "| open %d error %d waiting %u dropped %u | %s", slpi.opened, slpi.error, slpi.used, slpi.dropped,
                    pipa_slpi_text);
    int error = SYSCTL_OUT(req, text, at + 1);
    if (error || !req->newptr) return error;
    if (!req->newlen || req->newlen >= sizeof text) return EINVAL;
    bzero(text, sizeof text);
    if ((error = SYSCTL_IN(req, text, req->newlen))) return error;
    return pipa_slpi_command(text);
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_slpi, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, slpi_sysctl, "A", "sensor processor");

/* devfs takes nodes once it is ready. */
static void slpi_node_thread(void *context __unused, wait_result_t result __unused)
{
    for (unsigned tries = 0; !slpi.node && tries < 600; ++tries) {
        if (slpi.major < 0) slpi.major = cdevsw_add(-1, &slpi_cdevsw);
        if (slpi.major >= 0) slpi.node = devfs_make_node(makedev(slpi.major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "pipa_slpi");
        if (!slpi.node) IOSleep(100);
    }
    printf("PipaSlpi: /dev/pipa_slpi %s\n", slpi.node ? "made" : "not made");
    thread_terminate(current_thread());
}
void pipa_slpi_dev_start(void)
{
    unsigned mode = 0;
    thread_t thread;
    if (!PE_parse_boot_argn("pipa-als", &mode, sizeof mode) || mode < 2) return;
    if (kernel_thread_start(slpi_node_thread, NULL, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
