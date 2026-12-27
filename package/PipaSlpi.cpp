// SPDX-License-Identifier: BSD-2-Clause-Patent
// The sensor processor (SLPI, "dsps") of pipa: the audio DSP's loader and GLINK thread (PipaAdsp.cpp) compiled a second time with the
// SLPI's constants and names. The light sensor and the motion sensors are wired to this processor only.
//
// Facts from the stock pipa devicetree: qcom,ssc@5c00000 with PAS id 12, crash item 424, AOSS load_state "slpi", pil_slpi_region
// 0x88c00000 + 0x2f00000; qcom,smp2p-dsps items 481 (in) and 430 (out), remote pid 3, IPCC client 4; GLINK channels IPCRTR (QRTR) and
// fastrpcglink-apps-dsp; FastRPC streams 0x541 to 0x543.
//
// Nothing starts until root opens /dev/pipa_slpi (PipaSlpiDev.c), and the node exists only with the boot argument pipa-als=2.
// The audio DSP (adsp=2 and up) may run as well: interrupts, the AOP mailbox and the rail votes are shared in PipaAdsp.cpp.
#define PIPA_DSP_SLPI 1
#define PIPA_DSP_TAG "PipaSlpi"
#define PIPA_DSP_IPCC QCOM_IPCC_CLIENT_SLPI
#define PIPA_DSP_NAME "slpi"
#define PIPA_DSP_ARG "pipa-als"
#define PIPA_DSP_FILE "modem:slpi"
#define PIPA_ADSP_MAX_MESSAGE 1024u
#define native_adsp_stats pipa_slpi_stats
#define native_adsp_text pipa_slpi_text
#define native_adsp_audio pipa_slpi_unused
#define PipaAdspChannel PipaSlpiChannel
#define pipa_adsp_channel pipa_slpi_channel
#define pipa_adsp_send pipa_slpi_send
#define pipa_adsp_probe pipa_slpi_probe
#define pipa_adsp_running_requested pipa_slpi_running_requested
#include "PipaAdsp.cpp"

#include <sys/errno.h>
#include "PipaSlpi.h"
#include "AprWindow.h"
#include "UsbHostBoard.h"
static_assert(APR_WINDOW_BASE == PIPA_SLPI_BUFFER_DSP && PIPA_SLPI_BUFFER <= APR_WINDOW_MAX && PIPA_SLPI_MAX_SEND == PIPA_ADSP_MAX_MESSAGE,
              "window and message sizes");

namespace {
constexpr uint64_t kAppsSmmu = 0x15000000, kAppsSmmuSize = 0xd0000;
constexpr uint16_t kStream = 0x541;
IOBufferMemoryDescriptor *gBuffer, *gTables;
PipaAdspChannel *gChannels[PIPA_SLPI_CHANNELS];

uint32_t smmuRd(void *base, unsigned at) {return *reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + at);}
void smmuWr(void *base, unsigned at, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + at) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
IOBufferMemoryDescriptor *contiguous(uint32_t bytes, IOOptionBits cache) {
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous | cache, bytes, 0xffffff000ULL);
    if (d && d->prepare() != kIOReturnSuccess) {d->release(); d = nullptr;}
    return d;
}
int mapStream() {
    addr64_t length = 0;
    IOBufferMemoryDescriptor *buffer = contiguous(PIPA_SLPI_BUFFER, kIOMapWriteCombineCache);
    if (!buffer) return ENOMEM;
    bzero(buffer->getBytesNoCopy(), PIPA_SLPI_BUFFER);
    const uint64_t pa = buffer->getPhysicalSegment(0, &length);
    if (!pa || length < PIPA_SLPI_BUFFER || !(gTables = contiguous(APR_WINDOW_TABLES, 0))) {buffer->release(); return ENOMEM;}
    const uint64_t tablesPa = gTables->getPhysicalSegment(0, &length);
    uint64_t *tables = static_cast<uint64_t *>(gTables->getBytesNoCopy());
    if (length < APR_WINDOW_TABLES || apr_window_fill(tables, tablesPa, pa, PIPA_SLPI_BUFFER)) return ERANGE;
    cleanToPoc(tables, APR_WINDOW_TABLES);
    Window smmu = {};
    if (!mapWindow(smmu, kAppsSmmu, kAppsSmmuSize)) return ENOMEM;
    void *base = const_cast<uint8_t *>(smmu.va);
    const usbh_smmu_coherent_io io = {base, smmuRd, smmuWr, [](void *, unsigned us) {IODelay(us);}};
    pipa_dsp_smem_lock();       // the audio and sensor processors each take a free stream slot and bank
    const usbh_smmu_coherent_plan plan = usbh_smmu_configure_coherent(&io, kStream, tablesPa);
    pipa_dsp_smem_unlock();
    if (!plan.error) smmuWr(base, (plan.pages + plan.bank) * 4096u + USBH_SMMU_CB_MAIR0, APR_WINDOW_MAIR0);
    IOLog("PipaSlpi: stream %x slot %u bank %u: %s\n", kStream, plan.slot, plan.bank, plan.error ? plan.error : "translated");
    unmap(smmu);
    if (plan.error) return EIO;
    gBuffer = buffer;
    return 0;
}
void channelState(void *context, int up) {pipa_slpi_event((uint32_t)(uintptr_t)context, up != 0, nullptr, 0);}
void channelReceive(void *context, const uint8_t *data, uint32_t length) {pipa_slpi_event((uint32_t)(uintptr_t)context, -1, data, length);}
}  // namespace

// Called once, by the first open (PipaSlpiDev.c serialises).
extern "C" int pipa_slpi_begin(void) {
    pipa_dsp_shared_init();
    if (const int rc = mapStream()) return rc;
    pipa_slpi_probe();
    static const PipaAdspClient client = {channelState, channelReceive};
    gChannels[PIPA_SLPI_QRTR] = pipa_slpi_channel("IPCRTR", PIPA_SLPI_MAX_RECEIVE, 8, 0, &client, (void *)(uintptr_t)PIPA_SLPI_QRTR);
    gChannels[PIPA_SLPI_FASTRPC] = pipa_slpi_channel("fastrpcglink-apps-dsp", 256, 24, 0, &client, (void *)(uintptr_t)PIPA_SLPI_FASTRPC);
    return gChannels[0] && gChannels[1] ? 0 : ENXIO;
}
extern "C" int pipa_slpi_put(uint32_t channel, const void *data, uint32_t length) {
    if (channel >= PIPA_SLPI_CHANNELS || !gChannels[channel]) return ENXIO;
    if (!length || length > PIPA_SLPI_MAX_SEND) return EINVAL;
    return pipa_slpi_send(gChannels[channel], data, length) ? EAGAIN : 0;
}
extern "C" uint8_t *pipa_slpi_window(void) {return gBuffer ? static_cast<uint8_t *>(gBuffer->getBytesNoCopy()) : nullptr;}
extern "C" int pipa_slpi_command(char *text) {
    if (strncmp(text, "start", 5) || native_adsp_stats[0] >= 0) return EINVAL;
    char *at = text + 5;
    while (*at == ' ') ++at;
    if (*at) {
        size_t n = 0;
        while (at[n] && at[n] != ' ' && n < sizeof gPath - 1) ++n;
        memcpy(gPath, at, n);
        gPath[n] = 0;
        const unsigned long ms = strtoul(at + n, nullptr, 10);
        if (ms >= 100 && ms <= 120000) gReadyMs = (uint32_t)ms;
    }
    __atomic_store_n(&gStartAsked, 1, __ATOMIC_RELEASE);
    return 0;
}
extern "C" int pipa_slpi_physical(uint64_t address, void *to, uint32_t length) {
    const bool smem = address >= kSmem && address + length <= kSmem + kSmemSize;
    const bool region = address >= kAdspBase && address + length <= kAdspBase + kAdspSize && native_adsp_stats[0] < 0;
    if ((!smem && !region) || (address & 3) || (length & 3)) return EINVAL;
    Window w = {};
    const uint64_t base = address & ~4095ull;
    if (!mapWindow(w, base, (address + length - base + 4095) & ~4095ull)) return ENOMEM;
    for (uint32_t i = 0; i < length; i += 4) static_cast<uint32_t *>(to)[i / 4] = rd(w, address - base + i);
    unmap(w);
    return 0;
}
