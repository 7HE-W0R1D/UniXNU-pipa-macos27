// SPDX-License-Identifier: BSD-2-Clause-Patent
// MHI M3 across a platform sleep, as UniXNU/Ath12kWifi 7a7ea62 does for its chip (nw_wifi.c m3_*), written for the QCA6390's ath11k.
// nw_wifi_m3_request queues, the wireless worker runs at its next step (nw_qca6390_wifi.c nw_wifi_step) what ath11k wow.c's suspend and
// resume do without WoW patterns: the WMI WoW enable until HTC suspend completes (ath11k_wow_enable), interrupts off and
// ath11k_hif_suspend (MHI M3); then ath11k_hif_resume, interrupts on and the WoW wakeup indication (ath11k_wow_wakeup). No firmware
// reload. nw_wifi_m3_state: 0 awake, 1 suspended, 2 busy while a request waits or runs, or a negative errno from the last attempt (the
// link is then awake). With the radio already off.
#include <net/mac80211.h>
#include "pipa_ath11k_compat.h"
#include "lx_plat.h"
#include "../ath11k-src/core.h"   // not cfg80211's core.h, which comes first on the search path
#include "../ath11k-src/hif.h"
#include "../ath11k-src/wmi.h"
#include "../ath11k-src/pci.h"
#include <linux/mhi.h>

#define PIPA_M3_AWAKE 0
#define PIPA_M3_SUSPENDED 1
#define PIPA_M3_BUSY 2

static int m3_request;   /* 1 enter, 2 leave, 0 none */
static int m3_state;     /* PIPA_M3_* or a negative errno */

int nw_wifi_m3_request(int enter) {
    __atomic_store_n(&m3_state, PIPA_M3_BUSY, __ATOMIC_RELEASE);
    __atomic_store_n(&m3_request, enter ? 1 : 2, __ATOMIC_RELEASE);
    return 0;
}
int nw_wifi_m3_state(void) { return __atomic_load_n(&m3_state, __ATOMIC_ACQUIRE); }

static int m3_wow_enable(struct ath11k *ar) {
    struct ath11k_base *ab = ar->ab;
    clear_bit(ATH11K_FLAG_HTC_SUSPEND_COMPLETE, &ab->dev_flags);
    /* the firmware may be busy and answer NACK_SUSPEND: up to 10 tries, 200 ms apart */
    for (int i = 0; i < 10; i++) {
        reinit_completion(&ab->htc_suspend);
        int r = ath11k_wmi_wow_enable(ar);
        if (r) return r;
        if (!wait_for_completion_timeout(&ab->htc_suspend, 3 * HZ)) return -ETIMEDOUT;
        if (test_bit(ATH11K_FLAG_HTC_SUSPEND_COMPLETE, &ab->dev_flags)) return 0;
        lx_delay_ms(200);
    }
    return -ETIMEDOUT;
}
static int m3_wow_wakeup(struct ath11k *ar) {
    reinit_completion(&ar->ab->wow.wakeup_completed);
    int r = ath11k_wmi_wow_host_wakeup_ind(ar);
    if (r) return r;
    return wait_for_completion_timeout(&ar->ab->wow.wakeup_completed, 3 * HZ) ? 0 : -ETIMEDOUT;
}
static void m3_leave(struct ath11k *ar) {
    ath11k_hif_resume(ar->ab);
    ath11k_hif_ce_irq_enable(ar->ab);
    ath11k_hif_irq_enable(ar->ab);
}
static int m3_run(struct ieee80211_hw *hw, int enter) {
    struct ath11k *ar = hw ? hw->priv : NULL;
    if (!ar || !ar->ab) return -ENODEV;
    struct mhi_controller *mhi = ath11k_pci_priv(ar->ab)->mhi_ctrl;
    if (!mhi) return -ENODEV;
    if (!enter) {
        if (mhi->dev_state != MHI_STATE_M3) return PIPA_M3_AWAKE;
        m3_leave(ar);
        int r = m3_wow_wakeup(ar);
        lx_log(6, "wifi: MHI M3 left, state %d, wakeup %d", mhi->dev_state, r);
        return r ? r : PIPA_M3_AWAKE;
    }
    int r = m3_wow_enable(ar);
    if (r) { lx_log(4, "wifi: firmware refused the host suspend: %d", r); return r; }
    ath11k_hif_irq_disable(ar->ab);
    ath11k_hif_ce_irq_disable(ar->ab);
    ath11k_hif_suspend(ar->ab);
    if (mhi->dev_state != MHI_STATE_M3) {
        lx_log(4, "wifi: MHI stayed in state %d, not M3", mhi->dev_state);
        m3_leave(ar); (void)m3_wow_wakeup(ar);
        return -EIO;
    }
    lx_log(6, "wifi: MHI in M3");
    return PIPA_M3_SUSPENDED;
}

// The wireless worker, at the start of nw_wifi_step.
void pipa_ath11k_m3_poll(struct ieee80211_hw *hw) {
    const int m3 = __atomic_exchange_n(&m3_request, 0, __ATOMIC_ACQ_REL);
    if (m3) __atomic_store_n(&m3_state, m3_run(hw, m3 == 1), __ATOMIC_RELEASE);
}
