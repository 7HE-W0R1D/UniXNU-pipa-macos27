/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Ambient light (PipaMacHidInput.cpp, pipa-als=1 or more), root only:
 *   kern.pipa_als        the latest illuminance in 1/100 lux; writing one gives macOS that value (tests)
 *   kern.pipa_als_posts  values given to macOS since boot
 *   kern.pipa_als_interval  the report interval macOS asked for, ms; 0 while the screen is off (tools/pipa-sensors stops the sensor then) */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>

extern volatile uint32_t pipa_als_centilux, pipa_als_posts, pipa_als_interval;
extern void pipa_als_post(uint32_t centilux);

static int als_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int value = (int)pipa_als_centilux, changed = 0;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    const int error = sysctl_io_number(req, value, sizeof value, &value, &changed);
    if (error || !changed) return error;
    if (value < 0) return EINVAL;
    pipa_als_post((uint32_t)value);
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, pipa_als, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, als_sysctl, "I", "ambient light, 1/100 lux");
SYSCTL_UINT(_kern, OID_AUTO, pipa_als_posts, CTLFLAG_RD | CTLFLAG_LOCKED, __DECONST(unsigned int *, &pipa_als_posts), 0, "ambient light values posted");
SYSCTL_UINT(_kern, OID_AUTO, pipa_als_interval, CTLFLAG_RD | CTLFLAG_LOCKED, __DECONST(unsigned int *, &pipa_als_interval), 0, "ambient light report interval, ms");
