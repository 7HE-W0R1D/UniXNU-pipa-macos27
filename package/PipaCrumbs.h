// SPDX-License-Identifier: BSD-2-Clause-Patent
// Marks around hardware accesses, kept in memory that a warm reset does not clear (BootRamoops.c): begin before the access, end after
// it. An access that never came back is an entry without an end. Usable from any context: no lock, no allocation; ignored until the
// memory is mapped. tools/crumbs/crumbs.py reads them back.
#ifndef PIPA_CRUMBS_H
#define PIPA_CRUMBS_H
#ifdef __cplusplus
extern "C" {
#endif
enum {PIPA_CRUMB_GPU, PIPA_CRUMB_GMU, PIPA_CRUMB_DISPLAY, PIPA_CRUMB_WIFI, PIPA_CRUMB_VIDEO, PIPA_CRUMB_UFS, PIPA_CRUMB_POWER,
      PIPA_CRUMB_OTHER, PIPA_CRUMB_AREAS};
#define PIPA_CRUMB_WRITE 0x80u                  // or-ed into the window number
unsigned pipa_crumb_begin(unsigned area, unsigned window, unsigned reg, unsigned value);
void pipa_crumb_end(unsigned token, unsigned value);
void pipa_crumb_base(unsigned area, unsigned long base);   // where an area's addresses start, when reg is an address's low half
#ifdef __cplusplus
}
#endif
#endif
