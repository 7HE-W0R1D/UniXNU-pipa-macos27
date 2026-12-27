/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The sensor processor (SLPI) of pipa and its device node /dev/pipa_slpi. See PipaSlpi.cpp and PipaSlpiDev.c. */
#ifndef PIPA_SLPI_H
#define PIPA_SLPI_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { PIPA_SLPI_QRTR = 0, PIPA_SLPI_FASTRPC = 1, PIPA_SLPI_CHANNELS = 2 };
#define PIPA_SLPI_MAX_SEND 1024u
#define PIPA_SLPI_MAX_RECEIVE 0x4400u
#define PIPA_SLPI_BUFFER 0x200000u
#define PIPA_SLPI_BUFFER_DSP 0x40000000u    /* where the DSP sees the buffer (stream 0x541, FastRPC session 1) */

void pipa_slpi_dev_start(void);             /* makes the node with the boot argument pipa-als=2 */
int pipa_slpi_begin(void);                  /* first open: window, DSP, channels; an errno */
int pipa_slpi_put(uint32_t channel, const void *data, uint32_t length);
int pipa_slpi_command(char *text);          /* "start [PATH [MS]]": another try after a failed start */
/* Diagnosis: copies from shared memory or the stopped processor's memory region. */
int pipa_slpi_physical(uint64_t address, void *to, uint32_t length);
uint8_t *pipa_slpi_window(void);            /* the buffer, PIPA_SLPI_BUFFER bytes; null before begin */
/* DSP thread -> PipaSlpiDev.c. up: 1 or 0 for a state change (no data), -1 for a message. */
void pipa_slpi_event(uint32_t channel, int up, const uint8_t *data, uint32_t length);
extern volatile int32_t pipa_slpi_stats[16];
extern char pipa_slpi_text[96];
#ifdef __cplusplus
}
#endif
#endif
