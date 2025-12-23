#include "gps.h"
#include "can.h"
#include <stdio.h>
#include "sci.h"


/* ============================================================
 *  GPS-CAN IMPLEMENTATION
 * ============================================================ */

/* helper to pack uint32 (LE) into buffer */
static inline void pack_u32_le(uint8_t *buf, uint32_t v)
{
    buf[0] = (uint8_t)(v & 0xFFu);
    buf[1] = (uint8_t)((v >> 8) & 0xFFu);
    buf[2] = (uint8_t)((v >> 16) & 0xFFu);
    buf[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Prepare and send the CPU_TIME_STS CAN frame (ID 0x100, DLC=8)
   Uses global variables:
     cpu_time_sec, cpu_time_valid, fallback_active, current_sel
*/
void send_cpu_time_can(void)
{
    uint8_t tx_buf[8] = {0};

    /* bytes 0..3: CPU_TIME_SEC (LE) */
    pack_u32_le(tx_buf, cpu_time_sec);

    /* byte 4: flags */
    uint8_t flags = 0;
    if (cpu_time_valid)    flags |= (1u << 0);
    if (fallback_active)   flags |= (1u << 1);
    if (current_sel == GPS_SEL_GPS1) flags |= (1u << 2);
    if (current_sel == GPS_SEL_GPS2) flags |= (1u << 3);
    tx_buf[4] = flags;

    /* bytes 5..7 are zero (reserved) */

    /* Transmit on CAN1 using message box 1 (match HALCoGen config) */
    canTransmit(canREG1, canMESSAGE_BOX1, tx_buf);
}

/* Optional: small debug send to SCI2 (GPS2_SCI) for CAN content check */
void debug_print_can_payload(void)
{
    uint8_t dbg[128];
    uint32_t len = sprintf((char*)dbg,
         "CAN TX -> ID=0x100 time=%lu valid=%u fb=%u sel=%u\r\n",
         (unsigned long)cpu_time_sec,
         (unsigned)cpu_time_valid,
         (unsigned)fallback_active,
         (unsigned)current_sel);
    sciSend(GPS2_SCI, len, dbg); // or GPS1_SCI based on your debug plan
}
