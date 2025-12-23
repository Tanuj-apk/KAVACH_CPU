#include "gps.h"
#include "can_if.h"
#include "sys_common.h"
#include "system.h"
#include "sci.h"
#include <stdio.h>
#include <string.h>
#include "rti.h"
#include "can.h"
#include <stdint.h>
#include "can_manager.h"

extern volatile uint8_t rx_byte;

/* ============================================================
 *  MAIN
 * ============================================================ */

int main(void)
{
    uint8_t msg[] = "CPU GPS1+GPS2 RX Ready\r\n";

    systemInit();
    sciInit();

    _enable_IRQ();

    canInit();
    canEnableErrorNotification(canREG1);

    /* Start RTI for fallback timer + uptime */
    rtiInit();  // ensure RTI started (if not auto from systemInit)
    rtiEnableNotification(rtiNOTIFICATION_COMPARE0);
    rtiStartCounter(rtiCOUNTER_BLOCK0);

    /* Enable RX interrupt for both GPS SCI modules */
    sciEnableNotification(GPS1_SCI, SCI_RX_INT);
    sciEnableNotification(GPS2_SCI, SCI_RX_INT);

    /* Send welcome (over GPS1 SCI for debug) */
    sciSend(GPS1_SCI, sizeof(msg) - 1U, msg);

    /* Start first RX on both (HAL uses same rx_byte global) */
    sciReceive(GPS1_SCI, 1U, (uint8 *)&rx_byte);
    sciReceive(GPS2_SCI, 1U, (uint8 *)&rx_byte);

    while (1)
    {
        gps_process();

        /* ---------- Fallback 1-second CPU time update + CAN send ---------- */
        if (rti_tick_flag)
        {
            rti_tick_flag = 0;

//            seconds_uptime++;   // already in your rtiNotification (okay to keep here too if not)

            if (fallback_active)
            {
                /* Always count how long we've been in fallback */
                seconds_in_fallback++;

                /* Advance CPU time only while still valid */
                if (cpu_time_valid)
                {
                    cpu_time_sec++;

                    /* debug print every 5s while time is still valid in fallback */
                    if ((seconds_in_fallback % 5U) == 0U)
                    {
                        uint8_t dbgFb[80];
                        uint32 lenFb = sprintf((char *)dbgFb,
                            "FALLBACK: cpu_time=%lu, sec_fb=%lu\r\n",
                            (unsigned long)cpu_time_sec,
                            (unsigned long)seconds_in_fallback);
                        sciSend(GPS1_SCI, lenFb, dbgFb);
                    }

                    if (seconds_in_fallback == FALLBACK_TIMEOUT_SEC)
                    {
                        cpu_time_valid = 0;

                        uint8_t dbgTime[96];
                        uint32 lenT = sprintf((char *)dbgTime,
                                              "TIME INVALID: cpu=%lu fb_sec=%lu\r\n",
                                              (unsigned long)cpu_time_sec,
                                              (unsigned long)seconds_in_fallback);
                        sciSend(GPS1_SCI, lenT, dbgTime);
                    }
                }
            }

            /* Update CPU_TIME_INV fault bit */
            if (cpu_time_valid == 0u)
            {
                gps_faults |= GPSF_CPU_TIME_INV;
            }
            else
            {
                gps_faults &= (uint8_t)~GPSF_CPU_TIME_INV;
            }

            /* --- Transmit time on CAN each RTI tick (1 Hz) --- */
            can_scheduler_1s_tick();

            /* Optional debug print of CAN payload on SCI2 */
            //debug_print_can_payload();
        }

        // Optional: asm(" WFI");
    }
}
