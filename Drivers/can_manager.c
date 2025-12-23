#include "can_manager.h"
#include "can_if.h"
#include "gps.h"

/* ================= Internal State ================= */

/* Event flags */
static volatile uint8_t can_event_flags[CAN_MSG_COUNT] = {0};

/* ================= API ================= */

/* Request an event-driven CAN message */
void can_request_event(can_msg_id_t msg)
{

}

/* Called once per second */
void can_scheduler_1s_tick(void)
{
    /* ---- Periodic CPU_TIME ---- */
    send_cpu_time_can();

}
