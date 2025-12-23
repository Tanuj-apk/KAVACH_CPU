#ifndef CAN_MANAGER_H
#define CAN_MANAGER_H

#include "can_messages.h"

/* Called once per second (from RTI tick handling) */
void can_scheduler_1s_tick(void);

/* Event request from application logic */
void can_request_event(can_msg_id_t msg);

#endif
