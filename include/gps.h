#ifndef GPS_H
#define GPS_H

#include "sys_common.h"
#include "sci.h"

#define GPS1_SCI scilinREG
#define GPS2_SCI sciREG


/* ---------- Types ---------- */

typedef enum {
    GPS_SEL_NONE = 0,
    GPS_SEL_GPS1,
    GPS_SEL_GPS2
} gps_sel_t;

typedef struct {
    gps_sel_t sel;
    uint8_t   nms_fault;
    uint8_t   faults;
} gps_decision_t;

#pragma pack(1)
typedef struct
{
    uint8_t  sync1;
    uint8_t  sync2;
    uint8_t  length;
    uint8_t  card_id;
    uint16_t gps_week;
    uint32_t gps_tow_ms;
    uint32_t gps_system_seconds;
    uint32_t tAcc_ns;
    uint8_t  numSV;
    uint8_t  gps_fix_ok;
    uint8_t  pps_ok;
    uint16_t status_flags;
    uint16_t crc16;
} GPS_Frame_t;
#pragma pack()

/* ---------- Globals ---------- */

extern volatile uint32_t cpu_time_sec;
extern volatile uint8_t  cpu_time_valid;
extern volatile uint8_t  fallback_active;
extern volatile gps_sel_t current_sel;

extern volatile uint32_t seconds_uptime;
extern volatile uint8_t  rti_tick_flag;

extern volatile uint8_t  gps_faults;

/* ---------- Functions ---------- */

gps_decision_t decide_gps_primary(const GPS_Frame_t *g1,
                                  const GPS_Frame_t *g2);
void gps_process(void);

/* ---------- RX helpers ---------- */
int gps1_rx_pop(void);
int gps2_rx_pop(void);

void gps1_parse_byte(uint8_t b);
void gps2_parse_byte(uint8_t b);

/* ---------- Frame data ---------- */
extern volatile GPS_Frame_t gps1_frame;
extern volatile GPS_Frame_t gps2_frame;

extern volatile uint8_t gps1_frame_valid;
extern volatile uint8_t gps2_frame_valid;

extern volatile uint8_t gps1_new_frame;
extern volatile uint8_t gps2_new_frame;

/* ---------- Timing ---------- */
extern volatile uint32_t gps1_last_ok_sec;
extern volatile uint32_t gps2_last_ok_sec;

extern volatile uint32_t seconds_in_fallback;
extern volatile uint8_t  time_initialized;
extern volatile uint8_t  current_nms_fault;

/* ---------- Fault macros ---------- */
#define GPSF_CPU_TIME_INV    (1u << 7)
#define FALLBACK_TIMEOUT_SEC 30u

#endif
