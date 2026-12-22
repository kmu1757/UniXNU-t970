/* Pong touch records. Earlier input ABI adapted to the real Pong producer. */
#ifndef _SYS_PONG_INPUT_H_
#define _SYS_PONG_INPUT_H_
#include <stdint.h>
#define PONG_TOUCH_DOWN 1
#define PONG_TOUCH_MOVE 2
#define PONG_TOUCH_UP 3
#define PONG_BUTTON_DOWN 4
#define PONG_BUTTON_UP 5
#define PONG_KEY_DOWN 6
#define PONG_KEY_UP 7
#define PONG_POINTER_MOVE 8
#define PONG_POINTER_BUTTON 9
#define PONG_CONN_CHANGE 10
#define PONG_POINTER_SCROLL 11 /* pogo trackpad two-finger scroll: x, y = signed deltas (z112) */
#define PONG_PEN 12 /* S Pen packet: x, y 0..65535, finger = pressure | tilt | flags (bsd/dev/pong_spen.c) */
#define PONG_BUTTON_POWER 0
#define PONG_BUTTON_VOLUME_UP 1
#define PONG_BUTTON_VOLUME_DOWN 2
struct pong_touch {
    uint64_t time;
    uint32_t type, finger, x, y;
};
#ifdef KERNEL
void pong_touch_post(uint32_t, uint32_t, uint32_t, uint32_t);
bool pong_touch_device_ready(void);
bool pong_buttons_device_ready(void);
void pong_goodix_init(void);
void pong_buttons_init(void);
void pong_fts_init(void);
void pong_pogo_init(void);
int pong_dark_idle(void);       /* bsd/dev/pong_backlight_t970.c: panel off, polls may slow down (z134) */
#endif
#endif
