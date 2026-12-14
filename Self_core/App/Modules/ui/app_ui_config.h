#ifndef APP_UI_CONFIG_H
#define APP_UI_CONFIG_H

#include "project_cfg.h"

/* 0 关闭，1 显示裁判数据，2 显示演示数据。 */
#ifndef APP_UI_MODE
#define APP_UI_MODE 0
#endif

_Static_assert(APP_UI_MODE >= 0 && APP_UI_MODE <= 2, "Unsupported APP_UI_MODE");
_Static_assert(APP_UI_MODE == 0 || CURRENT_BOARD == BOARD_CHASSIS,
               "Referee UI requires BOARD_CHASSIS");

#endif /* APP_UI_CONFIG_H */
