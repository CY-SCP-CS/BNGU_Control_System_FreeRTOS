#ifndef PROJECT_CFG_H
#define PROJECT_CFG_H

/* 车型编号，从 0 开始。 */
#define ROBOT_SENTRY 0

/* 板型独立编号，用作板型掩码的位索引。 */
#define BOARD_CHASSIS 0
#define BOARD_GIMBAL  1

/* 由 Keil Target 或 CMake 选择，缺少配置时直接报错。 */
#ifndef CURRENT_ROBOT
#error "Missing CURRENT_ROBOT"
#else
_Static_assert(CURRENT_ROBOT == ROBOT_SENTRY, "Unsupported CURRENT_ROBOT");
#endif

#ifndef CURRENT_BOARD
#error "Missing CURRENT_BOARD"
#else
_Static_assert(CURRENT_BOARD == BOARD_CHASSIS || CURRENT_BOARD == BOARD_GIMBAL,
               "Unsupported CURRENT_BOARD");
#endif

#endif /* PROJECT_CFG_H */
