/* lenh17_config.h - CHON ANH FIRMWARE (Claude 17/12/2026)
 * Buoc 1 (chay thu dau tien): de ROBOT_CTRL_ALLOW_APPLY 0  -> anh A: va an toan + LQR/LQG chi quan sat.
 * Buoc 2 (sau khi buoc 1 dat het): doi thanh 1, build lai    -> anh B: cho phep vong kin (lenh 0x30 apply=1).
 * Cac co an toan mac dinh BAT; chi tat khi co ly do (vd. chan ALM mot truc chua noi -> bo bit trong ROBOT_ALARM_STOP_MASK). */
#ifndef LENH17_CONFIG_H
#define LENH17_CONFIG_H
#define ROBOT_CTRL_ALLOW_APPLY 1
/* #define ROBOT_ALARM_STOP_MASK 0x3Fu */
#endif
