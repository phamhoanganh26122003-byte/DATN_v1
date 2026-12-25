/* lenh17_config.h - cau hinh firmware LQR/LQG (C35, Claude 21/12/2026)
 * MOT firmware duy nhat de dieu khien robot that: LQR/LQG bu xung that vao dong co khi tool bat vong kin.
 * - Khoi dong: mode 0 (KHONG), apply 0 -> khong bu gi cho toi khi tool gui lenh 0x30.
 * - Tool (Tab 5) gui mode 1 LQR / 3 LQG; tick "Vong kin" (co hop xac nhan) -> apply 1 -> bu xung that.
 * - Gioi han an toan giu nguyen: bu toi da 2/4/5/4/4/1 buoc/ms, tu ngat khi vuot nguong, keo bu ve 0 cuoi quy dao.
 * Muon khoa han vong kin (chi do, khong bu): dat ROBOT_CTRL_ALLOW_APPLY 0 roi build lai.
 * Cac co an toan mac dinh BAT; chi tat khi co ly do (vd. chan ALM mot truc chua noi -> bo bit trong ROBOT_ALARM_STOP_MASK). */
#ifndef LENH17_CONFIG_H
#define LENH17_CONFIG_H
#ifndef ROBOT_CTRL_ALLOW_APPLY
#define ROBOT_CTRL_ALLOW_APPLY 1
#endif
/* #define ROBOT_ALARM_STOP_MASK 0x3Fu */
#endif
