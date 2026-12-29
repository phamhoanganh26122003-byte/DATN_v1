/* TỰ SINH bởi thiet_ke_lqg.py. Đừng sửa tay: đổi THAM_SO trong script rồi chạy lại.
 * J1..J6: W = (0.3, 0.3, 0.3, 0.05, 0.3, 0.3), W_g = (0.0, 0.0, 0.0, 0.004, 0.0, 0.0), W_n = (0.3, 0.3, 0.3, 0.05, 0.3, 0.3), V = (1.0, 1.0, 1.0, 1.25, 1.0, 1.0),
 *         Q = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0), R = (10000.0, 30.0, 300.0, 300.0, 300.0, 1000000.0), T (ms) = (19.8, 2.8, 3.1, 2.4, 1.6, 20.0), T_d = (0.0, 2.0, 2.3, 1.6, 0.8, 0.0)
 * rung riêng động cơ: 110 Hz, tắt dần 0.3 */
#ifndef LQG_PHAN_LECH_HE_SO_H
#define LQG_PHAN_LECH_HE_SO_H
#include <stdint.h>
#define LQGL_NHO 8u
#define LQGL_CHET 0.6f /* xung: u đổi quá mức này mới phát xung */
/* thông cao bậc 2, 60 Hz và trung bình trượt 50 ms, để canh xung bù dao động */
#define LQGL_CR_B0 0.7656f
#define LQGL_CR_A1 (-1.47548044f)
#define LQGL_CR_A2 0.58691951f
#define LQGL_CR_LOC 0.0198f
#define LQGL_CR_CHO 60u
#define LQGL_T_ONG 0.8f /* ms: trễ của đường phát xung trong STM32 */
#define LQGL_2PI_80 0.078539816f
typedef struct {
    uint8_t bat, gon, giu_vao, tre, dc; /* chạy LQG; Kalman có gợn; giữ phần bù có sẵn; phần nguyên của T, T_d */
    float le, dl;              /* phần lẻ của T, T_d */
    float kf[3];               /* K_f không gợn: d, n, n' */
    float w2[3], vv;           /* W^2 của d, gợn, n; V^2/12: cho Kalman có gợn */
    float kd, ku[LQGL_NHO];    /* K: d, u(k-1), u(k-2), ... */
    float v_max, u_max, nguong;
} lqgl_hs_t;
static const float LQGL_AN[4] = {0.79896966f, 0.75512323f, -0.36071395f, 0.48582744f};
static const lqgl_hs_t LQGL_HS[6] = {
    { 0u, 0u, 1u, 0u, 0u, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.09f, 0.0f, 0.09f}, 0.083333333f, 0.0f, {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 1.0f, 20.0f, 1.5f }, /* J1 */
    { 1u, 0u, 0u, 2u, 2u, 0.8f, 0.0f, {0.52044893f, 0.22856947f, 0.1809247f}, {0.09f, 0.0f, 0.09f}, 0.083333333f, 0.16681236f, {0.16707223f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 2.0f, 60.0f, 1.5f }, /* J2 */
    { 0u, 0u, 0u, 3u, 2u, 0.1f, 0.3f, {0.52044893f, 0.22856947f, 0.1809247f}, {0.09f, 0.0f, 0.09f}, 0.083333333f, 0.055877779f, {0.056100584f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 2.0f, 40.0f, 1.5f }, /* J3 */
    { 1u, 1u, 0u, 2u, 1u, 0.4f, 0.6f, {0.12661576f, 0.036048187f, 0.0039195654f}, {0.0025f, 1.6e-05f, 0.0025f}, 0.13020833f, 0.055899229f, {0.056114214f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 2.0f, 20.0f, 3.0f }, /* J4 */
    { 0u, 0u, 1u, 1u, 0u, 0.6f, 0.8f, {0.52044893f, 0.22856947f, 0.1809247f}, {0.09f, 0.0f, 0.09f}, 0.083333333f, 0.055908175f, {0.056114214f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 2.0f, 20.0f, 1.5f }, /* J5 */
    { 0u, 0u, 1u, 0u, 0u, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}, {0.09f, 0.0f, 0.09f}, 0.083333333f, 0.0f, {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 0.0f, 0.0f, 1000000.0f }, /* J6 */
};
#endif
