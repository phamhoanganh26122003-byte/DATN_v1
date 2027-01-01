/* TỰ SINH bởi tool: tab Điều khiển robot, nút K, L (lqg_phan_lech.py). Đừng sửa tay.
 * J1..J6: W = (1.65, 0.1, 1.0, 0.0045, 0.22, 0.05), W_v = (0.0, 0.0, 0.0, 0.0, 0.0028, 0.0), W_g = (0.0, 0.017, 0.0, 0.012, 0.0, 0.0), W_n = (1.7, 0.2, 0.8, 0.04, 0.2, 1.63), V = (1.0, 1.0, 1.0, 1.25, 1.0, 1.0),
 *         Q = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0), R = (300.0, 6.0, 3000.0, 1000.0, 265.0, 30000.0), T (ms) = (19.8, 2.8, 3.1, 2.4, 2.18, 20.0), T_d = (0.0, 0.9, 1.4, 0.9, 0.2, 0.0), chan = (2.6, 0.0, 0.0, 0.0, 0.0, 0.0)
 * rung riêng động cơ: 110 Hz, tắt dần 0.3 */
#ifndef LQG_PHAN_LECH_HE_SO_H
#define LQG_PHAN_LECH_HE_SO_H
#include <stdint.h>
#define LQGL_NHO 8u
/* thông cao bậc 2, 60 Hz và trung bình trượt 50 ms, để canh xung bù dao động */
#define LQGL_CR_B0 0.7656f
#define LQGL_CR_A1 (-1.47548044f)
#define LQGL_CR_A2 0.58691951f
#define LQGL_CR_LOC 0.0198f
#define LQGL_CR_CHO 60u
#define LQGL_T_ONG 0.8f /* ms: trễ của đường phát xung trong STM32 */
#define LQGL_2PI_80 0.078539816f
/* khớp 1: chặn dải quanh 2.6 Hz cho xung bù (cánh tay lắc 3,5..6 Hz tùy tầm với): b0, b1, b2, a1, a2 */
static const float LQGL_CHAN1[5] = {0.98473066f, -1.9675914f, 0.98312336f, -1.9675914f, 0.96785401f};
typedef struct {
    uint8_t bat, gon, giu_vao, loc, tre, dc; /* chạy LQG; Kalman có gợn (1: 80, 40 xung; 2: thêm 20 xung); giữ phần bù có sẵn; driver lọc lệnh; phần nguyên của T, T_d */
    float le, dl;              /* phần lẻ của T, T_d */
    float kf[4];               /* K_f không gợn: d, v, n, n' */
    float w2[3], vv;           /* W^2 của d, gợn, n; V^2/12: cho Kalman có gợn */
    float kd, kv, kp[2], ku[LQGL_NHO]; /* K: d, v, driver (vị trí, tốc độ), u(k-1), u(k-2), ... */
    float v_max, u_max, nguong; /* giới hạn đổi mỗi ms, giới hạn u, ngưỡng tự ngắt */
    float chet;                /* xung: u lệch khỏi số xung đang phát quá mức này mới phát thêm */
} lqgl_hs_t;
#define LQGL_AV 0.98f /* v còn lại sau mỗi ms */
/* driver khớp 1, 6 lọc lệnh bậc hai 80 rad/s, tắt dần 0.75: một bước 1 ms */
static const float LQGL_FL[4] = {0.99692588f, 0.9413251f, -0.0060244807f, 0.88396686f};
static const float LQGL_AN[4] = {0.79896966f, 0.75512323f, -0.36071395f, 0.48582744f};
static const lqgl_hs_t LQGL_HS[6] = {
    { 1u, 0u, 1u, 1u, 1u, 0u, 0.0f, 0.0f, {0.71421294f, 0.0f, 0.27016408f, 0.33595988f}, {2.7225f, 0.0f, 2.89f}, 0.083333333f, 0.056072637f, 1.3323663f, {0.012806024f, 0.15220034f}, {0.043654737f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 1.0f, 20.0f, 1.5f, 0.6f }, /* J1 */
    { 1u, 2u, 0u, 0u, 2u, 0u, 0.8f, 0.9f, {0.23742978f, 0.0f, 0.2919226f, 0.11624335f}, {0.01f, 0.000289f, 0.04f}, 0.083333333f, 0.33662964f, 1.5281501f, {0.0f, 0.0f}, {0.33695078f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 2.0f, 60.0f, 1.5f, 0.6f }, /* J2 */
    { 1u, 0u, 0u, 0u, 3u, 1u, 0.1f, 0.4f, {0.75343498f, 0.0f, 0.19923926f, 0.24507119f}, {1.0f, 0.0f, 0.64f}, 0.083333333f, 0.017886415f, 0.49180668f, {0.0f, 0.0f}, {0.018091782f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 1.0f, 20.0f, 1.5f, 0.6f }, /* J3 */
    { 1u, 2u, 0u, 0u, 2u, 0u, 0.4f, 0.9f, {0.012016501f, 0.0f, 0.028669268f, -0.00029098677f}, {2.025e-05f, 0.000144f, 0.0016f}, 0.13020833f, 0.030922983f, 0.63853711f, {0.0f, 0.0f}, {0.031130406f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 2.0f, 20.0f, 3.0f, 0.6f }, /* J4 */
    { 1u, 0u, 1u, 0u, 2u, 0u, 0.18f, 0.2f, {0.46003603f, 0.0016148396f, 0.18135716f, 0.11744683f}, {0.0484f, 0.0f, 0.04f}, 0.083333333f, 0.05937439f, 0.80973049f, {0.0f, 0.0f}, {0.059587776f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 2.0f, 20.0f, 1.5f, 0.52f }, /* J5 */
    { 1u, 0u, 0u, 1u, 1u, 0u, 0.0f, 0.0f, {0.036970603f, 0.0f, 0.91626138f, 0.57150239f}, {0.0025f, 0.0f, 2.6569f}, 0.083333333f, 0.0055438755f, 0.23516317f, {0.00016907333f, 0.0024465332f}, {0.0055882748f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, 0.5f, 3.0f, 1.5f, 1.4f }, /* J6 */
};
#endif
