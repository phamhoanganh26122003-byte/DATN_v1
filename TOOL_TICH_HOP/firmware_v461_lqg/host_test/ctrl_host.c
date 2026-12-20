/* Host test: doc chuoi dau vao (yq, yw) tu stdin dang nhi phan float32, chay ctrl_step, ghi u va hold. */
#include <stdio.h>
#include <stdlib.h>
#include "ctrl_runtime_v461.h"
int main(int argc, char **argv) {
    if (argc < 4) return 2;
    int n = atoi(argv[1]); uint8_t mode = (uint8_t)atoi(argv[2]), apply = (uint8_t)atoi(argv[3]);
    ctrl_state_t s; ctrl_reset(&s);
    float yq[6], yw[6], dq[6] = {0};
    for (int k = 0; k < n; k++) {
        if (fread(yq, 4, 6, stdin) != 6 || fread(yw, 4, 6, stdin) != 6) return 3;
        ctrl_step(&s, yq, yw, dq, mode, apply);
        fwrite(s.u, 4, 6, stdout); fwrite(s.hold, 4, 6, stdout);
    }
    return 0;
}
