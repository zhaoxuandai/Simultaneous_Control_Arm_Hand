coordinator.c里的五个位姿数组全是占位值，需要根据实际情况修改：
/* 这几个值必须改 */
static const float HOME_JOINT[6]      = {0, 0, 0, 0, 0, 0};        // 用示教器确认
static const float PRE_GRASP_POSE[6]  = {0.30, 0.00, 0.35, ...};   // 实物正上方 ~5cm
static const float GRASP_POSE[6]      = {0.30, 0.00, 0.28, ...};   // 实物所在高度
static const float PLACE_POSE[6]      = {0.10, 0.20, 0.30, ...};   // 目标位置
