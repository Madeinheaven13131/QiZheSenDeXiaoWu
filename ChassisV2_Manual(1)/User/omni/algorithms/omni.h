#ifndef OMNI_ALGORITHMS_OMNI_H
#define OMNI_ALGORITHMS_OMNI_H

#define OMNI_WHEEL_NUM  (4U)

/**
 * 将地面坐标系速度转换为车体坐标系速度。
 *
 * 两个坐标系都使用X向前、Y向左。yaw为车体相对上电初始方向的航向角，
 * 逆时针为正。转换只改变速度方向，不改变平移速度的合成大小。
 */
void Omni_FieldToBody(float field_vx,
                      float field_vy,
                      float yaw,
                      float *body_vx,
                      float *body_vy);

/**
 * 根据车体坐标系平移速度计算剩余轮速能够提供的最大旋转角速度。
 * 返回值为非负rad/s；纯平移占满轮速时返回0。
 */
float Omni_GetWzLimit(float vx_mps,
                      float vy_mps);

/**
 * 将车体速度解算为四轮电机转子转速，顺序为FL、FR、RL、RR。
 * 返回四轮统一限速系数；未触发限速时返回1.0f。
 */
float Omni_Calc(float vx_mps,
                float vy_mps,
                float wz_radps,
                float rpm[OMNI_WHEEL_NUM]);

#endif
