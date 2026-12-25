#ifndef USER_MATH_H
#define USER_MATH_H

/* 与硬件无关的小工具函数，底盘、云台都能用。 */

/* 把 value 限制在 [min, max]。 */
float Math_Clamp(float value, float min, float max);

/* 把角度换算到 -180~180 度。角度误差、跨 ±180° 的目标都要先过一遍这个。 */
float Math_WrapDeg180(float deg);

/* 一阶低通走一步：返回 last + (input - last) × k，调用者把返回值存下来，下一步当 last 传进来。
   k 取 0~1，1 就是不滤：k = 调用周期 / 时间常数 τ（τ 比周期大得多时才准），分界频率 = 1 / (2π × τ)。
   例：1 ms 调一次、τ = 32 ms，k = 1/32，分界 5 Hz。 */
float Math_LowPass(float last, float input, float k);

/* 角度用的一阶低通：差和结果都折到 ±180°，跨 ±180° 时走近路。k 同上。 */
float Math_LowPassDeg180(float last, float input, float k);

#endif /* USER_MATH_H */
