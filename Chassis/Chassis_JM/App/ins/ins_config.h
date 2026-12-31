#ifndef INS_CONFIG_H
#define INS_CONFIG_H

/*
 * ins 的参数，只有 ins.c 用。
 * 底盘 z 轴（向上）在板子坐标系里是哪个轴、什么符号，即安装矩阵的第三行：只有一个 ±1。
 * 怎么标：车身俯视逆时针转时，发出的角速度应该是正的。待标定
 */
#define INS_UP_AXIS     {0.0f, 0.0f, 1.0f}

/* 静止阈值：标定期间样本和已累加样本的均值差超过它，就从头标定。
   静止时陀螺噪声 RMS 约 0.27 °/s（C 板上实测）；加速度噪声按手册折算约 3 mg，停着还一直重来就放宽 */
#define INS_GYRO_STILL_THRESHOLD_DPS    3.0f    /* °/s */
#define INS_ACC_STILL_THRESHOLD_G       0.03f   /* g，相当于倾斜约 1.7° */

#endif /* INS_CONFIG_H */
