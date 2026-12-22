# BMI088 和 Attitude 姿态解算

`BMI088.c/.h` 是 BMI088 的 SPI 驱动，默认适配 C 板片选 PA4（加速度计）、PB0（陀螺仪）。最早移植自 `C:\Clion\IMU\Core\Drivers\BMI088`，后来整个重写过，原来的只剩寄存器定义和初始化顺序。

`Shared/Algorithm/Attitude.c/.h` 移植自 `C:\Clion\IMU\Core\Algorithm`，保留原来的 Mahony 算法、名称和接口。它引用 BMI088 与 IST8310 设备类型：给 `Attitude_Update()` 提供磁力计时参与磁场修正，传入 NULL 时仅使用六轴，yaw 会漂移。和原版比多了 `Attitude_InitFromAcc()`（没有磁力计时用静止加速度初始化 roll / pitch），删了 `Attitude_CollectStartupAverage()`（死等 500 帧 BMI088 与 50 帧 IST8310，没有超时）；Attitude.c/.h 因此不再与源工程的文件哈希一致。只有 BMI088 时用 `Attitude_Update(&imu, NULL, dt_s)`，`dt_s` 应为实际样本时间间隔；传入磁力计前需完成其外设和采样接入，统一坐标系并确认有效数据。

`Shared/Devices/IST8310` 来自原工程的磁力计驱动。适配头文件以允许在未启用 I2C 的工程中编译；DRDY 中断只记录事件，由 `IST8310_Update()` 在主循环启动 I2C DMA，避免在中断中启动 HAL I2C 时潜在等待。需要确保主循环持续调用 Update，清除 DMA 出错状态并处理采样超时。

## 驱动接口

- `BMI088_Init(hspi)`：阻塞 77~92 ms。两颗都软复位、查 ID、配量程 / 采样率 / 带宽、打开陀螺仪新数据中断（INT3），再回读 7 个配置寄存器；返回 `BMI088_Status_t`。每次写寄存器后等 1 ms，盖住手册要求的写间隔（挂起模式 1000 µs）、加速度计软复位后 1 ms 的启动和 ACC_PWR_CTRL 后的 450 µs；陀螺仪软复位、切正常模式后各等 30 ms。成功之前 `BMI088_StartSample()` 一律拒绝（DRDY 在 Init 中途就打开了）。
- `BMI088_StartSample()`：空闲时启动一次采样、返回 HAL_OK；正在读、或者读完还没取走时返回 HAL_BUSY，不碰片选。可以在中断里调。
- 一次采样两段 DMA：加速度计 0x12 起 6 字节 → 陀螺仪 0x02 起 6 字节；每 100 个样本（`BMI088_TEMP_EVERY`）再接一段温度，0x22 起 2 字节（加速度计读要多收一个 dummy 字节）。一段读完在 SPI 完成回调里接着启动下一段，这要求 TX DMA 的中断优先级比 RX 的高，见下面「接段的中断优先级」。温度那段出错（出错回调）时这个样本作废，下一个样本接着读温度；初始化后第一个样本就读。工程要在 `HAL_SPI_TxRxCpltCallback` / `HAL_SPI_ErrorCallback` 里转给 `BMI088_SPI_TxRxCpltCallback` / `BMI088_SPI_ErrorCallback`。出错回调：拉高片选、回到空闲，下一次 StartSample 照常启动（HAL 的 SPI 出错处理会停掉两路 DMA、把句柄放回 READY）。DMA 启动失败时驱动也回到空闲，但 HAL 的 SPI 句柄可能就此卡在忙，之后都起不来。
- `BMI088_IsSampleReady()`、`BMI088_GetSample(&d)`：三段都读完才 ready；GetSample 取走样本（g、°/s、℃）并回到空闲。ready 期间不会启动下一次、DMA 缓冲区不会变，所以直接从缓冲区解析，不另拷一份。角速度没减零偏，零偏由 ins 自己存、自己减。温度寄存器 1.28 s 才更新一次（手册 5.3.7），所以隔 100 个样本才读一次，中间的样本给最近一次读到的；TEMP_MSB 为 0x80（无效）时给 NAN，用之前要判。

## 硬件接入状态

云台工程已由 CubeMX 配置 BMI088 SPI1（PB3 SCK、PB4 MISO、PA7 MOSI）、片选、DMA 和 PC4/PC5 普通输入。Gimbal_test、Gimbal_test_RS05、Gimbal_test_JM、Gimbal_F405_JM、Chassis_3508、Chassis_JM 的 `App/ins` 用它：`INS_Init()` 调 `BMI088_Init()`，`INS_Update()` 取样本、标定零偏和初始姿态、用样本里的温度控加热；robot.c 把 HAL 的 SPI 完成 / 出错回调转给本驱动。IST8310 的 I2C3（PA8/PC9）、PG6 复位和 PG3 DRDY 尚未配置，故不能使用磁力计。

陀螺仪数据就绪（DRDY）：`BMI088_Init()` 打开新数据中断并映射到 INT3（推挽、高有效，每个新样本一个 280~400 µs 的高脉冲），三个寄存器也在回读校验里。C 板 INT3 接 PC5、F405 板接 PC4。Gimbal_test_RS05 把 PC5 配成上升沿 EXTI，在 EXTI 回调里调 `BMI088_StartSample()`，每个样本出来就读一次（见该工程 notes「第 1 步」），从它复制的 Gimbal_test_JM（PC5）、Gimbal_F405_JM（PC4）一样；Gimbal_test 和 F405 的两个底盘工程（Chassis_3508、Chassis_JM）的这个脚还是普通输入，仍在 1 ms 的主循环里调 `BMI088_StartSample()`，读的是那一刻最新的样本，和 DRDY 不同步。

SPI 归属：初始化以后只有这条 DMA 链用 SPI1，没有别的阻塞读，所以 StartSample 放在中断里调、放在主循环里调都行。

接段的中断优先级：下一段是在 RX DMA 的完成中断里起的，这时上一段 TX DMA 的完成中断必须已经处理完（HAL 的 TX 句柄回到 READY）。不然 `HAL_SPI_TransmitReceive_DMA` 起完 RX 再起 TX 时返回 HAL_BUSY；F4 HAL 1.8.5 的这个分支只置 ErrorCode、解锁，不撤销已经起来的 RX，SPI 句柄留在 BUSY_TX_RX，之后每次启动都返回 HAL_BUSY，复位前不再有样本。卡住的现场：`hspi1` 的 State 5（BUSY_TX_RX）、ErrorCode 0x10（HAL_SPI_ERROR_DMA），RX DMA 还开着、NDTR 是那一段的长度，SPI CR2 只有 RXDMAEN。TX DMA 写完最后一个字节时 SPI 还有两个字节没移完（移位寄存器里一个、DR 里一个，5.25 MHz 时约 3 µs），所以 TX 的完成中断平时先处理；两路 DMA 中断同级时，要是这时 CPU 在更高优先级的中断里（CAN 接收、USB）超过这段时间，出来时两个都挂着，NVIC 先处理中断号小的那个，就是 RX（SPI1_RX 在 DMA2 Stream0，TX 在 Stream3）。所以 .ioc 里 SPI1_TX 的 DMA 中断抢占优先级要比 SPI1_RX 的高（数值小）。

2026-10-27：原始 Attitude 源码两文件与源工程 SHA-256 一致；目标 ARM 编译器单独编译 Attitude 和 IST8310 通过；主机姿态解算及 IST8310 延迟处理模拟通过。完整工程构建因用户云台代码的 Gimbal_Update 声明和定义参数不一致而失败；未烧录或进行实物测试。
