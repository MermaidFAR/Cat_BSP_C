# CAT_BSP_C 深度 C 架构规范（Deep Route C）

- **目标仓库**：`/home/far/project/CAT_BSP_C`（与 `CAT_BSP` / `H7_BSP` 并行演进）
- **上游基线**：`/home/far/project/H7_BSP`（`main @ 22451e2`）
- **核心定位**：**默认构建 100% 纯 C11、零 `g++` 依赖的 STM32H7 嵌入式框架 + 可选 Header-Only C++ 现代控制模板扩展层**。

---

## 1. 架构目标与边界

1. **默认固件 100% 纯 C11**：
   - 默认构建（`Debug` / `Release`）仅启用 `C` 与 `ASM`，全程仅调用 `arm-none-eabi-gcc`（编译与链接均不使用 `arm-none-eabi-g++`）。
   - 生成的 `H7_BSP.elf` 不含任何 C++ 运行期或修饰符号（无 `__cxa_*`、无 `_Z*`）。
   - CubeMX 生成的 `Core/`、`Drivers/`、`Middlewares/`、`USB_DEVICE/`、`H7_BSP.ioc`、`STM32H723XG_FLASH.ld` 与 `User_Config/Linker/h7_memory.ld` 保持硬件配置与内存布局不变（`DTCMRAM`、`RAM_DMA` `.dma_buffer`、`RAM_D1`/`D2`/`D3`、FreeRTOS patched port 全部沿用）。
2. **双生态单向依赖**：
   - 核心层全部为标准 C11 `.c/.h`，所有公开头文件使用 `#ifdef __cplusplus extern "C" { #endif ... #ifdef __cplusplus } #endif` 包裹，C 工程与 C++ 工程均可直接 `#include`。
   - 仅将重度依赖编译期维度模板与运算符重载的 4 个数学/现代控制模块隔离至 `User_File/Middleware/Algorithm_Cpp/` 作为可选 Header-Only `.hpp`，默认纯 C 固件构建完全不触碰该目录。
3. **行为契约 100% 等价**：
   - 所有既有工程修复与契约必须原样保留：BMI088 默认单位阵标定与 `Set_Mount_Rotation` 右手正交校验、5 次重试初始化与初始化错误掩码、SPI DMA 停止确认与 10 ms 恢复退避、DJI 反馈超时与分组发送、DM 模式应答分流与失败重试状态机、QD4310 协议、W25Q64JV JEDEC 3 字节与内存映射校验、EricTool 有界解析、VQF 数值精度、PID 积分限幅与微分先行滤波、RLS 定向遗忘、PowerControl 功率预算缩放、SpinMode 三态前馈、Sys_Health ABI v4 顺序锁与自动电机探针注册。

---

## 2. 目录分层设计

```text
CAT_BSP_C/
├── Core/                                # CubeMX 生成（保持纯 C 不变）
├── Drivers/ & Middlewares/              # HAL / FreeRTOS / CMSIS-DSP（不变）
├── User_Config/                         # 链接脚本、FreeRTOS SystemView 补丁、调试脚本（不变）
├── User_File/
│   ├── BSP/                             # 6 个外设底层，全部纯 C11 .c/.h
│   │   ├── ADC/bsp_adc.{c,h}
│   │   ├── CAN/bsp_can.{c,h}            # 已有纯 C 基准
│   │   ├── OSPI/bsp_ospi.{c,h}
│   │   ├── SPI/bsp_spi.{c,h}
│   │   ├── UART/bsp_uart.{c,h}
│   │   └── USB/bsp_usb.{c,h}
│   ├── System/                          # 6 个系统服务，全部纯 C11 .c/.h
│   │   ├── Callback/callback.{c,h}
│   │   ├── Critical/sys_critical.h
│   │   ├── Health/sys_health.{c,h}
│   │   ├── IMU/sys_imu.{c,h}
│   │   ├── Init/sys_init.{c,h}
│   │   └── Timestamp/sys_timestamp.{c,h}
│   ├── Middleware/
│   │   ├── Algorithm/                   # 23 个纯 C11 算法，全部 .c/.h（零 C++）
│   │   │   ├── ADRC/alg_adrc.{c,h}
│   │   │   ├── Basic/alg_basic.{c,h}    # 含轻量定长 Struct_Vec2_f32 / Struct_Vec3_f32 / Struct_Mat3_f32
│   │   │   ├── CBF/alg_cbf.{c,h}        # Struct_CBF_Scalar + Struct_CBF_QP (固定上限 4x8, <300 B)
│   │   │   ├── Complex/alg_complex.{c,h}# 独立结构体，脱离矩阵继承
│   │   │   ├── DOB/alg_dob.{c,h}
│   │   │   ├── ESO/alg_eso.{c,h}
│   │   │   ├── FSM/alg_fsm.{c,h}        # 外部状态数组 + ALG_FSM_DEFINE 宏
│   │   │   ├── Filter/
│   │   │   │   ├── AlphaBeta/alg_filter_alpha_beta.{c,h}
│   │   │   │   ├── Frequency/alg_filter_frequency.{c,h} # 外部系数/历史缓冲 + ALG_FILTER_FREQUENCY_DEFINE
│   │   │   │   ├── IIR/alg_filter_iir.{c,h}
│   │   │   │   ├── OneEuro/alg_filter_one_euro.{c,h}
│   │   │   │   ├── Polynomial/alg_filter_polynomial.{c,h}
│   │   │   │   └── VQF/alg_filter_vqf.{c,h}
│   │   │   ├── Fuzzy/alg_fuzzy.{c,h}
│   │   │   ├── LQR/alg_lqr.{c,h}        # 外部静态缓冲 + ALG_LQR_DEFINE（纯 C 全状态反馈）
│   │   │   ├── PID/alg_pid.{c,h}
│   │   │   ├── Pulse/alg_pulse.{c,h}
│   │   │   ├── Quaternion/alg_quaternion.{c,h} # 独立结构体，脱离矩阵继承
│   │   │   ├── Queue/alg_queue.{c,h}    # 字节泛型静态环形队列 + ALG_QUEUE_DEFINE
│   │   │   ├── RLS/alg_rls.{c,h}
│   │   │   ├── SMC/alg_smc.{c,h}
│   │   │   ├── Slope/alg_slope.{c,h}
│   │   │   └── Trajectory/alg_trajectory.{c,h}
│   │   └── Algorithm_Cpp/               # 【可选】仅 4 个 header-only C++17 模板
│   │       ├── alg_matrix.hpp
│   │       ├── alg_filter_kalman.hpp
│   │       ├── alg_filter_ekf.hpp
│   │       └── alg_mpc.hpp
│   ├── Device/                          # 全部纯 C11 .c/.h
│   │   ├── Onboard/
│   │   │   ├── BMI088/
│   │   │   │   ├── Accel/bsp_bmi088_accel.{c,h}, bsp_bmi088_accel_register.{c,h}
│   │   │   │   ├── Gyro/bsp_bmi088_gyro.{c,h}, bsp_bmi088_gyro_register.{c,h}
│   │   │   │   └── bsp_bmi088.{c,h}
│   │   │   ├── Buzzer/bsp_buzzer.{c,h}
│   │   │   ├── Key/bsp_key.{c,h}
│   │   │   ├── Power/bsp_power.{c,h}
│   │   │   ├── W25Q64JV/bsp_w25q64jv.{c,h}, bsp_w25q64jv_register.{c,h}
│   │   │   └── WS2812/bsp_ws2812.{c,h}
│   │   └── Peripheral/
│   │       ├── EricTool/erictool.{c,h}
│   │       └── Motor/
│   │           ├── DJImotor/dji_motor.{c,h}
│   │           ├── DMmotor/dm_motor.{c,h}
│   │           └── QDrive/qd4310.{c,h}  # 已有纯 C 基准
│   ├── Application/                     # 全部纯 C11 .c/.h
│   │   ├── PowerControl/power_control.{c,h}
│   │   └── SpinMode/spin_mode.{c,h}
│   └── Task/                            # 全部纯 C11 .c/.h
│       ├── BMI088_Task.c
│       ├── Can_Tx_Task.c
│       ├── Control_Task.c
│       ├── Ins_Task.c
│       ├── Status_Task.c
│       ├── Storage_Task.c
│       ├── TIM_1ms_Task.c
│       ├── Transport_Task.c
│       └── user_task.h
└── Tests/                               # 全部生产 .c 使用 gcc -std=c11 编译；Algorithm_Cpp 仍由 g++ 验收
```

---

## 3. 纯 C11 编码与接口契约（严格红线）

### 3.1 语法与编译器纪律
- **标准**：GNU C11（`CMAKE_C_STANDARD 11`，固件侧 `CMAKE_C_EXTENSIONS ON` 以支持 `__attribute__` 与 CMSIS 内联汇编；主机测试侧优先 `-std=c11`）。
- **编译警告门禁**：`User_File/` 下所有 `.c` 开启 `-Wall -Wextra -Wdouble-promotion -Wshadow -Wstrict-prototypes`，要求 **0 警告**。
- **禁用项（核心 `.c/.h` 严禁出现）**：
  - `class`、`template`、`namespace`、`using`、`constexpr`、`nullptr`、引用 `&`、函数重载、默认函数参数、结构体声明默认初值、C++ 头文件（`<cstdint>`/`<cmath>`/`<cstring>` 等）。
  - C23 语法 `enum Enum_X : uint8_t` —— 全部改为标准 `typedef enum Enum_X { ... } Enum_X;`。凡需固定字节宽度的结构体/协议/DMA/健康快照字段，使用显式 `uint8_t` 存值或确认 ABI 布局不变。
  - 空参列表必须写 `(void)`，禁止 `()`。
  - 核心库运行期禁止 `malloc`/`free`。
- **单精度浮点**：所有 `float` 常量加 `f` 后缀，单精度数学全部使用 `fabsf`/`sinf`/`cosf`/`sqrtf`/`atan2f`/`asinf`/`expf`/`fmodf`/`fmaxf`/`fminf`，避免隐式提升到 `double`。
- **C/C++ 互通**：每个核心 `.h` 顶部引入标准 C 头（`<stdint.h>`、`<stdbool.h>`、`<stddef.h>`），所有类型/变量/函数声明外层统一包裹 `#ifdef __cplusplus extern "C" { #endif ... #ifdef __cplusplus } #endif`。

### 3.2 统一命名与对象范式（沿用现有 `bsp_can.c` / `sys_health.h` 风格）
- **类型命名**：
  - 实例与配置结构体：`typedef struct Struct_<Module> { ... } Struct_<Module>;`（既有已公开的 `PID_InitTypeDef`、`PowerControlConfig_t`、`SpinConfig_t`、`SpinOutput_t`、`QD4310_Motor_t` 保持兼容）。
  - 枚举：`typedef enum Enum_<Module>_<Name> { ... } Enum_<Module>_<Name>;`，枚举值带模块大写前缀。
- **方法映射**：
  - 原 `Class_Foo::Bar(a, b)` → `Foo_Bar(Struct_Foo *self, a, b)`；只读方法首参为 `const Struct_Foo *self`。
  - 全局单例保留清晰变量名（如 `BSP_BMI088`、`BSP_W25Q64JV`、`BSP_Power`、`BSP_Buzzer`、`BSP_Key`、`BSP_WS2812`、`EricTool_USB`、`EricTool_UART`），所有函数显式接收 `self` 指针（无隐藏全局耦合）。
- **默认值安全契约（防 `memset(0)` 踩坑）**：
  - 凡原 C++ 版存在非零结构体成员默认值或非零函数默认参数的模块，**必须提供 `*_Default_Config()` 函数**，例如：
    - `PID_Default_Config(PID_InitTypeDef *cfg)`（`D_T = 0.001f`，其余清零）
    - `VQF_Parameter_Default(Struct_VQF_Parameter *param)`（与原 `Struct_VQF_Parameter` 13 项默认值完全一致）
    - `BMI088_VQF_Config_Default(Struct_BMI088_VQF_Config *cfg)`（`Gyro_D_T = 0.0005f`, `Accel_D_T = 0.004f` + VQF 默认参数）
    - `BMI088_Calibration_Default(Struct_BMI088_Calibration *cal)`（`Accel_Affine = I3` 单位阵，零偏全 0）
    - `DJIMotor_Default_Config(Struct_DJIMotor_Init_Config *cfg)`（`feedback_timeout_ms = 20`, `control_mode = DJI_MOTOR_CONTROL_CURRENT` 等）
    - `DMMotor_Default_Config(Struct_DMMotor_Init_Config *cfg)`（`position_max = 12.5f`, `velocity_max = 30.0f`, `torque_max = 10.0f`, `feedback_timeout_ms = 100`）
    - `EricTool_Config_Default(...)`（`Frame_Tail = ERICTOOL_DEFAULT_FRAME_TAIL`）
    - `PowerControl_Default_Config(...)` / `SpinMode_Default_Config(...)`
  - 对于 `BMI088` 在首次 `Init` 前若未调用 `Set_Calibration` / `Set_Mount_Rotation` / `Set_VQF_Config`，结构体零初始化状态下 `Init` 内部须检测未配置标志并自动装载默认单位阵与默认 VQF 参数（保证静态全局 `Struct_BMI088 BSP_BMI088;` 零初始化后直接调 `BMI088_Init(&BSP_BMI088)` 行为与 C++ 版 100% 一致！）。**这一点对所有静态全局器件实例（BMI088/Accel/Gyro/W25Q64JV/EricTool/PID/VQF/Power/Buzzer/Key/WS2812）同样适用。**

---

## 4. 关键模块专项纯 C 改造方案

| 模块 | 纯 C11 核心方案 | 关键细节 |
| --- | --- | --- |
| `alg_basic` | 新增 `Struct_Vec2_f32` / `Struct_Vec3_f32` / `Struct_Mat3_f32`；模板限幅/绝对值改显式类型内联函数 | `Basic_Math_Constrain_f32` / `_i32` / `_Ptr_f32`、`Basic_Math_Abs_f32` / `_i32`；重载端序反转拆为 `Basic_Math_Endian_Reverse_16`（原地）与 `Basic_Math_Endian_Reverse_16_Copy`（源到目标），32 位同理 |
| `alg_quaternion` | 独立 `typedef struct Struct_Quaternion_f32 { float Data[4]; } Struct_Quaternion_f32;` | 彻底脱离 `alg_matrix.hpp` 继承；提供 `Quaternion_Identity/Create/Add/Sub/Scale/Mul/Conjugate/Inverse/Normalize/Norm/Rotate_Vector/From_Euler/To_Euler/From_Axis_Angle/To_Axis_Angle/Slerp` 等完整等价函数 |
| `alg_complex` | 独立 `typedef struct Struct_Complex_f32 { float Real; float Imaginary; } Struct_Complex_f32;` | 彻底脱离 `alg_matrix.hpp` 继承；提供加减乘除、共轭、模长、幅角等完整等价函数 |
| `alg_fsm` | `Struct_FSM` 持有 `Struct_Status *Status; uint8_t Status_Max; uint8_t Now_Status_Serial;` | 提供 `FSM_Init(&fsm, buf, max, init_serial)` 与静态声明宏 `ALG_FSM_DEFINE(name, status_max)` |
| `alg_queue` | 字节泛型静态循环队列 `Struct_Queue`（`uint8_t *Buffer`, `Elem_Size`, `Max_Size`, `Front`, `Rear`, `Length`） | 提供 `ALG_QUEUE_DEFINE(name, type, max_size)` + `Queue_Init/Push/Pop/Get_Front/Get_Rear/Get_Length/Clear`，返回 `bool` 表示空/满状态，零堆分配 |
| `alg_filter_frequency` | `Struct_Filter_Frequency` 持有 `float *System_Function; float *Input_Signal; uint32_t Order;` | 提供 `ALG_FILTER_FREQUENCY_DEFINE(name, order)` + `Filter_Frequency_Init/Reset/Set_Now/Calculate/Get_Out` |
| `alg_cbf` | `Struct_CBF_Scalar` + `Struct_CBF_QP`（固定上限 `CBF_QP_MAX_CONTROL_DIM=4`, `CBF_QP_MAX_CONSTRAINTS=8`） | `CBF_QP` 运行时记录 `Control_Dim`/`Max_Constraints`，整体 <300 B，完整保留 Gershgorin 步长、Nesterov 加速对偶梯度与 polish 逻辑 |
| `alg_lqr` | `Struct_LQR` 持有外部静态数组指针（`K`, `X_Ref`, `X_Now`, `U_Min`, `U_Max`, `Out`）+ `State_Dim`/`Control_Dim` | 提供 `ALG_LQR_DEFINE(name, state_dim, control_dim)`，保留全量有限性检查与失败回退零输出契约 |
| `alg_filter_vqf` | 输入输出 `Class_Matrix_f32<3,1>`/`<2,1>` 统一改为 `Struct_Vec3_f32`/`Struct_Vec2_f32` | 保持 VQF 双精度/单精度内部数值实现与官方参考误差基准完全一致 |
| `Algorithm_Cpp/` | 移入 `alg_matrix.hpp`、`alg_filter_kalman.hpp`、`alg_filter_ekf.hpp`、`alg_mpc.hpp` | `alg_matrix.hpp` 仅依赖 `#include "alg_basic.h"`（通过其自带的 `extern "C"`）与标准 C++ 头；保持原 `Class_Matrix_f32`/`Class_Filter_Kalman`/`Class_Filter_EKF`/`Class_MPC` API 不变，供 C++ 任务及现有现代控制回归测试直接使用 |
| `sys_timestamp` | 纯 C `SYS_Timestamp_Init` / `Get_Current_Timestamp` / `Get_Now_Second` / `Get_Now_Millisecond` / `Get_Now_Microsecond` / `TIM_3600s_PeriodElapsedCallback` + `Struct_Time` 与运算函数 | 去除 `Class_Timestamp` / `Class_Time` 运算符重载，保持 64 位无撕裂溢出读取逻辑 |
| `bsp_bmi088` (+ Accel/Gyro) | 用 `Struct_Vec3_f32`、`Struct_Mat3_f32`（`float Data[9]`）与 `Struct_Quaternion_f32` 替代模板矩阵；用带临界区的 typed copy 替代 `Get_Atomic_Copy<T>` | 完整保留 5 次重试、默认单位阵标定、独立 `Set_Calibration`、`Set_Mount_Rotation` 右手正交检验、10 ms SPI 恢复退避、FIFO/温控/健康快照 |
| `dji_motor` / `dm_motor` | `Struct_DJIMotor`、`Struct_DJIMotor_Group`、`Struct_DMMotor` | 保留全部反馈解算、超时清零、DM 模式应答分流状态机及 `Sys_Health_Register_Motor()` 自动注册 |
| `erictool` | `Struct_EricTool_UART` / `Struct_EricTool_USB` | 重载 `Set_Data` 拆为 `EricTool_UART_Set_Data`（指针数组+计数）与 `EricTool_UART_Set_Data_Variadic`（变参），USB 同理 |
| `spin_mode` / `power_control` | `Struct_SpinMode`（内嵌 `Struct_FSM` + `Struct_Status Status_Buf[3]`，直接 `cosf`/`sinf` 二维旋转）与 `Struct_PowerControl`（内嵌 `Struct_RLS`） | 保持全部配置校验、输出结构与前馈语义 |

---

## 5. 构建系统改造要求

1. **`cmake/gcc-arm-none-eabi.cmake`**：
   - 将 `CMAKE_LINKER` 从 `${TOOLCHAIN_PREFIX}g++` 改为 `${TOOLCHAIN_PREFIX}gcc`。
   - 默认不触发 C++ 编译器；仅保留 `CMAKE_CXX_COMPILER` 与 `CMAKE_CXX_FLAGS` 变量定义，供用户在自己的应用工程显式 `enable_language(CXX)` 时复用。
2. **`CMakeLists.txt`**：
   - 保持 `CMAKE_C_STANDARD 11`、`enable_language(C ASM)`。
   - `target_sources` 中全部 `User_File/` 源码改为 `.c`（共 0 个 `.cpp`）。
   - `target_include_directories` 仅包含核心纯 C 目录（不包含 `Algorithm_Cpp`；用户开 C++ 时自行添加）。
   - 移除仅用于 C++ 的 `CMAKE_CXX_FLAGS_DEBUG` 与 `list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)`。
   - `User_File/` 下所有 `.c` 统一附加 `-Wextra -Wdouble-promotion -Wshadow -Wstrict-prototypes`。
3. **验证门禁**：
   - `cmake --preset Debug && cmake --build --preset Debug`：0 错误，`User_File/` 0 警告。
   - `cmake --preset Release && cmake --build --preset Release`：0 错误，`User_File/` 0 警告。
   - 检查 `build/Debug/compile_commands.json` 与 `build/Debug/H7_BSP.elf` 符号表：0 条 `g++` 编译命令，0 个 `__cxa_*` 或 `_Z*` 符号。

---

## 6. 主机测试与回归验收清单

所有既有 7 组主机测试全部迁移并保持通过，同时强制要求**所有被测核心 `.c` 源码以 C11（`gcc`）编译**：

1. `Tests/RLS`（6 项）
2. `Tests/PowerControl`（4 项）
3. `Tests/BMI088`（7 项）
4. `Tests/SPIRecovery`（7 项）
5. `Tests/Algorithm_Bench`（`test_filters_and_shaping`、`test_math_and_containers`、`test_modern_control`、`vqf_cli_runner` + `quaternion_link_probe`；核心算法以 C11 编译为静态库，`Algorithm_Cpp` 4 个模板头以 C++17 测试）
6. `Tests/Audit_20261130`（`devices`、`estimators`、`storage`、`usb` 四组全通，其中 `kalman_ekf_boundary` 验收 `Algorithm_Cpp/`）
7. `Tests/System_HIL_Bench`（6 场景全通，开启 ASan + UBSan）
8. 额外纯 C11 头文件自包含检查：用 `arm-none-eabi-gcc -std=c11 -fsyntax-only` 验证核心纯 C 头文件无 C++ 泄漏。

---

## 7. 文档与仓库纪律

- 更新根目录 `README.md` 与 `README.en.md`，清晰说明 **CAT_BSP_C（深度 C 版）** 的定位、纯 C11 核心与可选 `Algorithm_Cpp/` 分层、纯 C 构建与调用示例。
- 严格遵守本地 Git 授权边界：**仅修改工作区文件，不执行 `git commit` 或 `git push`**，交付后由用户审阅再决定提交与推送。
