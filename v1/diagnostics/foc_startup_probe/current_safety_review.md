# 当前代码的电流风险审查

> 当前状态更新：用户已要求完整回退电流风险修复，源码恢复为本审查所对应的修复前版本。后面的修复完成说明是历史记录。见 [回退记录](rollback_status.md)。

> 本文记录修复前的审查结果。2026-10-06 已完成相应软件修复；当前实现、保护阈值和验证结果见 [修复记录](current_safety_fix.md)。本文“本轮只增加诊断”等表述均指最初的审查轮次，不能用来描述修复后的固件。当前严格回归日志为 `host-safety-regression.log`。

审查日期：2026-10-06。标准：任何可能造成非预期大电流，或在异常状态下继续维持大电流的行为，都作为缺陷记录。仅检查当前工程实际使用的 APP、BSP、UserLib/AS5047P 和 FOC_Core 路径；不把 Reference 或未调用的旧 APP/FOC.c 当作当前控制链。

结论：存在多项缺陷。自检电流没有得到闭环约束，运行时没有实测相电流过流跳闸，若干故障路径不能及时使功率输出进入受保护的状态。`init: all checks passed` 不代表这些保护存在。

本轮只增加主机诊断与文档，没有改动固件控制源代码、用户参数或烧录板子。

## 当前配置

- VBUS 配置 14.8 V，最大相电压配置 12 V，PWM 20 kHz，占空比上限 0.92。
- 用户当前 `FOC_MOTOR_INIT_RESISTANCE_OHM=1.0f`，直接相参数模式。因此速度环 Iq 上限是 **12 A**，不是原先 3 A。该处注释仍写 4 ohm/3 A。
- 目标 700 rad/s，速度 Kp=0.2、Ki=0.09；电流 Kp=0.1、Ki=10。
- 编码器固定反馈、双 ISR；软切换、重初始化、齿槽标定目前关闭。关闭的功能没有列为当前运行缺陷。
- 电源的直流输入限流不能直接约束所有相电流、鸣响自检电流或制动续流电流。

## 按优先级列出的缺陷

P1：应先处理的失控/过流保护缺口。P2：可能放大电流或让控制边界失真，需要随后处理。优先级不等于已经测到硬件损坏。

### 1. [P1] 半桥鸣响自检没有电流反馈或过流切断

[APP/main.c:12](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/APP/main.c:12) 在 FOC_App_Init 之前执行鸣响；ADC 由之后的平台初始化才配置。自检 [motor_selftest.c:218](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/APP/motor_selftest.c:218) 固定打开一相低桥，并让其他相高桥输出 5% 偏置、0/10% 调制。

六声的主动激励累计约 1.44 秒。14.8 V 下，单个高桥 5%/10% 占空比对应的平均开关节点激励量级是 0.74/1.48 V；这不是电流上限，也不是准确的电机相电压/电流预测。实际峰值取决于绕组电阻、电感、转子位置和续流路径。代码只检查 BSP 调用成功，无法判断电气自检是否正常。

建议：功率自检前建立可靠的电流采样和快速切断；使用受约束的电流/脉冲能量及总时长，而不是仅用固定占空比。缺少保护时应避免对电机直接执行这个鸣响流程。

### 2. [P1] 零位/方向标定是持续开环电压，绕过运行时 Iq 上限

[foc_ctrl_init.c:45](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_init.c:45) 直接施加 `Ud=12*0.0416667≈0.5 V`。采样等待 [foc_ctrl_actuation.c:241](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_actuation.c:241) 只读取角度，不检查电流；启动期间控制回调关闭。

`audit-align` 执行实际标定代码：带电对齐等待累计 952 ms，带电期间电流读取次数 **0**。这个时间是主机理想标定响应下的记录，不是硬件峰值电流测量。0.5 V 在低阻绕组上也可能产生大电流；不能按配置占位电阻推算安全性。

建议：未知电角度阶段仍可在固定定子坐标系监测/限制电流，加入标定专用阈值、缓升、总超时和立即退出关断。

### 3. [P1] 没有实测相电流过流跳闸，也没有启用 TIMER0 Break

[foc_ctrl_executor.c:173](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_executor.c:173) 采样之后直接进行变换和电流控制；故障类型仅覆盖采样无效等情况，没有相电流/总电流幅值越限处理。Iq 指令限幅无法限制 Id、瞬态电流或硬件短路电流。

`audit-overcurrent` 注入有效的 Ia=20 A、Ib=-10 A：当前 Iq 指令上限 12 A，系统仍 `run=1,fault=0`。[bsp_tim.c:432](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/BSP/bsp_tim.c:432) 明确配置 `TIMER_BREAK_DISABLE`。本次没有原理图，不能确认驱动芯片是否另有自带过流保护；固件没有使用其快速故障输入。

建议：加入独立的相电流峰值与持续电流阈值、故障锁存；若硬件具有比较器/FAULT，接入异步功率切断。软件阈值不能替代短路级硬件保护。

### 4. [P1] 零漂校准失败后仍允许带电标定和启动

[foc_sensor.c:159](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L3_Hal/foc_sensor.c:159) 在样本不足或平均偏移过大时，清零 offset 后返回，没有失败状态。[foc_ctrl_init.c:406](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_init.c:406) 又无条件置 `adc_valid=1`。

`audit-zero-failed` 让所有电流读取失败，实际初始化仍打印 all checks passed，并完成 0.5 V 对齐。错误 offset 会把反馈电流与真实电流混淆；有效样本不足时更不能证明电流反馈可用。配置的零漂 spread 阈值也没有在当前校准中使用。

建议：校准必须返回成功/失败，并在任何带电动作之前验证；偏移、噪声、样本新鲜度失败均禁止启动。

### 5. [P1] FullStop 的零占空比是低桥短接制动，并非六管关断

[foc_ctrl_executor.c:60](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_executor.c:60) 最终调用 [foc_ctrl_actuation.c:178](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_actuation.c:178) 写三相 duty=0。TIMER0 总输出没有关闭；主 PWM0、互补输出使能且有效电平高，因此三个低桥导通。

`audit-stop` 验证停机仍沿用启动的 PWM 门控，输出 0/0/0。高速转子能在短接制动路径产生电流，电源读数不反映全部续流电流。低桥短接产生较大制动电流的机制见 [TI 制动说明](https://www.ti.com/document-viewer/lit/html/SSZTDA3/GUID-4A4EC389-64F0-4F31-9DAF-438F56ECF2C6)。PWM0/互补输出语义见 [GD32F30x 手册](https://www.gd32mcu.com/data/documents/userManual/GD32F30x_User_Manual_Rev2.9.pdf)。

建议：区分关断滑行、受控制动和故障紧急输出；故障路径不应无条件使用无电流约束的短接制动。具体关断和续流策略需要结合驱动器及母线吸收能力确认。

### 6. [P1] 快速环读到失效电流或编码器后不能立即停止危险输出

[foc_ctrl_executor.c:174](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_executor.c:174) 在 ADC 读取失效时直接 return，保留上一组 PWM；故障要等 1 kHz 控制周期检查。`audit-sample-failure` 中 PWM 写入次数及原先非零输出均不变，fault=0。

编码器失效时 SourceMgr 发布 valid=0，却保留旧电角度；电流环没有以该 valid 状态门控输出。`audit-encoder-fast` 显示 encoder_valid=0/source_valid=0 后仍新增一次 PWM 写入，fault=0。在下一控制检查前，高速旋转电机可能按过期角度持续施压。

建议：在 20 kHz 快速路径立即阻断失效反馈的驱动，并统一进入可靠的故障输出策略；慢周期负责日志和恢复流程。

### 7. [P1] ADC/电流环停止更新后没有新鲜度超时

[foc_platform_api.c:282](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/APP/foc_platform_api.c:282) 只检查采样序号是否为零，既不检查序号是否前进，也没有样本 age。旧样本与 ADC 原始值到达量程边缘也仍被当成有效电流。

当前 ADC 回调同时驱动电流环；若 ADC 中断消失，PWM 硬件继续运行，最后的 adc_valid 和 encoder_valid 都可能滞留。`audit-adc-stopped` 停止所有 ADC/PWM 回调一秒，保留 1 kHz tick，结果仍 run=1/fault=0/adc_valid=1。

建议：采样与电流环分别维护序号/时间戳；由独立于 ADC 回调的监控源检查超时。ADC 饱和、异常范围和持续不可信反馈也需要故障路径。

### 8. [P1] 电流 PID 没有按实际 dq 输出电压做抗饱和

[foc_ctrl_current_loop.c:43](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_current_loop.c:43) 每步无条件积分，仅用配置的 ±12 V 输出范围限制积分；实际 [foc_ctrl_actuation.c:48](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_actuation.c:48) 把 dq 合成矢量压到约 7.18 V，没有回送两个 PID。

`audit-windup` 使用实际电流环和输出模块：持续不能跟踪 12 A 后，Uq_cmd=12 V、Uq_applied=7.178 V、积分=2.4；将目标改为 0 且实测 Iq=6 A，下一步仍 Uq_cmd=12 V。这会在负载解除/恢复供电时延长强驱动，增加过冲风险。该用例是控制计算的故障注入，不是实机电流峰值预测。

建议：结合最终应用的 Ud/Uq 做条件积分或反算抗饱和；Id、Iq 两个积分器均需处理，并验证限幅退出过程。

### 9. [P1] 持续堵转仍无限期请求最大电流

当前没有堵转时限、持续高电流/I²t 或温度降额路径。`audit-stall` 保持机械角不变 20 秒，仍 run=1/fault=0/Iq_target=12 A。

建议：区分启动允许时间、正常负载和堵转，在明确电机/驱动热能力后实现超时/降额/锁存。不能仅靠电源输入电流判断绕组发热。

### 10. [P1] 电阻占位值决定可请求的最大电流，缺乏独立安全边界

[foc_ctrl_cfg.c:94](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/FOC_Core/src/L2_Core/Control/foc_ctrl_cfg.c:94) 用 max_phase_voltage/phase_resistance 得到上限。[项目配置:44](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/APP/FOC_Config/LS_Config/foc_cfg_init_values.h:44) 已改为 1 ohm，故当前上限由 3 A 变为 12 A；并非只提高到 4 A。更小的电阻会进一步放大上限。

这个公式不能代表电机/驱动/采样允许的最大电流。也没有独立的 Id 或总电流幅值安全限制。建议独立设置 Iq 指令、实际瞬态过流及持续电流界限，电阻仅保留真实模型用途；超出已确认硬件能力的配置必须拒绝。

### 11. [P1] CPU 异常时只死循环，PWM 可能一直保持

[gd32f30x_it.c:57](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/BSP/gd32f30x_it.c:57) 的 HardFault，以及 MemManage/BusFault/UsageFault 都只无限循环，没有清 TIMER0 总输出或驱动使能。应用没有配置独立看门狗，Break 又关闭。

这项由静态代码确认，没有在真实 MCU 上制造故障。若异常发生在带电时，硬件计数器可以继续输出旧 PWM，而电流闭环已经停了。建议在异常入口采用不依赖失效控制状态的立即切断，并设计独立看门狗/硬件故障切断。

### 12. [P2] 母线测量变化不更新 PWM 归一化，测量失效也不清有效状态

`motor.params.vbus_voltage` 只在初始化赋配置值；后续 `Sensor_ReadVBUS` 更新 sensor 数据，但 SVPWM 和 dq 限幅仍使用 params 的 14.8 V。`audit-vbus-model` 改变模拟母线至 20 V：测量值 20 V，PWM 归一化仍是 14.8 V。实际输出与命令因而可能按 20/14.8 放大；闭环未必能在变化瞬间补偿，自检开环电压也依赖该错误基准。

[foc_platform_api.c:344](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/APP/foc_platform_api.c:344) 一旦拿到有效 VBUS，后续转换卡住仍返回旧值有效；`Sensor_ReadVBUS` 失败也不清 vbus_valid。当前保护只看滤波电压是否低于 8 V，没有母线失效/过压退出。

建议：使用最新可信且有时间戳的 VBUS 做控制归一化；异常采样应使有效状态失效；电压阈值及再生/制动策略结合功率硬件确定。

## 其他需要约束的入口

串口允许运行中直接改变电流 PID 的 Kp/Ki/Kd，没有无扰切换。改变 Ki 时现有积分未重建，积分贡献会立即按新 Ki 放大；两轴参数也不是一个原子配置提交。应在停机更新，或采用完整的无扰切换和快速保护。此入口的电流后果没有做独立实机验证，未与上面的故障注入结果混为一谈。

当前半桥自检切换前会先写高桥零占空比、等待 1 ms 再开低桥，正常互补 PWM 有 500 ns 死区；此次没有发现正常序列明确把同一相高/低桥同时命令导通的代码。因此不把“已经存在直接直通”作为已确认结论。但该死区数值是否适配实际 MOS/驱动器仍需要硬件波形确认。

## 验证方法与边界

执行：`diagnostics/foc_startup_probe/run_current_risk_audit.ps1`。先运行原有八个主机回归场景，它们通过；再运行十个保护审查场景，它们的安全检查都返回 2，表示对应缺陷被复现。脚本本身返回成功仅表示审查完成，不表示固件安全检查通过。完整结果在 [host-current-risk-audit.log](/E:/GD32_Proj/F303CCT6/F303CCT6_FOC_as5047p_clone/diagnostics/foc_startup_probe/host-current-risk-audit.log)。

主机运行实际 FOC 初始化、执行器、电流 PID、SourceMgr 和 SVPWM 代码，模拟输入及 MCU 平台操作。它可以确认保护逻辑缺口，不能证明电机实际峰值电流、MOS 的真实导通波形、ADC 标定精度或最大安全额定值。鸣响、Break、CPU 异常及母线采样缓存的补充结论来自实际板级源码。

修复顺序建议：先建立全阶段通用的紧急输出与独立电流保护，再约束鸣响/角度标定并禁止校准失败启动；随后修复反馈失效/更新超时、积分饱和退出、堵转热保护及 VBUS 基准。不要以继续增加 Iq 或速度增益代替这些保护。
