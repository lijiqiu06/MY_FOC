# 临时启动电流旁路（2026-10-06）

用户明确要求临时关闭限流，走完自检与正常转动逻辑。此版本仅旁路自检/低桥准备/对齐阶段的电流限幅和峰值跳闸。保留低桥先开启、自然 PWM 更新、所有声数/频率/间隔、编码器标定和正常控制流程。

唯一开关：`APP/FOC_Config/LS_Config/foc_cfg_init_values.h` 中 `FOC_DEBUG_BYPASS_STARTUP_CURRENT_GUARD` 当前为 **1**。恢复 **0** 后重新编译即可恢复 1.5 A 校准幅度限制及 3 A 校准峰值跳闸。通用核心默认值为 0，项目临时配置明确启用旁路。

旁路开启时校准幅度系数为 1，完整应用原有音调占空比及 0.5 V 对齐电压；不是仅取消报错后继续隐式限幅。正常运行 Iq 上限仍 ±12 A，相峰 15 A、I²t 和堵转检查继续执行。ADC 饱和/缺失、零点校准、非有限电流、母线电压、看门狗、编码器检查仍有效。故障后仍锁存，不自动重新开桥。

串口在自检前输出：

```
[DEBUG-current-bypass] startup=1 runtime=0 iq_limit_A=12
```

自检结束、FOC 初始化结束各输出一条 `[DEBUG-startup-current]`：`stage=selftest-done/init-done`，`bypass=1`，`peak_mA` 为启动期间累计采样换算的最大相峰，`over3A_samples` 为累计超过原 3 A 阈值的样本数量；两条是累计值而不是各阶段独立峰值。只在主线程输出，不在 ADC ISR 格式化文本。ADC 饱和时会先触发采样故障，统计值不代表超出 ADC 量程的电流。

最近实板观测：零点 2046/2046；首次全低桥开 raw=1496/2056、估算 7.38 A，关闭后 50～350 us 回零。MCU 引脚 upper=0/lower=7。尚未确认采样瞬态还是真实电流脉冲，本版不是根因修复，也未在实板确认能转动。

验证：先在保护版重放启动异常，`startup-debug` 断言自检成功失败；启用旁路后相同重放走完六声并保留运行相峰跳闸。11 个外围旁路检查、8 个核心基线加 4 个旁路检查通过。开关为 0 时原 18 个外围检查、21 个核心保护检查与 8 个基线通过。诊断脚本用命令行宏分别构建两种状态，不更改实际固件的项目开关。

命令：`run_board_safety.ps1 -StartupCurrentBypass 1`、`run.ps1 -StartupCurrentBypass 1`；恢复保护检查分别用参数 0 及 `run_safety_regression.ps1`。

构建日志 `keil-startup-current-bypass.log`：0 错误、4 个原有警告，产物 `Objects/Project.axf`。静态嵌套栈预算 2816/4096 字节。重放和模拟只验证代码行为，不证明物理电流安全。
