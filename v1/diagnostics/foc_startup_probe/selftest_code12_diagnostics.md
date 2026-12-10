# 自检 code=12 诊断（2026-10-06）

用户烧录 startup-current-bypass-1 后在第一声之前报 code=12，旁路标识正确。code=12 是母线采样无效，独立于已经旁路的启动电流检查。尚无母线原始 ADC 值、查询状态或失败进度，不能判断实板根因。

实际自检代码的三个模拟输入均会在第一声之前产生同一码：有效查询但 raw=0，于 203 ms 停止；查询持续 BUSY，于 213 ms（连续等 11 ms）停止；查询返回 ERROR，于 203 ms 停止。模拟时间从自检开始计算，不包括 main 的 200 ms 延时。输入由外围模拟提供，只验证故障分支，不证明实板发生了哪一种。

本次保留启动电流旁路和所有电压阈值，补充只在故障关断后打印的 `[DEBUG-selftest-vbus]`：

- `reason=vbus-rail/vbus-timeout/vbus-error/vbus-low/vbus-high/current-stale`。
- `group/beep/cycle/half`：group=0 是尚未进入第一组；group=1/beep=1/half=2 是第一声低桥准备；half=0/1 是音调阶段。
- `status`：0 OK、1 ERROR、2 BUSY、3 NOT_READY。
- `wait_ms` 是连续未取得有效 VBUS 的等待计数；raw/mv 在超时时是上一条读数，不是一个新样本。`last_good_raw/last_good_mv` 为最后经过量程及电压范围检查的值，0 表示此前未有有效值。
- `busy/stat/ctl0/ctl1` 是关断后立即保存的常规 ADC 软件/寄存器状态；只读取状态及控制寄存器，不读 RDATA、不清标志、不启动额外转换。

无关故障如果已在 ADC ISR 锁存，等待流程直接返回，不再用后续电压结果标记另一个原因。对齐/运行逻辑及 ADC 转换配置未修改。自检失败也输出 `[DEBUG-startup-current] stage=selftest-failed`，其中峰值只是采样换算结果。

固件标识 `startup-vbus-diag-1`。旁路状态和保护状态均加入三个母线分支检查，验证首故障锁存、立即关断、故障类别/等待计数/最后有效读数正确。构建与日志为 `keil-startup-vbus-diag.log`、`host-board-vbus-diag.log`。当前产物 `Objects/Project.axf`。等待实板新日志确认具体分支，不声称 code=12 已修复。
