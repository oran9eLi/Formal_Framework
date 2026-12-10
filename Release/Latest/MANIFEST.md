# CNS实训箱当前固件 · W2

**烧录文件：[CNS实训箱.hex](CNS实训箱.hex)**

烧录后进入【电机】→【ESC Cal >】，左上角显示 `ESC Cal W2` 就是本版。触摸轨道宽 746 px，在屏幕上接近左右边；`Select` 百分比在端点信息行右侧。先断开动力电池并保持锁定，可在 Ready 状态仅试拖动。

| 项目 | 记录 |
|---|---|
| 日期 / 性质 | 2026-12-10，本地软件候选，待实屏验证 |
| 变更 | 滑条加宽至 746 px，数字上移，增加 W2 屏幕标记，动态更新高 15 行 |
| 源码身份 | `main` 基线 `0a913852ea250079cea60bf10534242a3a216f0c`，本版 `Display/Src/display_lvgl.c` Git blob `653cc8883009627e7a3acdca7dca7902d3fe29da` |
| 构建 | MDK-ARM / ARMCC5，2026-12-10 20:53 UTC+8，全量重建 0 错误、0 警告 |
| 主机专项 | 6/6 通过，核对 W2、746 px 布局、15 行刷新和手动校准动作 |
| 主 SRAM 余量 | 13136 B |
| HEX 记录地址 | `0x08000000` 至 `0x080836BC`，末端地址不含 |
| HEX SHA-256 | `09e0143ae840acecdf9e20c2a2c5fb19dba7b63253b52596a4844e59ec920fb3` |

同一次构建的 [AXF](CNS实训箱.axf)、[MAP](CNS实训箱.map) 和 [build.log](build.log) 与 HEX 放在此目录。Latest 的文件为本地构建产物。开发修改与验证见 [W2 开发记录](../../Development_Guide/Change_History/2026-12-10_W2滑条满宽与固件归档.md)。之前版本从 [Archive 固件清单](../Archive/2026-12-10_CNS固件归档清单.md) 查找。
