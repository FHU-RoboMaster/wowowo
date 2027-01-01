# 星归步兵从板固件说明（`BOARD_IS_SLAVE=1`）

本目录为 STM32H723 双板步兵的**从板工程**，与主板工程 [xing-guibu-zhuban](../xing-guibu-zhuban) 按硬件分工独立裁剪，共享底层库（`component/`、`tool/`、`arithmetic/`、`bsp/{dwt,bsp_uart,bsp_fdcan,bsp_gpio,log}`、`modules/motor/`、`app/board_comm/`、`app/pid_device/`）需保持双板同步。

## 从板硬件与职责

| 外设 / 总线 | 连接对象 | 模块与任务 |
| --- | --- | --- |
| `FDCAN2` | 底盘四路 M3508（FL/FR/RL/RR = ID 1/2/4/3）、拨盘 DM4310（ID 5 / MST 0x15，POS_VEL） | `app/can_device`、`app/chassis`、`calculate/dr16_calculate/*` |
| `FDCAN3` | CAN FD 双板通信（`0x300` 接收主板命令，`0x301` 回传状态） | `app/board_comm`、`task/board_comm_task`（1 ms） |
| `USART10` | 裁判系统协议接收（含帧头 CRC8 预验、变长 `0x0301`、1 字节 `0x0206`、12 字节 `0x0304` 与线程安全弹速读取） | `modules/game`、`task/game_task` |

### FreeRTOS 任务清单（`Core/Src/freertos.c`）

- `game`（Normal）、`chassis`（Normal，2 ms）、`shoot`（Normal，2 ms）、`board_comm`（Normal，1 ms）。
- 堆 `ucHeap[65536]` 位于 `.axi_ram`，Timer Task 栈 `512` words（2 KB）；已实现 `vApplicationStackOverflowHook`、`vApplicationMallocFailedHook` 及任务创建失败停机保护。

> 本工程已移除云台控制层：`gimbal_task`、`gimbal_control_dr16` / `gimbal_control_vt13`、YAW 电机注册，以及依赖 YAW 的底盘跟随与折叠联锁均已删除。

## 控制与保护机制

1. **底盘控制**（`calculate/dr16_calculate/chassis_control_dr16`）：
   - 四轮 M3508 麦轮逆解 + 对称基础 PID 参数（`Kp=10, Ki=0.5, Kd=0`）；
   - 小陀螺：四轮逻辑轮速平均值闭环，`command.wz` 作前馈/目标；
   - 不再提供云台跟随与折叠回正。
2. **拨盘发射**（`calculate/dr16_calculate/shoot_control_dr16`）：
   - 直接采用 `dm_motor_ctrl` 展开后的连续多圈位置 `fb_dial.total_pos` 作为控制与下发基准（DM4310 `POS_VEL` 接收 32-bit 连续绝对位置），消除跨 `±PMAX` 边界时因反馈回绕导致目标位置倒退 `2*PMAX` 的风险（拨盘 12 孔，每发 30°）；
   - 含单发确认、连发 20 ms 节拍、堵转/超时检测与最多 3 次 30° 反拨保护。
3. **CAN3 双板状态帧（`0x301`，1 ms）**：
   - 字段：拨盘在线标志、`bullet_speed`（通过 `Game_IsOnline()` + `Game_GetBulletSpeed()` 安全读取，裁判系统断连超 2 s 自动清零）。

## 临时台架测试旁路

`component/comp_test.h`（与主板工程同步的同一份头文件）中与从板相关的宏默认均为 `0`：

- `COMP_TEST_BYPASS_SLAVE_DIAL_FRICTION`：拨盘不再要求主板 `FRICTION_READY` 标志，仍需 armed、CAN3 链路与拨盘在线（台架无弹时使用）。

配合主板的 `COMP_TEST_BYPASS_MAIN_FRICTION_READY` 使用，组合方式见主板 `README.md`。正式上场前必须全部改回 `0`，重新编译并烧录两块板。

## 装车前必检标定项

- **极性/转向（装车前暂保留原值）**：
  - `app/can_device/can_device.c`：底盘 ID 顺序 `[FL,FR,RL,RR] = {1,2,4,3}` 及 `reversed`（当前均为 `false`，须与 `chassis_dynamics_inverse` 配套）、拨盘的 `reversed`。
- **零点与驱动器参数**：
  - 确保拨盘 DM-J4310P-2EC 驱动器内部 `PMAX` 寄存器与固件 `DM4310_MIT_PMAX (π)` 一致（用上位机读 `0x15` 确认，当前为 π；输出轴为单圈 ±π），以保证连续多圈展开和位置反馈精确。
- **正式上场**：在 `Core/Src/main.c` 开启独立看门狗（`IWDG`）并由核心控制任务喂狗；并确认 `component/comp_test.h` 中从板台架旁路宏全部为 `0`。

## 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

`Release` 构建将 `Debug` 替换为 `Release`。

## 代码导航（函数名跳转到定义）

已在 `.vscode/settings.json` 配置 STM32Cube clangd 直接启动本机 clangd，索引来自 `build/Debug/compile_commands.json`（由 `.clangd` 指定，CMake 配置时自动生成）。

- `F12` / `Ctrl+点击`：跳到函数、变量、类型、宏的定义；`Alt+F12` 预览；`Shift+F12` 查引用；`Ctrl+T` 搜工程符号；`Alt+O` 头源切换。
- 新增/删除源文件或修改 CMake 后，重新执行 `cmake --preset Debug` 刷新编译数据库，再执行 `STM32Cube clangd: Restart`。
- 切到 `Release` 预设时，把 `.clangd` 的 `build/Debug` 改为 `build/Release`。
- 完整说明（含换电脑、切换 C/C++ 扩展）见 [上级目录 README](../README.md)。
