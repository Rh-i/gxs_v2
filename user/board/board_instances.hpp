/**
 * @file board_instances.hpp
 * @brief 板级实例清单：库用 X-macro 按这里的名字展开，**没有**运行时登记表
 *
 * @details
 *
 * 【为什么需要这个文件】
 *   BSP 层没有基类、没有虚函数、也没有“实例数组”，但下面这些地方必须知道
 *   “板子上到底有哪几个实例”：
 *
 *     | 宏                    | 谁展开它                                  | 用来做什么                        |
 *     | --------------------  | --------------------------------------- | -------------------------------- |
 *     | `ICBSP_CAN_INSTANCES` | `code/bsp/bsp_can.cpp`                  | FDCAN 的 HAL 回调按句柄找到实例     |
 *     |                       | `code/service/system/system.cpp`        | 判断有没有发送节点、要不要建 can_tx   |
 *     |                       | `code/tasks/can_rx_task.cpp`            | 每条总线轮询取帧并分发               |
 *     |                       | `code/tasks/can_tx_task.cpp`            | 每条总线下发聚合帧                  |
 *     |                       | `code/tasks/sys_task.cpp`               | 每条总线的 Bus-Off 恢复            |
 *     | `ICBSP_UART_INSTANCES`| `code/bsp/bsp_uart.cpp`                 | UART 的 HAL 回调按句柄找到实例      |
 *     |                       | `code/tasks/sys_task.cpp`               | 串口收发补救巡检                   |
 *     | `ICBSP_SPI_INSTANCES` | `code/bsp/bsp_spi.cpp`                  | SPI 的 HAL 回调按句柄找到实例       |
 *
 *   做法是编译期展开：`ICBSP_CAN_INSTANCES(X)` 展开成 `X(bsp_can1) X(bsp_can2)`，
 *   调用方把 `X` 定义成一段代码，于是“对每个实例做同一件事”，中断里也没有间接跳转。
 *
 *   **好处**：零运行时开销、不占 RAM；**代价**：本文件与 `board_cfg.hpp` 必须手工保持一致。
 *
 * 【只写名字，不写类型】
 *   类型由 `decltype` 从 `board_cfg.hpp` 推出来，所以改 `BspCanT` 的模板参数不用动这里。
 *
 * 【忘了同步会怎样】
 *   实例没写进清单、或清单里两个实例绑同一句柄时，该实例的 init() 返回 BAD_ARG，
 *   board_init() 里的 ICBSP_CHECK 停在那一行（fault_record 记下行号）。加实例时三处一起改。
 *
 * 【加实例的三步（以 CAN2 为例）】
 *   1. `board_cfg.hpp`：`inline BspCanT<16, 16> bsp_can2({.hfdcan = &hfdcan2, .name = "CAN2"});`
 *   2. 本文件：`ICBSP_CAN_INSTANCES(X)` 里加一行 `X(bsp_can2)`（续行用反斜杠，**最后一项后面不加逗号**）
 *   3. `board_cfg.cpp`：`ICBSP_CHECK(bsp_can2.init() == Status::OK);`
 */

#ifndef __BOARD_INSTANCES_HPP__
#define __BOARD_INSTANCES_HPP__

#include "board_cfg.hpp" // IWYU pragma: keep

/**
 * @brief CAN 实例列表
 *
 * 每个名字必须已在 `board_cfg.hpp` 里定义。
 *
 * 两路 CAN 的写法：
 *     #define ICBSP_CAN_INSTANCES(X) \
 *       X(bsp_can1)                \
 *       X(bsp_can2)
 *
 * 注意：**这里列了几个，就要求每个都已 init()**——sys_task 的 Bus-Off 恢复和
 * can_rx_task 的分发都会直接访问它们。
 *
 * UART 清单：① HAL 的 UART 回调按句柄找到对应实例；② sys_task 每 10 ms 巡检它们的收发健康度。
 * SPI 清单：没有实例时宏体写成空注释，展开后什么都不产生。
 * EXTI 清单：`HAL_GPIO_EXTI_Callback` 按引脚找到对应实例；不在清单里的引脚转到
 * 弱函数 `icbsp_unhandled_exti()`。本工程的按键走轮询，清单留空。
 * 四个清单在下面的生成区里（tools/integrate.py 按接入选择生成；手写工程直接改）。
 */
// <ICBSP-GEN instances>
// 由 tools/integrate.py 按 .ioc 与接入选择生成：要改就改选择后重新运行；手改本区会被检测到、拒绝覆盖
#define ICBSP_CAN_INSTANCES(X) /* 无 */

#define ICBSP_UART_INSTANCES(X) \
  X(bsp_uart1)                  \
  X(bsp_uart5)                  \
  X(bsp_uart8)                  \
  X(bsp_uart10)

#define ICBSP_SPI_INSTANCES(X) /* 无 */

#define ICBSP_EXTI_INSTANCES(X) /* 无 */
// </ICBSP-GEN instances d66d7a3a>

#endif // __BOARD_INSTANCES_HPP__
