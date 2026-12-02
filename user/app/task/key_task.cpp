/**
 * @file key_task.cpp
 * @brief 按键任务：20 ms 轮询 key1 / key2，处理短按/长按并切换出生点、安全区
 * @date 2026-11-21
 *
 * @note 消抖与长按阈值在 board_cfg.cpp 的按键配置里，单位是毫秒：
 *       本工程配的是 100 ms 消抖、500 ms 长按。改轮询周期时两者一起看。
 *
 * @note 本任务是 key1 / key2 唯一的轮询者（DeviceKeyT 非线程安全）。
 *       板载 LED 由 app_default_task 每 500 ms 翻转，本任务不碰它。
 */

#include "app_task.hpp"

#include "board_cfg.hpp"             // key1 / key2 / DeviceKeyT::Event
#include "module_cfg.hpp"            // 出生点 / 安全区 / field_page::notify_sent
#include "service/system/system.hpp" // sys_state

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"

#include <stdint.h>


/** @brief 轮询周期 (ms)：库建议 10~20 ms，20 ms 下对应 100 ms 消抖、500 ms 长按 */
constexpr uint32_t KEY_TASK_PERIOD_MS = 20U;


/* ==================== 调试观察量（GDB：print key1_events / key2_events） ==================== */

static volatile uint32_t key1_events = 0U; ///< key1 产生的事件总数
static volatile uint32_t key2_events = 0U; ///< key2 产生的事件总数

/* ==================== */

/* ==================== 任务 ==================== */

extern "C" void key_task(void *argument)
{
  (void)argument;
  sys_state.wait_running(); // 初始化失败时任务自行退出，不跑在半初始化的系统上

  TickType_t wake_time = xTaskGetTickCount();

  for (;;)
  {
    const DeviceKeyT<BspGpio>::Event e1 = key1.update(); // 本任务是这两个按键唯一的轮询者
    const DeviceKeyT<BspGpio>::Event e2 = key2.update();

    if (e1 != DeviceKeyT<BspGpio>::Event::NONE)
    {
      key1_events = key1_events + 1U; // volatile 上不用 ++（C++20 起弃用）

      // KEY1 短按：出生点 1 → 2 → 3 → 4 → 1（只改本地值，不发）
      if (e1 == DeviceKeyT<BspGpio>::Event::SHORT)
      {
        host.next_spawn();
      }

      // KEY1 长按：把当前出生点/安全区推送给上位机
      if (e1 == DeviceKeyT<BspGpio>::Event::LONG)
      {
        host.send_field_now();
        field_page.notify_sent();
      }
    }

    if (e2 != DeviceKeyT<BspGpio>::Event::NONE)
    {
      key2_events = key2_events + 1U;

      // KEY2 短按：安全区 1 ↔ 2（只改本地值，不发）
      if (e2 == DeviceKeyT<BspGpio>::Event::SHORT)
      {
        host.toggle_zone();
      }

      // KEY2 长按：推送给上位机
      if (e2 == DeviceKeyT<BspGpio>::Event::LONG)
      {
        host.send_field_now();
        field_page.notify_sent();
      }
    }
    vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(KEY_TASK_PERIOD_MS));
  }
}

/* ==================== */
