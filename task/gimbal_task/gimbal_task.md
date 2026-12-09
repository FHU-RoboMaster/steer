# gimbal_task

云台控制任务。使用 `can_device` 已注册并启动的 CAN1 YAW 电机（GM6020 ID 5）与 CAN3 PITCH 电机（GM6020 ID 2），初始化双环 PID 后以 2 ms 周期执行云台控制。

## 任务流程

```c
void gimbal_task(void* argument) {
  gimbal_status = OK;
  gimbal_speed_pid_init();           /* 初始化云台电机 PID */

  while (1) {
    Gimbal_Mode();                   /* 2ms 周期调用，协同推进 CAN1 0x2FF 与 CAN3 0x1FF 发送 */
    vTaskDelay(pdMS_TO_TICKS(2U));
  }
}
```
