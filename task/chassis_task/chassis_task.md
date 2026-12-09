# chassis_task

底盘控制任务。使用 `can_device` 已注册并启动的 CAN1 舵向电机（GM6020 ID 1,2,3,4）与 CAN2 驱动电机（M3508 ID 1,2,3,4），初始化驱动速度环与舵向串级 PID 后以 2 ms 周期执行四轮组舵轮底盘控制。

## 任务流程

```c
void chassis_task(void* argument) {
  chassis_status = OK;               /* CAN 设备由 can_device 在调度器启动前完成 */
  chassis_speed_pid_init();          /* 初始化 4 台 M3508 驱动速度环与 4 台 GM6020 舵向串级 PID */

  while (1) {
    Chassis_Mode();                  /* 根据遥控器状态执行四轮组舵轮控制 */
    vTaskDelay(pdMS_TO_TICKS(2U));   /* 2ms 控制周期 */
  }
}
```
