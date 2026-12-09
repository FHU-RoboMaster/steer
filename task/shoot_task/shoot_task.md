# shoot_task

发射控制任务。使用 `can_device` 已注册并启动的 CAN3 摩擦轮电机（M3508 ID 7,8）与 CAN2 拨弹电机（M2006 ID 6），初始化发射 PID 后以 2 ms 周期执行发射机构控制。

## 任务流程

```c
void shoot_task(void* argument) {
  shoot_status = OK;
  shoot_speed_pid_init();            /* 初始化摩擦轮速度环与拨弹双环 PID */

  while (1) {
    Shoot_Mode();                    /* 2ms 周期执行发射控制 */
    vTaskDelay(pdMS_TO_TICKS(2U));
  }
}
```
