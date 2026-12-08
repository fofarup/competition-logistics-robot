#include "test_arm.h"
#include "FreeRTOS.h"
#include "task.h"

// 在MX_FREERTOS_Init()函数中添加以下调用：
void MX_FREERTOS_Init(void) {
  // ...其他任务初始化代码...

  /* 添加机械臂测试任务初始化 */
  test_arm_init();

  // 注意：如果使用CubeMX生成的代码，确保在以下位置之前调用：
  // /* Start scheduler */
  // osKernelStart();
}

/* 或者单独创建任务调用 */
void StartArmTestTask(void const * argument)
{
  // 等待系统稳定
  vTaskDelay(pdMS_TO_TICKS(1000));
  
  // 执行机械臂运动
  implement_xyz(90.0f, 90.0f, 90.0f);
  vTaskDelay(pdMS_TO_TICKS(2000));
  
  implement_xyz(20.0f, 70.0f, -52.0f);
  vTaskDelay(pdMS_TO_TICKS(2000));
  
  // 任务完成后自我删除
  vTaskDelete(NULL);
}

// 在MX_FREERTOS_Init中创建任务：
void MX_FREERTOS_Init(void) {
  // ...其他代码...
  
  osThreadDef(armTestTask, StartArmTestTask, osPriorityNormal, 0, 128);
  osThreadCreate(osThread(armTestTask), NULL);
}