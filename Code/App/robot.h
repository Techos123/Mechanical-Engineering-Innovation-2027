#ifndef ROBOT_H
#define ROBOT_H

#ifdef __cplusplus
extern "C"
{
#endif

  /**
   * @brief 机器人初始化,请在开启rtos之前调用.这也是唯一需要放入main函数的函数
   *
   */

  void Robot_Init(void);
  void OSTaskInit();
  void StartBootTASK(void *argument);
  void StartARMTASK(void *argument);
  void StartChassis_ResolutionTASK(void *argument);
  void StartChassis_ControlTASK(void *argument);
  void StartSYNEXTASK(void *argument);

#ifdef __cplusplus
}
#endif

#endif // ROBOT_H
