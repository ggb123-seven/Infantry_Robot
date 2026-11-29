/*
 * 虚拟串口控制台任务接口
 *
 * 提供任务入口，命令表与命令实现在实现文件中维护
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 运行虚拟串口控制台任务
 *
 * @param argument 任务参数，本任务不使用
 * @return 无返回值
 */
void Task_cli(void *argument);

#ifdef __cplusplus
}
#endif
