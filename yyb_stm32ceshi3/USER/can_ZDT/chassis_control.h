#ifndef CHASSIS_CONTROL
#define CHASSIS_CONTROL

#include <stdint.h>


typedef enum
{
    CHASSIS_IDLE,       /* 尚未运行 */
    CHASSIS_RUNNING,    /* 正在运行 */
    CHASSIS_DONE,       /* 正常完成 */
    CHASSIS_FAULT       /* 运行失败 */
} ChassisStatus;

  uint8_t Chassis_IsBusy(void);
uint8_t chassis_path(int path,int way);
void path_speed(int n,uint32_t elapsed) ;

#endif
