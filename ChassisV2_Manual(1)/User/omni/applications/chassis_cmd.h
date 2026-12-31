#ifndef OMNI_APPLICATIONS_CHASSIS_CMD_H
#define OMNI_APPLICATIONS_CHASSIS_CMD_H

#include "omni/applications/chassis.h"

#include <stdbool.h>
#include <stdint.h>

/** 初始化ET07命令状态，默认生成失能命令。 */
void ChassisCmd_Init(uint32_t now_ms);

/** 收到新遥控帧后更新归一化、曲线、限幅和底盘模式。 */
void ChassisCmd_Update(uint32_t now_ms);

/** 获取ET07转换后的请求命令。 */
const ChassisCommand *ChassisCmd_Get(void);

/** 查询ET07当前是否在线、无丢帧且未进入failsafe。 */
bool ChassisCmd_RemoteOk(void);

/** 查询CH3和CH4是否位于安全解锁所需的中位范围。 */
bool ChassisCmd_SticksCentered(void);

#endif
