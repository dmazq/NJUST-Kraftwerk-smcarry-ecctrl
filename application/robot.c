#include "bsp_init.h"
#include "main.h"
#include "robot.h"
#include "chassis.h"
#include "motion.h"
#include "serial_cmd.h"
#include "arm/arm_control.h"

void RobotInit(void)
{
    __disable_irq();
    BSPInit();
    ChassisInit();
    MotionInit();
    ArmControlInit();
    HostInit();
    __enable_irq();
}

void RobotTask(void)
{
    HostTask();
    MotionTask();
    ChassisTask();
    ArmControlTask();
}
