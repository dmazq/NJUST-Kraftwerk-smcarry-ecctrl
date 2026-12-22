"""Compile the production jog/parser functions with mock CAN, clock and PWM. No board required."""
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

root = Path(__file__).resolve().parents[1]
arm = (root/'application/arm/arm_control.c').read_text(encoding='utf8')
term = (root/'application/test/chassis_distance_test.c').read_text(encoding='utf8')
code = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "arm_control.h"
#define ZDT_EMM_POSITION_UNITS_PER_REV 65536U
#define ZDT_X42_COMMAND_PULSES_PER_REV 3200U
typedef struct {
    struct { uint32_t position_rx_count; int32_t position_pulses; } measure;
    bool reverse;
    int default_acceleration;
} ZDTMotorInstance;
static struct { bool remote_online; float yaw_velocity; } arm_cmd;
static int last_gripper_closed, gripper_servo, stops, commands, angle;
static bool ready = true, yaw_reached, tx_ok = true;
static uint32_t now, yaw_move_started_ms;
static bool relative_yaw, jog_reference_valid, yaw_settling;
static const float yaw_zero_rad=-2.4416f;
static float jog_reference_deg;
#define ARM_YAW_DEG_PER_RAD 57.2957795f
#define ARM_YAW_JOG_MAX_DEG 3.0f
#define ARM_YAW_TRAVEL_DEG 180.0f
#define ARM_YAW_P_MAX 12.5f
static bool YawReady(void){ return ready; }
static uint32_t HAL_GetTick(void){ return now; }
static void ZDTMotorRequestPosition(ZDTMotorInstance *m){ assert(m); }
static bool ZDTMotorStop(ZDTMotorInstance *m, bool sync){ assert(m && !sync); stops++;return tx_ok; }
static bool ZDTMotorSetPosition(ZDTMotorInstance *m, int pulses, int rpm, int accel, bool abs, bool sync){
    assert(m && pulses && rpm <= 90 && !abs && !sync);commands++;return tx_ok;
}
static bool PWMServoSetAngle(int servo, float deg){angle=(int)deg;return true;}
void ArmYawStop(void){arm_yaw_angle_active=0;}
volatile unsigned arm_yaw_angle_active,arm_yaw_zero_valid;
volatile float arm_yaw_angle_deg,arm_yaw_target_deg;
#define ARM_GRIPPER_OPEN_ANGLE_DEG 125
#define ARM_GRIPPER_CLOSED_ANGLE_DEG 80
'''
code += arm[arm.index('// UART commands'):arm.index('void ArmYawStop(void)')]
code += arm[arm.index('const char *ArmYawJog'):arm.index('static float LimitYawVelocity')]
code += term[term.index('static const char *ParseArmJog'):term.index('static void HandleRTTCommand')]
code += r'''
static void feedback(int x,int z,uint32_t time){
    now=time;
    axes[0].motor->measure.position_pulses=x;
    axes[1].motor->measure.position_pulses=z;
    axes[0].motor->measure.position_rx_count++;
    axes[1].motor->measure.position_rx_count++;
    PollAxes(now);
}
#define ERROR(s) assert(strncmp((s),"ERR:",4)==0)
int main(void){
    ZDTMotorInstance x={.reverse=true},z={.reverse=true};
    axes[0].motor=&x; axes[1].motor=&z;
    ERROR(ArmJog('x',10));
    feedback(0,0,50);
    ERROR(ParseArmJog("arm x 0")); ERROR(ParseArmJog("arm z -801"));
    ERROR(ParseArmJog("arm x 321")); ERROR(ParseArmJog("arm x 30x"));
    ERROR(ParseArmJog("arm z 1.0")); ERROR(ParseArmJog("arm x -"));
    ERROR(ParseArmJog("arm x 9999999999999999999999"));
    assert(!commands);
    ParseArmJog("arm x -50");assert(commands==1 && moving==&axes[0]);
    ERROR(ArmJog('z',20)); ERROR(ArmGrip(true));
    feedback(1024,0,100);feedback(1024,0,201);
    assert(!ArmJogBusy() && !strcmp(jog_state,"reached"));
    ArmGrip(true);assert(angle==80 && serial_closed);
    ArmGrip(false);assert(angle==125 && !serial_closed);
    ParseArmJog("arm z +100");feedback(1024,1000,230);
    assert(!ArmJogBusy() && stops==1 && !strcmp(jog_state,"travel_fault"));
    ArmJog('x',10);now=420;PollAxes(now);
    assert(!moving && stops==2);
    feedback(1024,1000,500); ArmJog('x',20);tx_ok=false;ArmStopAll();
    assert(moving && stop_pending);tx_ok=true;PollAxes(now);assert(!moving);
    ArmJog('z',20);feedback(1024,1000,1801);assert(!moving);
    ArmJog('z',10);ArmStopAll();assert(!moving);
    ERROR(ArmYawJog(1));
    arm_yaw_zero_valid=1; jog_reference_valid=true; jog_reference_deg=arm_yaw_angle_deg=176.6f;
    ERROR(ArmYawJog(0));ERROR(ArmYawJog(3.01f));ERROR(ArmYawJog(-4));
    ArmYawJog(-1);assert(ArmJogBusy() && arm_yaw_target_deg==175.6f);
    ERROR(ArmYawJog(-1)); ArmStopAll();
    arm_yaw_angle_deg=356.5f;ERROR(ArmYawJog(1));
    arm_yaw_angle_deg=-3.3f;ERROR(ArmYawJog(-1));
    ready=false;ERROR(ArmGrip(true));ERROR(ArmJog('x',10));
    puts("arm jog simulated tests passed");
}
'''
with TemporaryDirectory() as temp:
    path=Path(temp)/'jog.c'
    path.write_text(code,encoding='utf8')
    exe=path.with_suffix('.exe')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','-I',str(root/'application/arm'),str(path),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
