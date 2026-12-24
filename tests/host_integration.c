// Production UART parser, motion task, arm loop, wheel kinematics and ZDT CAN encoding.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "bsp_usart.h"
#include "serial_cmd.h"
#include "motion.h"
#include "chassis.h"
#include "arm_control.h"
#include "dm_motor.h"
#include "pwm_servo.h"
#include "step_motor.h"
#include "mpu6500.h"

int huart6,huart7,hcan2,htim2;
static uint32_t tick;
uint32_t HAL_GetTick(void) {return tick;}
static attitude_t imu;
static int fresh=1;
attitude_t *INS_Init(void) {return &imu;}
int INS_AttitudeIsFresh(uint32_t t) {return fresh;}
const float *INS_GetMotionAccelBody(void) {return imu.Accel;}
static USARTInstance uart;
static void (*rx)(void);
static char out[8192];
USARTInstance *USARTRegister(USART_Init_Config_s *c){
    assert(c->usart_handle==&huart7);
    rx=c->module_callback;
    return &uart;
}
void USARTSend(USARTInstance *u,uint8_t *d,int n,int type){
    assert(strlen(out)+n<sizeof out);
    strncat(out,(char*)d,n);
}
void USARTRestartReceive(USARTInstance *u) {}
bool TJCScreenInit(int *u) {return u==&huart6;}
bool TJCScreenSetText(const char *p,const uint8_t *s,uint16_t n){return n==15;}
static PWMServoInstance servo;
PWMServoInstance *PWMServoInit(const PWMServoInitConfig_s *s){return &servo;}
bool PWMServoSetAngle(PWMServoInstance *s,float a){s->commanded_angle_deg=a;return true;}
static DMMotorInstance dm;
DMMotorInstance *DMMotorInit(const DMMotorInitConfig_s *c){return &dm;}
bool DMMotorEnable(DMMotorInstance *m){m->measure.state=1;return true;}
bool DMMotorIsOnline(const DMMotorInstance *m,uint32_t t){return true;}
bool DMMotorSetMIT(DMMotorInstance *m,float p,float v,float kp,float kd,float t){
    m->measure.position+=v*.005f;
    return true;
}
bool DMMotorSetVelocity(DMMotorInstance *m,float v,float kd){assert(v==0);return true;}
static CANInstance ports[7];
static void (*decode[7])(CANInstance*);
static int rpm[7],pulse_frames,fail_at;
static double pos[7];
CANInstance *CANRegister(CAN_Init_Config_s *c){
    unsigned i=c->tx_id>>8;
    assert(i>0 && i<=6);
    ports[i].id=c->id;
    decode[i]=c->can_module_callback;
    return &ports[i];
}
int CANTransmit(CANInstance *p,int timeout){
    int i=p-ports;
    const uint8_t *b=p->tx_buff;
    if (b[0]==0xF6){
        assert(!b[5]);
        if(fail_at==i) return 0;
        rpm[i]=(b[1]?-1:1)*(b[2]*256+b[3]);
    }
    if (b[0]==0xFE) {assert(!b[2]);rpm[i]=0;}
    if (b[0]==0xFD && i==6){
        if (!(p->txconf.ExtId&1)) {
            assert(b[1]==1 && b[3]==30 && b[5]==0 && b[6]==0 && b[7]==0x3e);
        } else assert(b[1]==0x80 && b[2]==0 && b[3]==0);
        pulse_frames++;
    }
    return 1;
}

static void cmd(const char *s,const char *expect){
    out[0]=0;
    uart.recv_data_len=(uint16_t)snprintf((char*)uart.recv_buff,sizeof uart.recv_buff,"%s\r\n",s);
    rx();
    HostTask();
    if (!strstr(out,expect)) fprintf(stderr,"command %s -> %s expected %s\n",s,out,expect);
    assert(strstr(out,expect));
}
static void cycle(bool move,bool feed){
    tick+=5;
    for (unsigned i=1;i<=6;i++){
        if(move) pos[i]+=rpm[i]*65536.0/12000.;
        if(!feed) continue;
        uint32_t mag=(uint32_t)fabs(pos[i]);
        uint8_t data[]={0x36,pos[i]<0,mag>>24,mag>>16,mag>>8,mag,0x6b};
        memcpy(ports[i].rx_buff,data,sizeof data);
        ports[i].rx_len=7;
        decode[i](&ports[i]);
    }
    MotionTask();
    ChassisTask();
    ArmControlTask();
}
static void distance(const char *line,float x,float y){
    cmd(line,"move accepted:");
    for(int i=0;i<1800 && MotionBusy();i++){
        if(i%32==0) cmd("status","state=");
        cycle(true,true);
    }
    assert(motion_state==MOTION_DONE && fabsf(motion_measured_x_cm-x)<=.31f &&
           fabsf(motion_measured_y_cm-y)<=.31f);
    for(int i=1;i<=4;i++) assert(!rpm[i]);
}

int main(void){
    ChassisInit();MotionInit();ArmControlInit();HostInit();
    for(int i=0;i<360;i++)cycle(false,true);
    cmd("arm status","yaw zero=1");
    printf("%s",out);
    cmd("status","state=");
    printf("%s",out);
    cmd("help","arm rotate ");assert(strstr(out,"arm watch") && strstr(out,"arm run "));
    printf("%s",out);
    cmd("display 156+123+516+231","display sent");
    cmd("display 156+123+456+231","ERR:");
    cmd("arm status","yaw zero=1");
    cmd("arm grip close","close commanded");assert(servo.commanded_angle_deg==80);
    cmd("arm grip open","open commanded");assert(servo.commanded_angle_deg==125);
    cmd("arm run x 16000","arm run accepted");
    cmd("move 1 0","ERR:");
    for(int i=1;i<=2040;i++){
        if(i%16==0) cmd("arm watch","yaw zero=");
        pos[6]=-327680.*(i>2000 ? 2000:i)/2000.;
        cycle(false,true);
    }
    cmd("arm status","jog=-:reached");assert(pulse_frames==2);
    cmd("arm run z -16000","arm run accepted");
    for(int i=1;i<=710;i++){
        if(i%16==0) cmd("arm watch","yaw zero=");
        pos[5]=327680.*(i>667 ? 667:i)/667.;
        cycle(false,true);
    }
    cmd("arm status","jog=-:reached");
    cmd("arm rotate -30","arm rotate accepted");
    for(int i=0;i<1220;i++){
        if(i%20==0)cmd("arm watch","yaw zero=");
        cycle(false,true);
    }
    cmd("arm status","settled=1");
    cmd("arm rotate 5","arm rotate accepted");
    for(int i=0;i<130;i++)cycle(false,true);
    cmd("arm status","active=0");
    cmd("5","ERR:");cmd("move 20","ERR:");cmd("move 20 1x","ERR:");
    cmd("move 20-1","ERR:");cmd("move 0 0","ERR:");cmd("turn 91","ERR:");
    cmd("speed 30","speed set to 30.00");
    distance("move 100 0",100,0);
    distance("move 10 0",10,0);distance("move -10 0",-10,0);
    distance("move 0 10",0,10);distance("move 0 -10",0,-10);
    cmd("turn 20","turn accepted");
    for(int i=0;i<130;i++){
        if(i%20==0)cmd("status","yaw=");
        if(i<80)imu.YawTotalAngle-=.25f;
        cycle(false,true);
    }
    assert(motion_state==MOTION_DONE);
    cmd("move 100 0","move accepted:");
    cmd("arm x 5","ERR:");
    cmd("move 1 0","ERR:");
    for(int i=0;i<190;i++)cycle(false,true);
    assert(!MotionBusy() && motion_state==MOTION_FEEDBACK_LOST);
    cmd("stop","stop accepted");cmd("move 10 0","move accepted:");
    for(int i=0;i<58;i++)cycle(false,false);
    assert(!MotionBusy());
    cmd("stop","stop accepted");cycle(false,true);cycle(false,true);
    cmd("move 10 0","move accepted:");
    for(int i=0;i<660;i++){
        if(i%25==0)cmd("status","state=");
        cycle(false,true);
    }
    assert(!MotionBusy() && motion_state==MOTION_FEEDBACK_LOST);
    cmd("stop","stop accepted");
    cmd("move 10 0","move accepted:");fail_at=2;
    for(int i=0;i<30;i++)cycle(true,true);
    assert(!MotionBusy() && motion_state==MOTION_FEEDBACK_LOST);
    fail_at=0;
    cmd("diag","errors=1");
    fresh=0;cmd("move 10 0","ERR:");
    puts("PASS UART -> control -> CAN, watchdogs, feedback faults, IMU, yaw, gripper, 5 turns, four directions");
}
