typedef struct { float Roll,Pitch,Yaw,YawTotalAngle,Gyro[3],Accel[3]; } attitude_t;
attitude_t *INS_Init(void);
int INS_AttitudeIsFresh(uint32_t);
const float *INS_GetMotionAccelBody(void);
