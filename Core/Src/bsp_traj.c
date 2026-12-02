#include "bsp_traj.h"
#include "bsp_pwm.h"
#include <math.h>
float LIMIT_MIN[4] = {0.0f, 50.0f, 50.0f, 50.0f};//软限位
float LIMIT_MAX[4] = {180.0f, 110.0f, 110.0f, 70.0f};
uint8_t limit_flag=0;//0正常，1触发限位
#define MAX_SPEED 90.0f
#define ACCEL 180.0f
#define DT 0.001f//控制周期
float target_angle[4]={90.0f,90.0f,90.0f,90.0f};
float current_angle[4]={90.0f,90.0f,90.0f,90.0f};
static float speed[4]={0};
static float axis_accel[4]={0};
static float axis_max_speed[4]={0};
static int state[4]={3};//0加速，1匀速，2减速，3停止
//轨迹初始化
void Traj_Init(void){
    for (int i=0; i<4; i++) {
        speed[i]=0;
        axis_accel[i]=ACCEL;//动态加速度
        axis_max_speed[i]=MAX_SPEED;
        state[i]=3;
        Set_Servo_Angle(i+1, current_angle[i]);
    }
}
//单轴目标设定（保留此接口·，方便上层调用）
void Set_Target_Angle(uint8_t axis_id,float angle){
    if(axis_id >=1 && axis_id <= 4){
        Set_All_Targets(
            (axis_id==1)?angle:target_angle[0],
            (axis_id==2)?angle:target_angle[1],
            (axis_id==3)?angle:target_angle[2],
            (axis_id==4)?angle:target_angle[3]
        );
    }
}
//多轴联动与时间归一化
void Set_All_Targets(float t1,float t2,float t3,float t4){
    float targets[4]={t1,t2,t3,t4};
    float max_time=0;
    //第一遍循环：限位，基准耗时
    for(int i=0;i<4;i++){
        if (targets[i]<LIMIT_MIN[i]){
            targets[i]=LIMIT_MIN[i];
            limit_flag=1;
        }else if (targets[i]>LIMIT_MAX[i]){
            targets[i]=LIMIT_MAX[i];
            limit_flag=1;
        }
        target_angle[i]=targets[i];
        //耗时最长的轴做基准
        float dist=fabsf(target_angle[i]-current_angle[i]);
        float time_needed=dist/MAX_SPEED;
        if(time_needed>max_time)max_time=time_needed;
    }
    //第二遍循环：按最长耗时进行速度缩放，确保同时到达
for(int i=0;i<4;i++){
    float dist=fabsf(target_angle[i]-current_angle[i]);
    if(dist>0.1f&&max_time>0.01f){//死区；防止除0
        axis_max_speed[i]=dist/max_time;
        axis_accel[i]=axis_max_speed[i]*(ACCEL/MAX_SPEED);
    }else{
        axis_max_speed[i]=MAX_SPEED;
        axis_accel[i]=ACCEL;
    }
    speed[i]=0;
    state[i]=0;//新起点，加速
}
}
//梯形插补
void Traj_Update(void){
    for (int i=0; i<4; i++) {
    if (state[i]==3) continue;//若已到位停止，跳过
    float delta=target_angle[i]-current_angle[i];
    float direction=(delta>0)?1.0f:-1.0f;
    float abs_delta=fabsf(delta);//取绝对值
    float decel_distance=(speed[i]*speed[i])/(2.0f*axis_accel[i]);//刹车距离
    if (abs_delta<0.2f) {//死区
    current_angle[i]=target_angle[i];
    speed[i]=0;
    state[i]=3;//停
    }else if (abs_delta<=decel_distance) {
        state[i]=2;//减速
        speed[i]-=axis_accel[i]*DT;
        if(speed[i]<0)speed[i]=0;
    }else if (speed[i]<axis_max_speed[i]) {
        state[i]=0;//加速
        speed[i]+=axis_accel[i]*DT;
        if(speed[i]>axis_max_speed[i]) speed[i]=axis_max_speed[i];
    }else {
    state[i]=1;//匀速
    }
    if (state[i]!=3) {
        current_angle[i]+=speed[i]*direction*DT;//1ms内应转角度
        Set_Servo_Angle(i+1, current_angle[i]);
    }
    }
}
