#include "app_chassis_link.h"
#include "bsp_fdcan.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
FDCAN_HandleTypeDef hfdcan1={0},hfdcan2={1},hfdcan3={2};
FdcanObject g_fdcan_object[kFdcanNbr];
static uint32_t now=1000,masked;
static uint8_t sent[8];static uint32_t sent_id;
uint32_t osKernelGetTickCount(void){return now;}
uint32_t __get_PRIMASK(void){return masked;}
void __disable_irq(void){masked=1;}
void __enable_irq(void){masked=0;}
void FdcanInit(FDCAN_HandleTypeDef *bus,FdcanRxCallback cb){
  assert(bus->index==LINK_BUS);g_fdcan_object[LINK_BUS].hfdcan=bus;
  g_fdcan_object[LINK_BUS].callback=cb;
}
void FdcanTransmit(FDCAN_HandleTypeDef *bus,uint8_t *bytes,uint32_t len,uint32_t id){
  assert(bus->index==LINK_BUS && len==8);memcpy(sent,bytes,8);sent_id=id;
}
static void Inject(uint32_t id,uint8_t *data,uint32_t dlc){
  g_fdcan_object[LINK_BUS].rx_header.DataLength=dlc;
  g_fdcan_object[LINK_BUS].callback(id,data);
}
static void Loopback(void){Inject(sent_id,sent,8);}
static void TestCommand(void){
  ChassisCommand c;
  ChassisLinkSendCommand(0.5f,-0.25f,0.1f,true,true,true,false);
  assert(sent[1]==0x47);Loopback();assert(ChassisLinkGetCommand(&c));
  assert(c.enable && c.auto_spin && c.field_relative && !c.gimbal_relative && fabsf(c.vx-0.5f)<1e-5f);
  ChassisLinkSendCommand(1,1,0,true,false,false,false);Loopback();
  assert(ChassisLinkGetCommand(&c) && !c.field_relative && !c.gimbal_relative);
  ChassisLinkSendCommand(-0.5f,0.25f,0.0f,true,false,false,true);
  assert(sent[1]==0x49);Loopback();
  assert(ChassisLinkGetCommand(&c) && !c.field_relative && c.gimbal_relative && fabsf(c.vx+0.5f)<1e-5f);
  // Defensive mutual exclusion on send: gimbal_relative clears field_relative.
  ChassisLinkSendCommand(0.25f,0.5f,0.0f,true,false,true,true);
  assert(sent[1]==0x49);Loopback();
  assert(ChassisLinkGetCommand(&c) && !c.field_relative && c.gimbal_relative);
  uint32_t count=c.rx_frame_count;
  Loopback();Inject(sent_id,sent,7);
  sent[0]++;sent[1]=0x4D;Loopback(); // reject both field_relative & gimbal_relative set
  sent[0]++;sent[1]=0x11;Loopback();
  assert(ChassisLinkGetCommand(&c) && c.rx_frame_count==count);
  now+=101;assert(!ChassisLinkGetCommand(&c));
  sent[0]-=128;sent[1]=0x49;Loopback();assert(ChassisLinkGetCommand(&c));
  assert(c.enable && c.gimbal_relative);now+=101;ChassisLinkUpdate();
  assert(!ChassisLinkGetCommand(&c) && !c.enable && !c.field_relative && !c.gimbal_relative && c.vx==0);
}
static void TestYaw(void){
  ChassisYawCommand y;
  ChassisLinkSendYawCommand(1.25f,false);assert(sent[1]==0x40);Loopback();
  assert(ChassisLinkGetYawCommand(&y) && fabsf(y.yaw_rate-1.25f)<1e-5f && !y.world_hold);
  ChassisLinkSendYawCommand(-0.5f,true);assert(sent[1]==0x41);Loopback();
  assert(ChassisLinkGetYawCommand(&y) && fabsf(y.yaw_rate+0.5f)<1e-5f && y.world_hold);
  uint32_t count=y.rx_frame_count;
  sent[0]++;sent[7]=1;Loopback();
  assert(ChassisLinkGetYawCommand(&y) && y.rx_frame_count==count);
  sent[7]=0;sent[1]=0x30;Loopback(); // reject old v3 flags
  sent[1]=0x42;Loopback(); // reject reserved bit1 in v4
  assert(ChassisLinkGetYawCommand(&y) && y.rx_frame_count==count);
  now+=101;assert(!ChassisLinkGetYawCommand(&y));
  sent[0]-=130;sent[1]=0x40;Loopback();assert(ChassisLinkGetYawCommand(&y) && !y.world_hold);
  now+=101;sent[0]=255;Loopback();sent[0]=0;Loopback();
  assert(ChassisLinkGetYawCommand(&y) && y.last_seq==0);
  count=y.rx_frame_count;sent[0]=128;Loopback();
  assert(ChassisLinkGetYawCommand(&y) && y.rx_frame_count==count);
  now+=101;ChassisLinkUpdate();assert(!ChassisLinkGetYawCommand(&y) && y.yaw_rate==0);
}
static void TestFeedback(void){
  ChassisYawFeedback in={.angle=0.5f,.omega=-0.75f,.error_code=1,
      .motor_feedback_online=true,.chassis_imu_ready=true,.fault_latched=true},out;
  ChassisLinkSendYawFeedback(&in,true);assert(sent[1]==0x4f);Loopback();
  assert(ChassisLinkGetYawFeedback(&out) && out.fault_latched && out.chassis_imu_ready);
  assert(out.motor_feedback_online && out.command_online && out.angle==0.5f && out.omega==-0.75f);
  now+=101;assert(!ChassisLinkGetYawFeedback(&out));
  sent[0]-=200;Loopback();assert(ChassisLinkGetYawFeedback(&out));
  masked=1;assert(ChassisLinkGetYawFeedback(&out));assert(masked==1);masked=0;
  ChassisFeedback f;float wheels[4]={1,2,3,4};uint8_t temperatures[4]={40,41,42,43};
  ChassisLinkSendFeedback(wheels,temperatures,true,0);Loopback();
  assert(ChassisLinkGetFeedback(&f));now+=101;assert(!ChassisLinkGetFeedback(&f));
  sent[0]-=140;Loopback();assert(ChassisLinkGetFeedback(&f));
}
int main(void){
  ChassisLinkInit();TestCommand();TestYaw();TestFeedback();
  ChassisLinkStats stats;ChassisLinkGetStats(&stats);
  assert(stats.rx_dlc_error==1 && stats.rx_version_error>=3 && stats.rx_seq_duplicate>=1);
  printf("PASS: real board %c v4 codec, world-hold flag, timeouts and telemetry\n",LINK_BUS?'C':'G');
}
