/**
 *******************************************************************************
 * @file      :HW_fdcan.cpp
 * @brief     :
 * @history   :
 *  Version     Date            Author          Note
 *  V0.9.0      yyyy-mm-dd      <author>        1. <note>
 *******************************************************************************
 * @attention :
 *******************************************************************************
 *  Copyright (c) 2023 Hello World Team, Zhejiang University.
 *  All Rights Reserved.
 *******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "HW_fdcan.hpp"
#include "stdint.h"
#include "math.h"
#include "tim.h"
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
static FDCAN_RxHeaderTypeDef rx_header1, rx_header3;
static uint8_t can1_rx_data[8], can3_rx_data[8];
int32_t cc;
int32_t count,vv,vm,s,ss,sss,s1,ss1,sss1;
uint32_t pTxMailbox;
double kp=20,ki=0.1,kd=30,jj;
int16_t mergeBytes(uint8_t highByte, uint8_t lowByte) 
{
    // 将高8位和低8位组合成16位整数，利用C++的类型转换自动处理符号（补码）
    return (static_cast<int16_t>(highByte) << 8) | lowByte;
}
class b6020
{
  public:
  int32_t angle,speed,dianliu;
  void build(uint8_t data[8])
  {
    angle=mergeBytes(data[0],data[1]);
    if (abs(angle-vm)>10+abs(angle+8191-vm)) angle=angle+8191;
    if (abs(angle-vm)>10+abs(angle+8191-vm)) angle=angle+8191;
    if (abs(angle-vm)>10+abs(angle-8191-vm)) angle=angle-8191;
    if (abs(angle-vm)>10+abs(angle-8191-vm)) angle=angle-8191;
    speed=mergeBytes(data[2],data[3]);
    dianliu=mergeBytes(data[4],data[5]);
  }
  private:
};
b6020 bb;
double pai=3.1415926536;
class pid
{
  public:
  //0:mubiao  1:xianshi  2:last  3:pre(e)
  int32_t c[5],s[5],j[5];//dianliu jiasu sudu jiaodu
  void build(b6020 b)
  {
    c[2]=c[1];     c[3]+=c[0]-c[1];
    s[2]=s[1];     s[3]+=s[0]-s[1];
    j[2]=j[1];     j[3]+=j[0]-j[1];
    c[1]=b.dianliu;
    s[1]=b.speed;
    j[1]=b.angle;
  }
  int32_t ji (int32_t p,int32_t i,int32_t d)
  {
    return (kp*p+ki*i+kd*d);
  }
  int32_t ji1 (int32_t p,int32_t i,int32_t d)
  {
    return (0.2*p+0*i+0.3*d);
  }
  int32_t sc (int32_t ms)
  {
    s[0]=ms;
    c[0]=ji(s[0]-s[1],s[3],(s[0]-s[1])-(s[0]-s[2]));
    return c[0];
  }
  int32_t go(double hudu)
  {
    //double hudu1;
    hudu=hudu-int(hudu/(2*pai))*(2*pai);
    int32_t e;
    if (hudu<0) hudu=hudu+(2*pai);
    if (hudu<0) hudu=hudu+(2*pai);
    e=int (hudu*1303.638);
    if (abs(e-j[1])>10+abs(e+8191-j[1])) e=e+8191;
    if (abs(e-j[1])>10+abs(e+8191-j[1])) e=e+8191;
    if (abs(e-j[1])>10+abs(e-8191-j[1])) e=e-8191;
    if (abs(e-j[1])>10+abs(e-8191-j[1])) e=e-8191;
    return e;
  }
  int32_t jc (double mj)
  {
    j[0]=go(mj);
    s[0]=ji1(j[0]-j[1],j[3],(j[0]-j[1])-(j[0]-j[2]));
    c[0]=ji(s[0]-s[1],s[3],(s[0]-s[1])-(s[0]-s[2]));
    return c[0];
  }

  int32_t jc1 (double mj)
  {
    s[0]=ji1(j[0]-j[1],j[3],(j[0]-j[1])-(j[0]-j[2]));
    c[0]=ji(s[0]-s[1],s[3],(s[0]-s[1])-(s[0]-s[2]));
    return c[0];
  }
  private:
};
pid pp;
/* External variables --------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/

/**
 * @brief
 * @param        *hcan:
 * @retval       None
 * @note        None
 */
void FdcanFilterInit(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo) {

  FDCAN_FilterTypeDef filter_config{
      .IdType = FDCAN_STANDARD_ID,
      .FilterIndex = 0,
      .FilterType = FDCAN_FILTER_MASK,
      .FilterID1 = 0x000,
      .FilterID2 = 0x000,
      .RxBufferIndex = 0,
      .IsCalibrationMsg = 0,
  };
  filter_config.FilterConfig = fifo;

  if (HAL_FDCAN_ConfigFilter(hfdcan, &filter_config) != HAL_OK) {
    Error_Handler();
  }
}
/**
 * @brief   CAN中断的回调函数，全部数据解析都在该函数中
 * @param   hcan为CAN句柄
 * @retval  none
 * @note
 **/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs) {
   
  if (hfdcan == &hfdcan1) {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header1,
                               can1_rx_data) ==
        HAL_OK) // 获得接收到的数据头和数据
    {
      if (rx_header1.Identifier == 0x204+(1)) //(id)
      { // 帧头校验// 校验通过进行具体数据处理
        bb.build(can1_rx_data);
        pp.build(bb);
        vv=pp.j[1];
        vm=pp.j[0]; s++;
      }
    }
  }

   else if (hfdcan == &hfdcan2) {}

  
  HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                 0); // 再次使能FIFO0接收中断
}
/**
 * @brief   CAN中断的回调函数，全部数据解析都在该函数中
 * @param   hcan为CAN句柄x
  }
  HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO1_NEW_MESSAGE,
                                 0); // 再次使能FIFO0接收中断
}





/**
 * @brief   向can总线发送数据，抄官方的
 * @param   hcan为CAN句柄
 * @param	msg为发送数组首地址
 * @param	id为发送报文
 * @param	len为发送数据长度（字节数）
 * @retval  none
 * @note    主控发送都是len=8字节，再加上帧间隔3位，理论上can总线1ms最多传输9帧
 **/
void FdcanSendMsg(FDCAN_HandleTypeDef *hfdcan, uint8_t *msg, uint32_t id,
                  uint8_t len) {
  FDCAN_TxHeaderTypeDef TxMessageHeader = {0};

  TxMessageHeader.Identifier = id;                // 32位ID
  TxMessageHeader.IdType = FDCAN_STANDARD_ID;     // 标准ID
  TxMessageHeader.TxFrameType = FDCAN_DATA_FRAME; // 数据帧
  TxMessageHeader.DataLength = len;               // 数据长度
  TxMessageHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  TxMessageHeader.BitRateSwitch = FDCAN_BRS_OFF;           // 关闭速率切换
  TxMessageHeader.FDFormat = FDCAN_CLASSIC_CAN;            // 传统的CAN模式
  TxMessageHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS; // 无发送事件
  TxMessageHeader.MessageMarker = 0;
  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxMessageHeader, msg) != HAL_OK) {
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)//huidiao(zidong dingyi/diaoyong) 1kHz
{
  sss++;
  if (htim==&htim1)
  {   
    count++;
    if (count>=15000) count=0;
    if (count==2000)
    {
      jj=-5*pai/6;
      cc=pp.jc(jj);
    }
    if (count==4000)
    {
      jj=5*pai/6;
      cc=pp.jc(jj);
    }
    if (count==6000)
    {
      jj=pai/3;
      cc=pp.jc(jj);
    }
      
    if (count==8000)
    {
      jj=2*pai/3;
      cc=pp.jc(jj);
    }
      
    if (count==10000)
    {
      jj=pai/4;
      cc=pp.jc(jj);
    }
      
    if (count==12000)
    {
      jj=-pai;
      cc=pp.jc(jj);
    }
      
    if (count==14000)
    {
       jj=0;
       cc=pp.jc(jj);
    }
    cc=pp.jc1(jj);
    uint8_t mms[8]={0};
    mms[0]=(cc>>8)&0xff;mms[1]=(cc>>0)&0xff;// cover all
    mms[2]=(cc>>8)&0xff;mms[3]=(cc>>0)&0xff;
    mms[4]=(cc>>8)&0xff;mms[5]=(cc>>0)&0xff;
    mms[6]=(cc>>8)&0xff;mms[7]=(cc>>0)&0xff;
    FdcanSendMsg(&hfdcan1,mms,0x1fe,8); // id c(f1t4)=0x1fe
    FdcanSendMsg(&hfdcan1,mms,0x2fe,8); // id c(f5t7)=0x2fe
    count++;
  }
}