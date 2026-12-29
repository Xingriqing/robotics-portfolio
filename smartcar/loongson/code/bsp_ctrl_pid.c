// #include "bsp_ctrl_pid.h"

// PositionERR_PID PositionERR_PID_FIR;                                                  //偏差控制
// Position_PID  Position_Controller_Fir,Position_Controller_Sec;                        //位置控制
// Increment_PID Pid_SpeedL_Controller,Pid_SpeedR_Controller;                            //速度控制

// /*************************输出限幅函数*************************/
// float PID_Constrain_Float(float amt, float low, float high){
//   return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
// }

// //-------------------------------------------------------------------------------------------------------------------
// // 函数简介     初始化偏差环PID相关参数(获取的摄像头偏差位置式PID初始化)
// // 参数说明     输入值为需要初始化的结构体参数
// // 返回参数     无
// // 使用示例     void positionerr_pid_init(PositionERR_PID *PositionERR_PID_struct)
// // 备注信息     位置式PID参数
// //-------------------------------------------------------------------------------------------------------------------
// void positionerr_pid_init(PositionERR_PID *PositionERR_PID_struct)
// {
//     PositionERR_PID_struct->ERR_OUTPUT = 0.0f;
//     PositionERR_PID_struct->Kd = 0.0f;
//     PositionERR_PID_struct->Kp = 0.0f;
// }

// //-------------------------------------------------------------------------------------------------------------------
// // 函数简介     偏差环PID
// // 参数说明     结构体和摄像头或者电磁线返回来的偏差
// // 返回参数     无
// // 使用示例     positionerr_PID_realise(PositionERR_PID *PositionERR_PID_Input,float ERROR)
// // 备注信息     位置式偏差环实现
// //-------------------------------------------------------------------------------------------------------------------
// float positionerr_PID_realise(PositionERR_PID *PositionERR_PID_Input,float ERROR)
// {
//     PositionERR_PID_Input->ERR_OUTPUT = PositionERR_PID_Input->Kp*ERROR + PositionERR_PID_Input->Kd*(ERROR-PositionERR_PID_Input->last_ERR) + PositionERR_PID_Input->Z_Kd*Gyr_filt.Z;
//     PositionERR_PID_Input->last_ERR = ERROR;
//     return PositionERR_PID_Input->ERR_OUTPUT;
// }

// //-------------------------------------------------------------------------------------------------------------------
// // 函数简介     初始化增量式PID相关参数
// // 参数说明
// // 返回参数     初始化结构体的地址
// // 使用示例     Increment_pid_init(Increment_PID *LPid_Input,Increment_PID *RPid_Input);
// // 备注信息
// //-------------------------------------------------------------------------------------------------------------------
// void Increment_pid_init(Increment_PID *LPid_Input,Increment_PID *RPid_Input)
// {
//     LPid_Input->set_speed = 0.0;
//     LPid_Input->actual_speed = 0.0;
//     LPid_Input->error = 0.0;
//     LPid_Input->error_last = 0.0;
//     LPid_Input->increment_speed = 0.0;
//     //左轮pi参数(增量式)
//     LPid_Input->kp = 0.0;
//     LPid_Input->ki = 0.0;
//     LPid_Input->actual_speedmax = 1250.0;

//     RPid_Input->set_speed = 0.0;
//     RPid_Input->actual_speed = 0.0;
//     RPid_Input->error = 0.0;
//     RPid_Input->error_last = 0.0;
//     RPid_Input->increment_speed = 0.0;
//     //右轮pi参数(增量式)
//     RPid_Input->kp = 0.0;
//     RPid_Input->ki = 0.0;
//     RPid_Input->actual_speedmax = 1562.0;
// }

// //-------------------------------------------------------------------------------------------------------------------
// // 函数简介     增量式PID
// // 参数说明
// // 返回参数     初始化结构体的地址
// // 使用示例     Increment_PID_realised(Increment_PID *Pid_Input,float setspeed,float actspeed);
// // 备注信息     简单PI控制器
// //-------------------------------------------------------------------------------------------------------------------
// float Increment_PID_realised(Increment_PID *Pid_Input,float setspeed,float actspeed)
// {
//     Pid_Input->set_speed = setspeed;
//     Pid_Input->actual_speed = actspeed;
//     Pid_Input->error = Pid_Input->set_speed - Pid_Input->actual_speed;
// //    if(Pid_Input->error<-50) Pid_Input->increment_speed = -1562;
// //    else if((Pid_Input->error>50)) Pid_Input->increment_speed = 1562;
// //    else{
//     Pid_Input->increment_speed += Pid_Input->kp*(Pid_Input->error-Pid_Input->error_last) + Pid_Input->ki*(Pid_Input->error);
//     Pid_Input->increment_speed = PID_Constrain_Float(Pid_Input->increment_speed,-Pid_Input->actual_speedmax,Pid_Input->actual_speedmax);
//     Pid_Input->error_last = Pid_Input->error;
// //    }
//     return Pid_Input->increment_speed;
// }

// //-------------------------------------------------------------------------------------------------------------------
// // 函数简介     初始化位置式PID相关参数
// // 参数说明
// // 返回参数     初始化结构体的地址
// // 使用示例     Position_pid_init(Position_PID *Position_Pid_Input);
// // 备注信息
// //-------------------------------------------------------------------------------------------------------------------
// void Position_pid_init(Position_PID *Position_Pid_Input1,Position_PID *Position_Pid_Input2)
// {
//     /*********位置式第一组参数*********/
//     Position_Pid_Input1->Set = 0.0;
//     Position_Pid_Input1->Actual = 0.0;
//     Position_Pid_Input1->Output = 0.0;
//     Position_Pid_Input1->error = 0.0;
//     Position_Pid_Input1->error_last = 0.0;
//     Position_Pid_Input1->ierror = 0.0;
//     Position_Pid_Input1->derror = 0.0;

//     Position_Pid_Input1->Kp = 0.0;
//     Position_Pid_Input1->Ki = 0.0;
//     Position_Pid_Input1->Kd = 0.0;

//     Position_Pid_Input1->ierror_max = 500.0;
//     Position_Pid_Input1->ierror_sum = 0.0;
//     Position_Pid_Input1->ierror_sum_max = 750.0;
//     Position_Pid_Input1->ierror_flag = 1;
//     Position_Pid_Input1->ierror_remove_max = 2300.0;

//    /*********位置式第二组参数*********/
//     Position_Pid_Input2->Set = 0.0;
//     Position_Pid_Input2->Actual = 0.0;
//     Position_Pid_Input2->Output = 0.0;
//     Position_Pid_Input2->error = 0.0;
//     Position_Pid_Input2->error_last = 0.0;
//     Position_Pid_Input2->ierror = 0.0;
//     Position_Pid_Input2->derror = 0.0;

//     Position_Pid_Input2->Kp = 0.0;
//     Position_Pid_Input2->Ki = 0.0;
//     Position_Pid_Input2->Kd = 0.0;

//     Position_Pid_Input2->ierror_max = 500.0;
//     Position_Pid_Input2->ierror_sum = 0.0;
//     Position_Pid_Input2->ierror_sum_max = 750.0;
//     Position_Pid_Input2->ierror_flag = 1;
//     Position_Pid_Input2->ierror_remove_max = 2300.0;
// }

// //-------------------------------------------------------------------------------------------------------------------
// // 函数简介     位置式PID
// // 参数说明
// // 返回参数     初始化结构体的地址
// // 使用示例     Position_PID_realised(Position *Pid_Input,float set,float act);
// // 备注信息     位置式pid控制器件
// //-------------------------------------------------------------------------------------------------------------------
// double Position_PID_realised(Position_PID *Pid_Input,float set,float act)
// {
//     Pid_Input->Set = set;
//     Pid_Input->Actual = act;
//     Pid_Input->error = Pid_Input->Set - Pid_Input->Actual;
//     Pid_Input->ierror += Pid_Input->error;
//     Pid_Input->derror = Pid_Input->error - Pid_Input->error_last;

//     Pid_Input->Output = Pid_Input->Kp*Pid_Input->error + Pid_Input->Kd*Pid_Input->derror;
//     Pid_Input->error_last = Pid_Input->error;
//     Pid_Input->Output +=0.5;
//     return Pid_Input->Output;
// }
// /*********************************************Fuzzy *********************************************/

// /*********************************************
//  *函数：模糊pid函数
//  *函数名：mohu_pid()
//  *备注：要测量 误差值 误差的差值
//  *日期：2022/05/30
//  *修改日期：
//  *********************************************/
// float Fuzzy_P(float E, float EC)
// {
//     /*输入量P语言值特征点*/
//     float EFF[7] = {-20, -12, -6, 0, 6, 12, 20};    //Error范围

//     /*输入量D语言值特征点*/
//     float DFF[7] = {-0.6, -0.4, -0.2, 0, 0.2, 0.4, 0.6};  // 误差变化率范围

//     /*输出量U语言值特征点(根据赛道类型选择不同的输出值)*/
//     float UFF[7] = {0.15,0.2, 0.4, 0.6, 0.8, 1, 1.2}; // 1.15 2  2.2 2.4 2.6 2.8 3 4}
//     // float UFF[7] = {2.0, 2.1, 2.2, 2.4, 2.8, 2.8, 3};
//     int rule[7][7] = {
//         {6, 5, 4, 3, 2, 1, 0},                           //规则表，不建议修改
//         {5, 4, 3, 2, 1, 0, 1},
//         {4, 3, 2, 1, 0, 1, 2},
//         {3, 2, 1, 0, 1, 2, 3},
//         {2, 1, 0, 1, 2, 3, 4},
//         {1, 0, 1, 2, 3, 4, 5},
//         {0, 1, 2, 3, 4, 5, 6},
//     };

//     float U = 0;                                 /*偏差,偏差微分以及输出值的精确量*/
//     float PF[2] = {0}, DF[2] = {0}, UF[4] = {0}; //偏差,偏差微分以及输出值的隶属度

//     int Pn = 0, Dn = 0, Un[4] = {0};
//     float t1 = 0, t2 = 0, t3 = 0, t4 = 0, temp1 = 0, temp2 = 0;
//     /*隶属度的确定*/
//     /*根据PD的指定语言值获得有效隶属度*/
//     if (E > EFF[0] && E < EFF[6])
//     {
//         if (E <= EFF[1])
//         {
//             Pn = -2;
//             PF[0] = (EFF[1] - E) / (EFF[1] - EFF[0]);
//         }
//         else if (E <= EFF[2])
//         {
//             Pn = -1;
//             PF[0] = (EFF[2] - E) / (EFF[2] - EFF[1]);
//         }
//         else if (E <= EFF[3])
//         {
//             Pn = 0;
//             PF[0] = (EFF[3] - E) / (EFF[3] - EFF[2]);
//         }
//         else if (E <= EFF[4])
//         {
//             Pn = 1;
//             PF[0] = (EFF[4] - E) / (EFF[4] - EFF[3]);
//         }
//         else if (E <= EFF[5])
//         {
//             Pn = 2;
//             PF[0] = (EFF[5] - E) / (EFF[5] - EFF[4]);
//         }
//         else if (E <= EFF[6])
//         {
//             Pn = 3;
//             PF[0] = (EFF[6] - E) / (EFF[6] - EFF[5]);
//         }
//     }

//     else if (E <= EFF[0])
//     {
//         Pn = -2;
//         PF[0] = 1;
//     }
//     else if (E >= EFF[6])
//     {
//         Pn = 3;
//         PF[0] = 0;
//     }

//     PF[1] = 1 - PF[0];

//     //判断D的隶属度
//     if (EC > DFF[0] && EC < DFF[6])
//     {
//         if (EC <= DFF[1])
//         {
//             Dn = -2;
//             DF[0] = (DFF[1] - EC) / (DFF[1] - DFF[0]);
//         }
//         else if (EC <= DFF[2])
//         {
//             Dn = -1;
//             DF[0] = (DFF[2] - EC) / (DFF[2] - DFF[1]);
//         }
//         else if (EC <= DFF[3])
//         {
//             Dn = 0;
//             DF[0] = (DFF[3] - EC) / (DFF[3] - DFF[2]);
//         }
//         else if (EC <= DFF[4])
//         {
//             Dn = 1;
//             DF[0] = (DFF[4] - EC) / (DFF[4] - DFF[3]);
//         }
//         else if (EC <= DFF[5])
//         {
//             Dn = 2;
//             DF[0] = (DFF[5] - EC) / (DFF[5] - DFF[4]);
//         }
//         else if (EC <= DFF[6])
//         {
//             Dn = 3;
//             DF[0] = (DFF[6] - EC) / (DFF[6] - DFF[5]);
//         }
//     }
//     //不在给定的区间内
//     else if (EC <= DFF[0])
//     {
//         Dn = -2;
//         DF[0] = 1;
//     }
//     else if (EC >= DFF[6])
//     {
//         Dn = 3;
//         DF[0] = 0;
//     }

//     DF[1] = 1 - DF[0];

//     /*使用误差范围优化后的规则表rule[7][7]*/
//     /*输出值使用13个隶属函数,中心值由UFF[7]指定*/
//     /*一般都是四个规则有效*/
//     Un[0] = rule[Pn + 2][Dn + 2];
//     Un[1] = rule[Pn + 3][Dn + 2];
//     Un[2] = rule[Pn + 2][Dn + 3];
//     Un[3] = rule[Pn + 3][Dn + 3];

//     if (PF[0] <= DF[0]) //求小
//         UF[0] = PF[0];
//     else
//         UF[0] = DF[0];
//     if (PF[1] <= DF[0])
//         UF[1] = PF[1];
//     else
//         UF[1] = DF[0];
//     if (PF[0] <= DF[1])
//         UF[2] = PF[0];
//     else
//         UF[2] = DF[1];
//     if (PF[1] <= DF[1])
//         UF[3] = PF[1];
//     else
//         UF[3] = DF[1];
//     /*同隶属函数输出语言值求大*/
//     if (Un[0] == Un[1])
//     {
//         if (UF[0] > UF[1])
//             UF[1] = 0;
//         else
//             UF[0] = 0;
//     }
//     if (Un[0] == Un[2])
//     {
//         if (UF[0] > UF[2])
//             UF[2] = 0;
//         else
//             UF[0] = 0;
//     }
//     if (Un[0] == Un[3])
//     {
//         if (UF[0] > UF[3])
//             UF[3] = 0;
//         else
//             UF[0] = 0;
//     }
//     if (Un[1] == Un[2])
//     {
//         if (UF[1] > UF[2])
//             UF[2] = 0;
//         else
//             UF[1] = 0;
//     }
//     if (Un[1] == Un[3])
//     {
//         if (UF[1] > UF[3])
//             UF[3] = 0;
//         else
//             UF[1] = 0;
//     }
//     if (Un[2] == Un[3])
//     {
//         if (UF[2] > UF[3])
//             UF[3] = 0;
//         else
//             UF[2] = 0;
//     }
//     t1 = UF[0] * UFF[Un[0]];
//     t2 = UF[1] * UFF[Un[1]];
//     t3 = UF[2] * UFF[Un[2]];
//     t4 = UF[3] * UFF[Un[3]];
//     temp1 = t1 + t2 + t3 + t4;
//     temp2 = UF[0] + UF[1] + UF[2] + UF[3]; //模糊量输出
//     U = temp1 / temp2;
//     return U;
// }



// float Fuzzy_D(float E, float EC)
// {
//     /*输入量P语言值特征点*/
//     float EFF[7] = {-56, -20, -10, 0, 10, 25, 56};
//     /*输入量D语言值特征点*/
//     float DFF[7] = {-2.5, -1.5, -0.5, 0, 0.5, 1.5, 2};
//     /*输出量U语言值特征点(根据赛道类型选择不同的输出值)*/
//     float UFF[7] = {2.3, 4.2, 8.2, 7, 6, 5, 4};
//     // float UFF[7] = {0.6, 0.9, 1.2, 8, 7, 6, 5};

//     int rule[7][7] = {
//         {0, 1, 2, 3, 4, 5, 6},
//         {1, 2, 3, 4, 5, 6, 5},
//         {2, 3, 4, 5, 6, 5, 4},
//         {3, 4, 5, 6, 5, 4, 3},
//         {4, 5, 6, 5, 4, 3, 2},
//         {5, 6, 5, 4, 3, 2, 1},
//         {6, 5, 4, 3, 2, 1, 0},
//     };

//     float U = 0; /*偏差,偏差微分以及输出值的精确量*/
//     float PF[2] = {0}, DF[2] = {0}, UF[4] = {0};
//     /*偏差,偏差微分以及输出值的隶属度*/
//     int Pn = 0, Dn = 0, Un[4] = {0};
//     float t1 = 0, t2 = 0, t3 = 0, t4 = 0, temp1 = 0, temp2 = 0;
//     /*隶属度的确定*/
//     /*根据PD的指定语言值获得有效隶属度*/
//     if (E > EFF[0] && E < EFF[6])
//     {
//         if (E <= EFF[1])
//         {
//             Pn = -2;
//             PF[0] = (EFF[1] - E) / (EFF[1] - EFF[0]);
//         }
//         else if (E <= EFF[2])
//         {
//             Pn = -1;
//             PF[0] = (EFF[2] - E) / (EFF[2] - EFF[1]);
//         }
//         else if (E <= EFF[3])
//         {
//             Pn = 0;
//             PF[0] = (EFF[3] - E) / (EFF[3] - EFF[2]);
//         }
//         else if (E <= EFF[4])
//         {
//             Pn = 1;
//             PF[0] = (EFF[4] - E) / (EFF[4] - EFF[3]);
//         }
//         else if (E <= EFF[5])
//         {
//             Pn = 2;
//             PF[0] = (EFF[5] - E) / (EFF[5] - EFF[4]);
//         }
//         else if (E <= EFF[6])
//         {
//             Pn = 3;
//             PF[0] = (EFF[6] - E) / (EFF[6] - EFF[5]);
//         }
//     }

//     else if (E <= EFF[0])
//     {
//         Pn = -2;
//         PF[0] = 1;
//     }
//     else if (E >= EFF[6])
//     {
//         Pn = 3;
//         PF[0] = 0;
//     }

//     PF[1] = 1 - PF[0];

//     //判断D的隶属度
//     if (EC > DFF[0] && EC < DFF[6])
//     {
//         if (EC <= DFF[1])
//         {
//             Dn = -2;
//             DF[0] = (DFF[1] - EC) / (DFF[1] - DFF[0]);
//         }
//         else if (EC <= DFF[2])
//         {
//             Dn = -1;
//             DF[0] = (DFF[2] - EC) / (DFF[2] - DFF[1]);
//         }
//         else if (EC <= DFF[3])
//         {
//             Dn = 0;
//             DF[0] = (DFF[3] - EC) / (DFF[3] - DFF[2]);
//         }
//         else if (EC <= DFF[4])
//         {
//             Dn = 1;
//             DF[0] = (DFF[4] - EC) / (DFF[4] - DFF[3]);
//         }
//         else if (EC <= DFF[5])
//         {
//             Dn = 2;
//             DF[0] = (DFF[5] - EC) / (DFF[5] - DFF[4]);
//         }
//         else if (EC <= DFF[6])
//         {
//             Dn = 3;
//             DF[0] = (DFF[6] - EC) / (DFF[6] - DFF[5]);
//         }
//     }
//     //不在给定的区间内
//     else if (EC <= DFF[0])
//     {
//         Dn = -2;
//         DF[0] = 1;
//     }
//     else if (EC >= DFF[6])
//     {
//         Dn = 3;
//         DF[0] = 0;
//     }

//     DF[1] = 1 - DF[0];

//     /*使用误差范围优化后的规则表rule[7][7]*/
//     /*输出值使用13个隶属函数,中心值由UFF[7]指定*/
//     /*一般都是四个规则有效*/
//     Un[0] = rule[Pn + 2][Dn + 2];
//     Un[1] = rule[Pn + 3][Dn + 2];
//     Un[2] = rule[Pn + 2][Dn + 3];
//     Un[3] = rule[Pn + 3][Dn + 3];

//     if (PF[0] <= DF[0]) //求小
//         UF[0] = PF[0];
//     else
//         UF[0] = DF[0];
//     if (PF[1] <= DF[0])
//         UF[1] = PF[1];
//     else
//         UF[1] = DF[0];
//     if (PF[0] <= DF[1])
//         UF[2] = PF[0];
//     else
//         UF[2] = DF[1];
//     if (PF[1] <= DF[1])
//         UF[3] = PF[1];
//     else
//         UF[3] = DF[1];
//     /*同隶属函数输出语言值求大*/
//     if (Un[0] == Un[1])
//     {
//         if (UF[0] > UF[1])
//             UF[1] = 0;
//         else
//             UF[0] = 0;
//     }
//     if (Un[0] == Un[2])
//     {
//         if (UF[0] > UF[2])
//             UF[2] = 0;
//         else
//             UF[0] = 0;
//     }
//     if (Un[0] == Un[3])
//     {
//         if (UF[0] > UF[3])
//             UF[3] = 0;
//         else
//             UF[0] = 0;
//     }
//     if (Un[1] == Un[2])
//     {
//         if (UF[1] > UF[2])
//             UF[2] = 0;
//         else
//             UF[1] = 0;
//     }
//     if (Un[1] == Un[3])
//     {
//         if (UF[1] > UF[3])
//             UF[3] = 0;
//         else
//             UF[1] = 0;
//     }
//     if (Un[2] == Un[3])
//     {
//         if (UF[2] > UF[3])
//             UF[3] = 0;
//         else
//             UF[2] = 0;
//     }
//     t1 = UF[0] * UFF[Un[0]];
//     t2 = UF[1] * UFF[Un[1]];
//     t3 = UF[2] * UFF[Un[2]];
//     t4 = UF[3] * UFF[Un[3]];
//     temp1 = t1 + t2 + t3 + t4;
//     temp2 = UF[0] + UF[1] + UF[2] + UF[3]; //模糊量输出
//     U = temp1 / temp2;
//     return U;
// }



// /*********************************************LADRC *********************************************/

// float r_LADRC   = 100,//快速跟踪因子
//       h_LADRC   = 0.002;//滤波因子,系统调用步长
// float b0_LADRC  = 250,//系统系数
//       wc_LADRC  = 50,//delta为fal（e，alpha，delta）函数的线性区间宽度
//       w0_LADRC  = 200;//扩张状态观测器反馈增益1

//  /**
//   * 函数说明 LADRC初始参考值
//   *         WangShun于2022-07-03创建
//   */
// const float LADRC_Unit[5][5]=//h,r,wc,w0,b0 as uausal w0=4wc wc=10/ts b0 from max 2 min
// {
//     {0.005,20,100,400,0.5},
//     {0.001,20,33,133,8},
//     {0.005,100,20,80,0.5},
//     {0.005,100,14,57,0.5},
//     {0.005,100,50,10,1}
// };
// /**
//   * 函数说明：LADRC初始化
//   *         WangShun于2022-07-03创建
//   */
// void LADRC_Init(LADRC_NUM *LADRC_TYPE1)
// {
//     LADRC_TYPE1->h= h_LADRC; //定时时间及时间步长
//     LADRC_TYPE1->r =r_LADRC; //跟踪速度参数
//     LADRC_TYPE1->wc=wc_LADRC; //观测器带宽
//     LADRC_TYPE1->w0=w0_LADRC; //状态误差反馈率带宽
//     LADRC_TYPE1->b0=b0_LADRC; //系统参数
// }
// /**
//   * 函数说明：LADRC缺省
//   *         WangShun于2022-07-03创建
//   */
// void LADRC_REST(LADRC_NUM *LADRC_TYPE1)
// {
//     LADRC_TYPE1->z1= 0; //定时时间及时间步长
//     LADRC_TYPE1->z2 =0; //跟踪速度参数
//     LADRC_TYPE1->z3=0; //观测器带宽

// }
// /**
//   * 函数名：void ADRC_TD(LADRC_NUM *LADRC_TYPE1,float Expect)
//   * 函数说明：LADRC跟踪微分部分
//   * @param[in]  入口参数，期望值Expect(v0)输出值v1,v2
//   * @par 修改日志
//   *         WangShun于2022-05-28创建
//   */
// void LADRC_TD(LADRC_NUM *LADRC_TYPE1,float Expect)
// {
//     float fh= -LADRC_TYPE1->r*LADRC_TYPE1->r*(LADRC_TYPE1->v1-Expect)-2*LADRC_TYPE1->r*LADRC_TYPE1->v2;
//     LADRC_TYPE1->v1+=LADRC_TYPE1->v2*LADRC_TYPE1->h;
//     LADRC_TYPE1->v2+=fh*LADRC_TYPE1->h;
// }
// /**
//   * 函数名：LADRC_ESO(LADRC_NUM *LADRC_TYPE1,float FeedBack)
//   * 函数说明：LADRC线性状态观测器
//   * @param[in]
//   * @par 修改日志
//   *         WangShun于2022-07-03创建
//   */
// void LADRC_ESO(LADRC_NUM *LADRC_TYPE1,float FeedBack)
// {
//     float Beita_01=3*LADRC_TYPE1->w0;
//     float Beita_02=3*LADRC_TYPE1->w0*LADRC_TYPE1->w0;
//     float Beita_03=LADRC_TYPE1->w0*LADRC_TYPE1->w0*LADRC_TYPE1->w0;

//     float e= LADRC_TYPE1->z1-FeedBack;
//     LADRC_TYPE1->z1+= (LADRC_TYPE1->z2 - Beita_01*e)*LADRC_TYPE1->h;
//     LADRC_TYPE1->z2+= (LADRC_TYPE1->z3 - Beita_02*e + LADRC_TYPE1->b0*LADRC_TYPE1->u)*LADRC_TYPE1->h;
//     LADRC_TYPE1->z3+=-Beita_03*e*LADRC_TYPE1->h;
// }
// int decelerate_max = 8000;
// int increase_max = 4000;
// /**
//    *@Brief  LADRC_LSEF
//    *@Date   线性控制率
//             WangShun于2022-07-03创建
//    */
// void LADRC_LF(LADRC_NUM *LADRC_TYPE1)
// {
//     float Kp=LADRC_TYPE1->wc*LADRC_TYPE1->wc;
//     float Kd=2*LADRC_TYPE1->wc;
//     /**
//        *@Brief  按自抗扰入门书上kd = 2wc
//        *@Before Kd=3*LADRC_TYPE1->wc;
//        *@Now    Kd=2*LADRC_TYPE1->wc;
//        *@WangShun  2022-04-27  注释
//        */
//     float e1=LADRC_TYPE1->v1-LADRC_TYPE1->z1;
//     float e2=LADRC_TYPE1->v2-LADRC_TYPE1->z2;
//     float u0=Kp*e1+Kd*e2;
//     LADRC_TYPE1->u=(u0-LADRC_TYPE1->z3)/LADRC_TYPE1->b0;
//     if(LADRC_TYPE1->u>increase_max)
//         LADRC_TYPE1->u=increase_max;
//     else if(LADRC_TYPE1->u<-decelerate_max)
//         LADRC_TYPE1->u=-decelerate_max;
// }
// /**
//   * LADRC控制函数 .
//   * 将其置于任务循环中即可
//   * @par 其它
//   * @par 修改日志
//   * @WangShun  2022-07-03  注释
//   */
// void LADRC_Loop(LADRC_NUM *LADRC_TYPE1,float Expect,float RealTimeOut)
// {
//     float  Expect_Value = Expect;
//     float  Measure = RealTimeOut;
//     LADRC_TD(LADRC_TYPE1,Expect_Value);
//     LADRC_ESO(LADRC_TYPE1,Measure);
//     LADRC_LF(LADRC_TYPE1);
// }



