#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include <math.h>
#include "PID.h"
#include "NRF24L01.h"
#include <string.h>
#include <stdlib.h>
//软蛋版本
void PID_Init(PID_t *p)
{
	p->Target = 0;
	p->Actual = 0;
	p->Actual1 = 0;
	p->Out = 0;
	p->Error0 = 0;
	p->Error1 = 0;
	p->ErrorInt = 0;
}


/*MPU6050 test*/
int16_t AX, AY, AZ, GX, GY, GZ;
uint8_t TimerErrorFlag;
uint16_t TimerCount;

float AngleAcc;
float AngleGyro;
float Angle;

uint8_t KeyNum, RunFlag = 0;
int16_t LeftPWM, RightPWM;
int16_t AvePWM;
float DifPWM;	

float LeftSpeed, RightSpeed;
float AveSpeed, DifSpeed;

PID_t AnglePID = {
	.Kp = 4.90,
	.Ki = 0.20,
	.Kd = 3.24,
	
	.OutMax = 80,
	.OutMin = -80,
	
	.OutOffset = 3,
	
	.ErrorIntMax = 600,
	.ErrorIntMin = -600,
};

PID_t SpeedPID = {
	.Kp = 0.68,
	.Ki = 0,
	.Kd = 0,
	
	.OutMax = 15,
	.OutMin = -15,
};

PID_t TurnPID = {
	.Kp = 8,
	.Ki = 0,
	.Kd = 0,
	
	.OutMax = 60,
	.OutMin = -60,
};

int main(void)
{
	OLED_Init();
	MPU6050_Init();
	Timer_Init();
	BlueSerial_Init();
	LED_Init();
	Key_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();
	NRF24L01_Init();

	
	while(1)
	{	
		if (RunFlag)
		{
			LED_ON();
		}else 
		{
			LED_OFF();
		}
		
		KeyNum = Key_GetNum();
		if (KeyNum == 1)
		{
			if ( RunFlag == 0)
			{
				PID_Init(&AnglePID);
				PID_Init(&SpeedPID);
				PID_Init(&TurnPID);
				RunFlag = 1;
			}
			else
			{
				RunFlag = 0;
			}
//			BlueSerial_Printf("KeyNum=%d\r\n", KeyNum);
//			BlueSerial_Printf("RunFlag=%d\r\n", RunFlag);
		}
		OLED_Clear();
		OLED_Printf(0, 0, OLED_6X8, " Angle");
		OLED_Printf(0, 8, OLED_6X8, "P:%05.2f", AnglePID.Kp);
		OLED_Printf(0, 16, OLED_6X8, "I:%05.2f", AnglePID.Ki);
		OLED_Printf(0, 24, OLED_6X8, "D:%05.2f", AnglePID.Kd);
		OLED_Printf(0, 32, OLED_6X8, "T:%+05.1f", AnglePID.Target);
		OLED_Printf(0, 40, OLED_6X8, "A:%+05.1f", Angle);
		OLED_Printf(0, 48, OLED_6X8, "O:%+05.0f", AnglePID.Out);
			
		OLED_Printf(42, 56, OLED_6X8, "Offset:%02.0f", AnglePID.OutOffset);
		
		OLED_Printf(42, 0, OLED_6X8, " Speed");
		OLED_Printf(42, 8, OLED_6X8, "P:%05.2f", SpeedPID.Kp);
		OLED_Printf(42, 16, OLED_6X8, "I:%05.2f", SpeedPID.Ki);
		OLED_Printf(42, 24, OLED_6X8, "D:%05.2f", SpeedPID.Kd);
		OLED_Printf(42, 32, OLED_6X8, "T:%+05.1f", SpeedPID.Target);
		OLED_Printf(42, 40, OLED_6X8, "A:%+05.1f", AveSpeed);
		OLED_Printf(42, 48, OLED_6X8, "O:%+05.0f", SpeedPID.Out);	

		OLED_Printf(84, 0, OLED_6X8, " Turn");
		OLED_Printf(84, 8, OLED_6X8, "P:%05.2f",  TurnPID.Kp);
		OLED_Printf(84, 16, OLED_6X8, "I:%05.2f", TurnPID.Ki);
		OLED_Printf(84, 24, OLED_6X8, "D:%05.2f", TurnPID.Kd);
		OLED_Printf(84, 32, OLED_6X8, "T:%+05.1f", TurnPID.Target);
		OLED_Printf(84, 40, OLED_6X8, "A:%+05.1f", DifSpeed);
		OLED_Printf(84, 48, OLED_6X8, "O:%+05.0f", TurnPID.Out);
		OLED_Update();
		
		if (NRF24L01_Receive() == 1)
		{
			uint8_t ID = NRF24L01_RxPacket[0];
			
			if (ID == 0x00 || ID == 0x01)
			{
				if (ID == 0x01)
				{
					NRF24L01_TxPacket[0] = 0x02;
					NRF24L01_TxPacket[1] = (int8_t)LeftPWM;
					NRF24L01_TxPacket[2] = (int8_t)RightPWM;
					//数据回传
					*(float *)&NRF24L01_TxPacket[4] = Angle;
					*(float *)&NRF24L01_TxPacket[8] = LeftSpeed;
					*(float *)&NRF24L01_TxPacket[12] = RightSpeed;
					
					NRF24L01_Send();
				}
				
				
				//int8_t LH = NRF24L01_RxPacket[1];
				int8_t LV = NRF24L01_RxPacket[2];
				int8_t RH = NRF24L01_RxPacket[3];
				//int8_t RV = NRF24L01_RxPacket[4];
				uint8_t KEY = NRF24L01_RxPacket[5];
				
				SpeedPID.Target = LV / 25.0;
				TurnPID.Target = RH / 25.0;
				
				if (KEY == 1)
				{
					if ( RunFlag == 0)
					{
						PID_Init(&AnglePID);
						PID_Init(&SpeedPID);
						PID_Init(&TurnPID);
						RunFlag = 1;
					}
					else
					{
						RunFlag = 0;
					}
				}
					
			} 
					
		}
		
		
		if (BlueSerial_RxFlag == 1)
		{
			char *Tag = strtok(BlueSerial_RxPacket, ",");
			if (strcmp(Tag, "key") == 0)
			{
				char *Name = strtok(NULL, ",");
				char *Action = strtok(NULL, ",");
						
			}
			else if (strcmp(Tag, "slider") == 0)
			{
				char *Name = strtok(NULL, ",");
				char *Value = strtok(NULL, ",");
				
				if (strcmp(Name, "AngleKp") == 0)
				{
					AnglePID.Kp = atof(Value);
				}
				else if (strcmp(Name, "AngleKi") == 0)
				{
					AnglePID.Ki = atof(Value);
				}
				else if (strcmp(Name, "AngleKd") == 0)
				{
					AnglePID.Kd = atof(Value);
				}
				else if (strcmp(Name, "SpeedKp") == 0)
				{
					SpeedPID.Kp = atof(Value);
				}
				else if (strcmp(Name, "SpeedKi") == 0)
				{
					SpeedPID.Ki = atof(Value);
				}
				else if (strcmp(Name, "SpeedKd") == 0)
				{
					SpeedPID.Kd = atof(Value);
				}
				else if (strcmp(Name, "TurnKp") == 0)
				{
					TurnPID.Kp = atof(Value);
				}
				else if (strcmp(Name, "TurnKi") == 0)
				{
					TurnPID.Ki = atof(Value);
				}
				else if (strcmp(Name, "TurnKd") == 0)
				{
					TurnPID.Kd = atof(Value);
				}
				else if (strcmp(Name, "Offset") == 0)
				{
					AnglePID.OutOffset = atof(Value);
				}
				
			}
			else if (strcmp(Tag, "joystick") == 0)
			{
				int8_t LH = atoi(strtok(NULL, ","));
				int8_t LV = atoi(strtok(NULL, ","));
				int8_t RH = atoi(strtok(NULL, ","));
				int8_t RV = atoi(strtok(NULL, ","));	
				
				SpeedPID.Target = LV / 25.0;
				TurnPID.Target = RH / 25.0;
			}
			
			BlueSerial_RxFlag = 0;	
		}
		
		BlueSerial_Printf("[plot, %f, %f, %f]", AnglePID.ErrorInt,SpeedPID.ErrorInt, TurnPID.ErrorInt);
	}
}

void TIM1_UP_IRQHandler(void)
{//解决中断重叠的代码逻辑
	
	static uint16_t Count0, Count1;
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		Key_Tick();
		
		Count0 ++;
		if (Count0 >= 10)
		{
			Count0 = 0;
			
			MPU6050_GetData	(&AX, &AY, &AZ, &GX, &GY, &GZ);
	
			GY -= 25;
		
			AngleAcc = - atan2(AX, AZ) / 3.14159 * 180;
			AngleAcc += 2.5;
			AngleGyro = Angle + GY / 32768.0 * 2000 * 0.01;
		
			float Alpha = 0.01;
			
			Angle = AngleGyro + Alpha * (AngleAcc - AngleGyro);
			//Angle = Alpha * AngleAcc + (1 - Alpha) * AngleGyro;
		
			if (Angle > 50 || Angle < -50)
			{
				RunFlag = 0;
			}
			
			if (RunFlag)
			{
				AnglePID.Actual = Angle;
				PID_Update(&AnglePID);
				AvePWM = -AnglePID.Out;
				
				LeftPWM = AvePWM + DifPWM / 2;
				RightPWM = AvePWM - DifPWM / 2;				
				
				if (LeftPWM > 80) {LeftPWM = 80;} else if (LeftPWM < -80) {LeftPWM = -80;}
				if (RightPWM > 80) {RightPWM = 80;} else if (RightPWM < -80) {RightPWM = -80;}
				
				Motor_SetPWM(1, LeftPWM);
				Motor_SetPWM(2, RightPWM);	
			}
			else
			{
				Motor_SetPWM(1, 0);
				Motor_SetPWM(2, 0);
			}
		}
		
		Count1 ++;
		if (Count1 >= 50)
		{
			Count1 = 0;
			
			LeftSpeed = Encoder_Get(1) / 44.0 / 0.05 / 9.27666; 
			RightSpeed = Encoder_Get(2) / 44.0 / 0.05 / 9.27666; 
			
			AveSpeed = (LeftSpeed + RightSpeed) / 2.0;
			DifSpeed = LeftSpeed - RightSpeed;
					
			if (RunFlag)
			{
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target = SpeedPID.Out; 

				//采用与速度环相同的间隔，所以说直接写后面
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = TurnPID.Out;
				
			}
		}
		
		
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
			{
				TimerErrorFlag = 1;
				TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
			}
			TimerCount = TIM_GetCounter(TIM1);
	}
}
	 