#include "Headfile.h"

float Value[3] = {1.0f, 1.0f, 1.0f};  // Kp, Ki, Kd


void Vofa_Update(void) 
{
    if (Usart_GetRxFlag()) 
    {
        uint8_t index = Get_id_Flag();  // 1=Kp, 2=Ki, 3=Kd
        if (index >= 1 && index <= 3)   
        {
            float new_val = RxPacket_Data_Handle();
            Value[index - 1] = new_val;  
        }
    }
}

float Vofa_Return(int Choose) 
{
    if (Choose >= 0 && Choose <= 3)  // 边界保护
    {
        return Value[Choose];
    }
    return 0.0f;  // 错误处理
}


void Vofa_Send(int Enable)
{
    if(Enable)
    {
        Printf("%.3f,%.3f,%.3f\n", Value[0], Value[1], Value[2]);
        Delay_ms(2);
    }
}

void Vofa_Adjust(float *Value_Change,int Choose,int test)
{
        Vofa_Update();
        Delay_ms(1);
        *Value_Change= 10 * Vofa_Return(Choose);
        if(test == ON )
        {
            if(test != OFF)Printf("%.3f\n",Value[Choose]);
        }
}
