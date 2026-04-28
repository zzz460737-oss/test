#include "oled.h"
#include "oledfont.h"
#include "i2c.h"
#include "stm32f1xx_hal.h"

static void OLED_I2C_WriteBuffer(uint8_t mem_addr, const uint8_t *data, uint8_t length)
{
    uint8_t buffer[17];

    if ((data == 0) || (length == 0U))
    {
        return;
    }

    while (length > 0U)
    {
        uint8_t chunk = (length > 16U) ? 16U : length;

        buffer[0] = mem_addr;
        for (uint8_t i = 0U; i < chunk; i++)
        {
            buffer[i + 1U] = data[i];
        }

        (void)HAL_I2C_Master_Transmit(&hi2c1, OLED0561_ADD, buffer,
                                      (uint16_t)(chunk + 1U), 100U);
        data += chunk;
        length -= chunk;
    }
}

void WriteCmd(unsigned char I2C_Command)
{
    OLED_I2C_WriteBuffer(COM, &I2C_Command, 1);
}

void WriteDat(unsigned char I2C_Data)
{
    OLED_I2C_WriteBuffer(DAT, &I2C_Data, 1);
}

void OLED_WriteData(const uint8_t *data, uint16_t len)
{
    while (len > 0U)
    {
        uint8_t chunk = (len > 16U) ? 16U : (uint8_t)len;

        OLED_I2C_WriteBuffer(DAT, data, chunk);
        data += chunk;
        len -= chunk;
    }
}

void OLED_Init(void)
{
    static const uint8_t init_cmds[] = {
        0xAE, 0x20, 0x10, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0xFF, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0xF0, 0xD9, 0x22, 0xDA, 0x12, 0xDB,
        0x20, 0x8D, 0x14, 0xAF
    };

    HAL_Delay(5);
    OLED_I2C_WriteBuffer(COM, init_cmds, sizeof(init_cmds));
}

void OLED_SetPos(unsigned char x, unsigned char y)
{
    uint8_t set_pos_cmds[3];

    set_pos_cmds[0] = (uint8_t)(0xB0 + y);
    set_pos_cmds[1] = (uint8_t)(((x & 0xF0U) >> 4) | 0x10U);
    set_pos_cmds[2] = (uint8_t)((x & 0x0FU) | 0x01U);
    OLED_I2C_WriteBuffer(COM, set_pos_cmds, 3);
}

void OLED_Fill(unsigned char fill_Data)
{
    unsigned char m,n;
    for(m=0;m<8;m++)
    {
        WriteCmd(0xb0+m);
        WriteCmd(0x00);
        WriteCmd(0x10);
        for(n=0;n<128;n++)
        {
            WriteDat(fill_Data);
        }
    }
}

void OLED_CLS(void)
{
    OLED_Fill(0x00);
}

void OLED_ON(void)
{
    WriteCmd(0X8D);
    WriteCmd(0X14);
    WriteCmd(0XAF);
}

void OLED_OFF(void)
{
    WriteCmd(0X8D);
    WriteCmd(0X10);
    WriteCmd(0XAE);
}

void OLED_ShowStr(unsigned char x, unsigned char y, unsigned char ch[], unsigned char TextSize)
{
    unsigned char c = 0,i = 0,j = 0;
    switch(TextSize)
    {
        case 1:
        {
            while(ch[j] != '\0')
            {
                c = ch[j] - 32;
                if(x > 126)
                {
                    x = 0;
                    y++;
                }
                OLED_SetPos(x,y);
                for(i=0;i<6;i++)
                    WriteDat(F6x8[c][i]);
                x += 6;
                j++;
            }
        }break;
        case 2:
        {
            while(ch[j] != '\0')
            {
                c = ch[j] - 32;
                if(x > 120)
                {
                    x = 0;
                    y++;
                }
                OLED_SetPos(x,y);
                for(i=0;i<8;i++)
                    WriteDat(F8X16[c*16+i]);
                OLED_SetPos(x,y+1);
                for(i=0;i<8;i++)
                    WriteDat(F8X16[c*16+i+8]);
                x += 8;
                j++;
            }
        }break;
    }
}

void OLED_ShowCN(unsigned char x, unsigned char y, unsigned char N)
{
    unsigned char wm=0;
    unsigned int  adder=32*N;
    OLED_SetPos(x , y);
    for(wm = 0;wm < 16;wm++)
    {
        WriteDat(F16x16[adder]);
        adder += 1;
    }
    OLED_SetPos(x,y + 1);
    for(wm = 0;wm < 16;wm++)
    {
        WriteDat(F16x16[adder]);
        adder += 1;
    }
}

void OLED_DrawBMP(unsigned char x0,unsigned char y0,unsigned char x1,unsigned char y1,unsigned char BMP[])
{
    unsigned int j=0;
    unsigned char x,y;

    if(y1%8==0)
        y = y1/8;
    else
        y = y1/8 + 1;
    for(y=y0;y<y1;y++)
    {
        OLED_SetPos(x0,y);
        for(x=x0;x<x1;x++)
        {
            WriteDat(BMP[j++]);
        }
    }
}

void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 Char_Size)
{
    unsigned char c=0,i=0;
    uint8_t char_data[8];
    c=chr-' ';
    if(x>128-1){x=0;y=y+2;}
    if(Char_Size ==16)
    {
        OLED_SetPos(x,y);
        for(i=0;i<8;i++)
        {
            char_data[i] = F8X16[c*16+i];
        }
        OLED_I2C_WriteBuffer(DAT, char_data, 8);
        OLED_SetPos(x,y+1);
        for(i=0;i<8;i++)
        {
            char_data[i] = F8X16[c*16+i+8];
        }
        OLED_I2C_WriteBuffer(DAT, char_data, 8);
    }
    else
    {
        OLED_SetPos(x,y);
        for(i=0;i<6;i++)
        {
            char_data[i] = F6x8[c][i];
        }
        OLED_I2C_WriteBuffer(DAT, char_data, 6);
    }
}

u32 oled_pow(u8 m,u8 n)
{
    u32 result=1;
    while(n--)result*=m;
    return result;
}

void OLED_ShowNum(u8 x,u8 y,u32 num,u8 len,u8 size2)
{
    u8 t,temp;
    u8 enshow=0;
    for(t=0;t<len;t++)
    {
        temp=(num/oled_pow(10,len-t-1))%10;
        if(enshow==0&&t<(len-1))
        {
            if(temp==0)
            {
                OLED_ShowChar(x+(size2/2)*t,y,' ',size2);
                continue;
            }else enshow=1;
        }
        OLED_ShowChar(x+(size2/2)*t,y,temp+'0',size2);
    }
}
