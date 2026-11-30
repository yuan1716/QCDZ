#include "st7789.h"
#include "font.h" // 必须包含你的字库文件

extern SPI_HandleTypeDef hspi3; // 使用 F407 新板子配置的 SPI3

// ================= 底层 SPI 发送 =================
static void LCD_Write_Cmd(uint8_t cmd)
{
    LCD_DC_Clr();
    LCD_CS_Clr();
    HAL_SPI_Transmit(&hspi3, &cmd, 1, 100);
    LCD_CS_Set();
}

static void LCD_Write_Data(uint8_t data)
{
    LCD_DC_Set();
    LCD_CS_Clr();
    HAL_SPI_Transmit(&hspi3, &data, 1, 100);
    LCD_CS_Set();
}

// ================= 屏幕复位与坐标设置 =================
static void LCD_Hardware_Reset(void)
{
    LCD_RES_Clr();
    HAL_Delay(50); // 注意：这里使用了 HAL_Delay。如果放在任务里调用，建议在外部套用 osDelay
    LCD_RES_Set();
    HAL_Delay(50);
}

void LCD_Address_Set(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
    LCD_Write_Cmd(0x2a);
    LCD_Write_Data(x1 >> 8);
    LCD_Write_Data(x1);
    LCD_Write_Data(x2 >> 8);
    LCD_Write_Data(x2);
    
    LCD_Write_Cmd(0x2b);
    LCD_Write_Data(y1 >> 8);
    LCD_Write_Data(y1);
    LCD_Write_Data(y2 >> 8);
    LCD_Write_Data(y2);
    
    LCD_Write_Cmd(0x2c);
}

// ================= 屏幕全屏填充 =================
void LCD_Fill(uint16_t color)
{
    uint16_t i, j;
    LCD_Address_Set(0, 0, 240 - 1, 320 - 1);
    for(i = 0; i < 320; i++)
    {
        for(j = 0; j < 240; j++)
        {
            LCD_Write_Data(color >> 8);
            LCD_Write_Data(color);
        }
    }
}

// ================= 屏幕初始化序列 =================
void LCD_Init(void)
{
    LCD_Hardware_Reset();
    LCD_Write_Cmd(0x11);
    HAL_Delay(120);

    // 设置扫描方向 (如果画面反了，可以把 0xC0 改为 0x00 或 0x70 试试)
    LCD_Write_Cmd(0x36);
    LCD_Write_Data(0xC0);

    LCD_Write_Cmd(0x3A);
    LCD_Write_Data(0x05);
    
    LCD_Write_Cmd(0x21); // 开启反色 (ST7789 必须开，否则颜色会相反)
    LCD_Write_Cmd(0x29); // 开启显示
}

// ================= ASCII 字符显示 =================
// 借用你旧代码里原封不动的 asc2_1608 数组逻辑 (由于篇幅限制，这里直接引用外部或在顶部包含即可)
extern const unsigned char asc2_1608[95][16]; 

void LCD_ShowChar(uint16_t x, uint16_t y, uint8_t num, uint16_t color, uint16_t bgcolor)
{
    uint8_t temp, pos, t;
    if(num < ' ' || num > '~') return;
    num = num - ' ';
    
    LCD_Address_Set(x, y, x + 8 - 1, y + 16 - 1);
    for(pos = 0; pos < 16; pos++)
    {
        temp = asc2_1608[num][pos];
        for(t = 0; t < 8; t++)
        {
            if(temp & 0x80) {
                LCD_Write_Data(color >> 8);
                LCD_Write_Data(color);
            } else {
                LCD_Write_Data(bgcolor >> 8);
                LCD_Write_Data(bgcolor);
            }
            temp <<= 1;
        }
    }
}

// ================= 左右半脑中文汉字显示 =================
static void LCD_ShowChinese_Simple(uint16_t x, uint16_t y, uint8_t *cn, uint16_t fc, uint16_t bc)
{
    int idx = -1;
    // 匹配汉字 GB2312 编码
    if (cn[0] == 0xCE && cn[1] == 0xC2) idx = 0; // 温
    else if (cn[0] == 0xB6 && cn[1] == 0xC8) idx = 1; // 度
    else if (cn[0] == 0xCA && cn[1] == 0xAA) idx = 2; // 湿
    else if (cn[0] == 0xC6 && cn[1] == 0xF8) idx = 3; // 气
    else if (cn[0] == 0xB4 && cn[1] == 0xA9) idx = 4; // 穿
    else if (cn[0] == 0xB6 && cn[1] == 0xCC) idx = 5; // 短
    else if (cn[0] == 0xD0 && cn[1] == 0xE4) idx = 6; // 袖
    else if (cn[0] == 0xCD && cn[1] == 0xE2) idx = 7; // 外
    else if (cn[0] == 0xCC && cn[1] == 0xD7) idx = 8; // 套
    else if (cn[0] == 0xD2 && cn[1] == 0xCB) idx = 9; // 宜

    if (idx == -1) return;

    // 画左半边 (8x16)
    LCD_Address_Set(x, y, x + 8 - 1, y + 16 - 1);
    for (int i = 0; i < 16; i++) {
        uint8_t temp = GB2312_16x16[idx][i * 2];
        for (int j = 0; j < 8; j++) {
            if (temp & 0x80) { LCD_Write_Data(fc >> 8); LCD_Write_Data(fc); }
            else { LCD_Write_Data(bc >> 8); LCD_Write_Data(bc); }
            temp <<= 1;
        }
    }

    // 画右半边 (8x16)
    LCD_Address_Set(x + 8, y, x + 16 - 1, y + 16 - 1);
    for (int i = 0; i < 16; i++) {
        uint8_t temp = GB2312_16x16[idx][i * 2 + 1];
        for (int j = 0; j < 8; j++) {
            if (temp & 0x80) { LCD_Write_Data(fc >> 8); LCD_Write_Data(fc); }
            else { LCD_Write_Data(bc >> 8); LCD_Write_Data(bc); }
            temp <<= 1;
        }
    }
}

// ================= 中英文混合字符串输出 =================
void LCD_ShowString_CN(uint16_t x, uint16_t y, char *str, uint16_t fc, uint16_t bc)
{
    while (*str != '\0') {
        if (x > (240 - 16)) break;

        if ((uint8_t)*str <= 0x7F) {
            LCD_ShowChar(x, y, *str, fc, bc);
            str += 1;
            x += 8;
        } else {
            LCD_ShowChinese_Simple(x, y, (uint8_t*)str, fc, bc);
            str += 2;
            x += 16;
        }
    }
}
