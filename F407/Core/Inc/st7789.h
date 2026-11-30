#ifndef __ST7789_H
#define __ST7789_H

#include "stm32f4xx_hal.h"

// ================= 引脚宏定义 (适配 F407 新板子) =================
// 屏幕控制引脚接在 GPIOD (PD9, PD10, PD11, PD12)
#define LCD_CTRL_PORT GPIOD
#define LCD_IRQ_PIN   GPIO_PIN_9  // 暂时作为背光或预留控制
#define LCD_CS_PIN    GPIO_PIN_10
#define LCD_DC_PIN    GPIO_PIN_11
#define LCD_RES_PIN   GPIO_PIN_12

// ================= 底层控制宏 =================
#define LCD_CS_Clr()  HAL_GPIO_WritePin(LCD_CTRL_PORT, LCD_CS_PIN, GPIO_PIN_RESET)
#define LCD_CS_Set()  HAL_GPIO_WritePin(LCD_CTRL_PORT, LCD_CS_PIN, GPIO_PIN_SET)

#define LCD_DC_Clr()  HAL_GPIO_WritePin(LCD_CTRL_PORT, LCD_DC_PIN, GPIO_PIN_RESET) // 命令模式
#define LCD_DC_Set()  HAL_GPIO_WritePin(LCD_CTRL_PORT, LCD_DC_PIN, GPIO_PIN_SET)   // 数据模式

#define LCD_RES_Clr() HAL_GPIO_WritePin(LCD_CTRL_PORT, LCD_RES_PIN, GPIO_PIN_RESET)
#define LCD_RES_Set() HAL_GPIO_WritePin(LCD_CTRL_PORT, LCD_RES_PIN, GPIO_PIN_SET)

// ================= 颜色宏定义 =================
#define WHITE       0xFFFF
#define BLACK       0x0000
#define BLUE        0x001F
#define RED         0xF800
#define MAGENTA     0xF81F
#define GREEN       0x07E0
#define CYAN        0x07FF
#define YELLOW      0xFFE0

// ================= 函数声明 =================
void LCD_Init(void);
void LCD_Fill(uint16_t color);
void LCD_Address_Set(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2);
void LCD_ShowChar(uint16_t x, uint16_t y, uint8_t num, uint16_t color, uint16_t bgcolor);
void LCD_ShowString_CN(uint16_t x, uint16_t y, char *str, uint16_t fc, uint16_t bc);

#endif
