#ifndef WS2812_H
#define WS2812_H
#include "main.h"
void ws2812_Show_Number(uint8_t red,uint8_t green,uint8_t blue);
void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b);
void ws2812_show_number_DMA(uint8_t red,uint8_t green,uint8_t blue);
#endif
