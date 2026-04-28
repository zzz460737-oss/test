# 通用 OLED 显示模块

## 功能

本模块提供 SSD1306 显示接口，并在应用层支持局部刷新。它可以用于任意 128x64 OLED 菜单、数值显示和状态提示。

## 文件

- `ssd1306.c/h`：推荐给应用层调用的接口。
- `oeld.c`
- `oled.h`
- `oledfont.h`

## 依赖

- I2C 或模拟 I2C 发送函数。
- SSD1306 初始化命令。

## 当前工程适配

- OLED：SSD1306 128x64
- 总线：I2C1
- 显示布局：4 行，每行 16 像素高
- 中文字模：12x12
- ASCII：8x16

## 对外接口

```c
void SSD1306_Init(void);
void SSD1306_Clear(void);
void SSD1306_ClearRow16(uint8_t row);
void SSD1306_ClearArea16(uint8_t x, uint8_t row, uint8_t width);
void SSD1306_WriteText16(uint8_t x, uint8_t row, const char *str);
void SSD1306_WriteCN12(uint8_t x, uint8_t row, uint8_t index);
```

## 通用显示策略

底层只负责画点阵和清区域。是否局部刷新由应用层决定。

推荐做法：

- 固定标题只画一次。
- 数值逐字符比较，只刷新变化字符。
- 菜单项缓存选中状态，只刷新变化行或变化区域。
- 避免高频整屏清空，减少 I2C 占用。

## 新增中文字模步骤

1. 在 `ssd1306.c` 的 `s_cn12_font` 追加字模。
2. 在 `ssd1306.h` 增加下标宏。
3. 应用层通过 `SSD1306_WriteCN12()` 按下标显示。
