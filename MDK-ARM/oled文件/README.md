# OLED 显示模块说明

## 驱动地址

本模块按 SSD1306 128x64 I2C OLED 编写，使用 `hi2c1`。

- 7 位 I2C 地址：`0x3C`
- STM32 HAL 写入用 8 位地址：`0x78`
- 命令控制字节：`0x00`
- 数据控制字节：`0x40`

代码里对应宏在 `oled.h`：

```c
#define OLED_I2C_ADDRESS_8BIT  0x78U
#define OLED_I2C_ADDRESS_7BIT  0x3CU
#define OLED_CMD_CONTROL       0x00U
#define OLED_DATA_CONTROL      0x40U
```

使用前需要保证工程里已经初始化 `I2C1`，并且存在 `i2c.h` / `hi2c1`。

## 中文显示规则

当前中文使用 12x12 点阵，只打包了当前界面需要的 8 个字：

```text
档 位 理 论 实 际 电 压
```

字库在 `oled_font.h` 的 `OLED_FONT_CN12` 中，索引顺序为：

```c
OLED_CN_DANG = 0,  // 档
OLED_CN_WEI,       // 位
OLED_CN_LI,        // 理
OLED_CN_LUN,       // 论
OLED_CN_SHI,       // 实
OLED_CN_JI,        // 际
OLED_CN_DIAN,      // 电
OLED_CN_YA         // 压
```

每个中文字符占 `24` 字节：`12` 行，每行 `2` 字节。点阵解释规则：

- 取模尺寸：`12x12`
- 数据顺序：逐行存储
- 每行高位在前
- 每行只使用前 12 个 bit
- 显示时转换为 SSD1306 页格式：第 0-7 行写第一页，第 8-11 行写下一页

新增中文时，按同样规则追加到 `OLED_FONT_CN12`，再在枚举里加对应索引即可。
