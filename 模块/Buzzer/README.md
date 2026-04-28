# Buzzer 蜂鸣器模块

## 文件

- `buzzer.c/h`

## 对外接口

```c
void Buzzer_Init(void);
void Buzzer_On(void);
void Buzzer_Off(void);
void Buzzer_Update(void);
```

## 应用逻辑

避障停车后蜂鸣器打开，OLED 显示“已停止”。

长按 `SET` 约 `1.2s` 后：

- 关闭蜂鸣器。
- 清除停车锁存。
- 返回 `选择模式` 主菜单。
