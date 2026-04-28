# Key 按键模块

## 文件

- `Key.c/h`

## 按键定义

```c
KEY_ID_UP
KEY_ID_DOWN
KEY_ID_SET
```

当前实测 `UP` 为 `PC13`。

## 对外接口

```c
void Key_Init(void);
void Key_Update(void);
KeyId_t Key_GetPressed(void);
uint8_t Key_IsDown(KeyId_t key);
```

## 上层逻辑

应用层每轮调用 `Key_Update()`，用 `Key_GetPressed()` 获取短按事件，用 `Key_IsDown()` 做长按判断。

当前长按连发在 `App_Flow/test_chassis_control.c` 中实现：

- 连发间隔：`CHASSIS_TEST_KEY_REPEAT_MS = 180ms`
- 主菜单：长按切换选项。
- 设置菜单：长按切换选项。
- 数值编辑：长按连续加减目标速度或停车距离。
- 运行界面：长按连续加减目标速度。

`SET` 长按约 `1.2s` 用于停车后退出“已停止”页面并返回主菜单。
