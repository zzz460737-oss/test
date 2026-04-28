#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

typedef enum
{
    KEY_ID_NONE = 0,
    KEY_ID_UP = 1,
    KEY_ID_DOWN = 2,
    KEY_ID_SET = 3
} KeyId_t;

void Key_Init(void);
void Key_Update(void);
KeyId_t Key_GetPressed(void);
uint8_t Key_IsDown(KeyId_t key);

#define Key1_Press KEY_ID_UP
#define Key2_Press KEY_ID_DOWN

int key_getnum(void);
void Key_Contral(int keynum);

#endif

