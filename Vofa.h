#ifndef __VOFA_H
#define __VOFA_H

#define ON  1
#define OFF 0

void  Vofa_Update(void);
void  Vofa_Send(int Choose);
float Vofa_Return(int Choose);
void  Vofa_Adjust(float *Value_Change,int Choose,int test);

#endif
