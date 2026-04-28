#ifndef __HCSR04_H
#define __HCSR04_H

#define HCSR04_DISTANCE_DIVISOR 58.0f

void HCSR04_Init(void);
float HCSR04_ReadDistance(void);

#endif
