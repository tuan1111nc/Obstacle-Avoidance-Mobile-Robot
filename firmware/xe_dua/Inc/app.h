/**
 * @file    app.h
 * @brief   Điểm nối duy nhất giữa main.c (CubeMX sinh ra) và code của xe.
 *          Trong main.c chỉ cần gọi App_Init() trước while(1) và App_Loop() trong while(1).
 */
#ifndef APP_H
#define APP_H

void App_Init(void);
void App_Loop(void);

#endif
