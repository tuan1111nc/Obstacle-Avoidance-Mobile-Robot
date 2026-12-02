#ifndef BRINGUP_H
#define BRINGUP_H

/* Chế độ test phần cứng: GIỮ nút START khi bật nguồn/reset để vào.
 * DIP = 00: nút, công tắc, LED      DIP = 01: IR + encoder (đo CPR)
 * DIP = 10: gyro + 5 ToF            DIP = 11: motor (nhấn START, NHẤC XE LÊN trước) */
void Bringup_Init(void);
void Bringup_Loop(void);

#endif
