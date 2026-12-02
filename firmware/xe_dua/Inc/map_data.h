/**
 * @file    map_data.h
 * @brief   Bản đồ sân, tuyến đường, vạch chia phần, vị trí lắp ToF.
 *          Hệ toạ độ: gốc = góc dưới-trái sân, x sang phải, y lên trên, đơn vị mét,
 *          góc tính từ trục +x, ngược chiều kim đồng hồ.
 */
#ifndef MAP_DATA_H
#define MAP_DATA_H

#include <stdint.h>

#define NUM_TOF             5
#define NUM_RANDOM_POS      4
#define MAX_BRANCH_LEN      10
#define NUM_CORRIDORS       5           /* 5 tuyen co dinh G, B, R, Y, X (29/11 them X) (field.json -> corridors_cm; plan_routes.py CORRIDOR_NAMES) */
#define MAX_CORRIDOR_LEN    8
#define ROUTE_ASTAR         NUM_CORRIDORS   /* route_id cua duong A* (sau cac tuyen co dinh) */

typedef struct { float x_min, y_min, x_max, y_max; } Box2D_t;
typedef struct { float x, y; } Point2D_t;
typedef struct { float x, y, theta; } Pose2D_t;

/* Vạch chia phần: đoạn thẳng a-b, (nx, ny) = vector đơn vị chỉ CHIỀU ĐI TỚI.
 * Xe "đã qua" vạch khi đuôi xe nằm ở phía dương của (nx, ny). */
typedef struct { Point2D_t a, b; float nx, ny; } SectionLine_t;

/* Vị trí lắp ToF trong hệ thân xe: gốc = tâm trục bánh, x tới trước, y sang trái. */
typedef struct { float lx, ly, alpha; } TofMount_t;

extern const Box2D_t       MAP_STATIC_OBS[];
extern const uint8_t       MAP_NUM_STATIC;
extern const Box2D_t       MAP_RANDOM_OBS[NUM_RANDOM_POS];

extern const Pose2D_t      START_POSE;
extern const Point2D_t     ROUTE_COMMON[];
extern const uint8_t       ROUTE_COMMON_LEN;
extern const Point2D_t     ROUTE_BRANCH[NUM_RANDOM_POS][MAX_BRANCH_LEN];
extern const uint8_t       ROUTE_BRANCH_LEN[NUM_RANDOM_POS];

/* 4 tuyến cố định từ điểm trước Q về đích (thứ tự ưu tiên G, B, R, Y). */
extern const Point2D_t     CORRIDOR[NUM_CORRIDORS][MAX_CORRIDOR_LEN];
extern const uint8_t       CORRIDOR_LEN[NUM_CORRIDORS];

extern const float         Q_SCAN_HEADINGS[];
extern const uint8_t       Q_NUM_SCANS;

extern const SectionLine_t SECTION_LINES[];
extern const uint8_t       NUM_SECTION_LINES;   /* vạch cuối cùng = vạch ĐÍCH */

extern const TofMount_t    TOF_MOUNT[NUM_TOF];

#endif /* MAP_DATA_H */
