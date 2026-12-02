/**
 * @file    obstacle_avoid.h
 * @brief   LỚP 2 – Né vật KHÔNG cần biết trước toạ độ (C thuần, không HAL).
 *
 *  1. Phát hiện: số đo ToF NGẮN HƠN HẲN khoảng cách bản đồ dự đoán -> có vật lạ
 *     -> đánh dấu điểm chạm lên lưới ô 2 cm phủ vùng x >= 0.90 m (ô 3 cuối, ô 4, ô 5).
 *  2. Kiểm tra: đường sắp đi có chạm ô bị đánh dấu không.
 *  3. Lập lại đường: A* trên lưới (17 vật tĩnh + vật đã phát hiện), rút gọn
 *     thành vài waypoint, đích = qua vạch đích. Hàm nặng -> chạy ở vòng lặp chính.
 */
#ifndef OBSTACLE_AVOID_H
#define OBSTACLE_AVOID_H

#include <stdint.h>
#include <stdbool.h>
#include "map_data.h"

#define OA_MAX_WP   14              /* số waypoint tối đa của đường lập lại */

void    OA_Reset(void);
/* STUCK tự thử lại: giảm một nửa điểm mọi ô thay vì xoá sạch. Vật thấy nhiều lần (vật thật) còn lại,
 * ô ít điểm (thường là vật ảo) mất; ToF nhìn lại sẽ cộng tiếp cho vật thật. */
void    OA_Decay(void);
/* Chép tâm các ô có vật (m) ra out, tối đa max ô. Trả về số ô. Gọi từ main loop thì tắt ngắt khi gọi. */
uint8_t OA_GetOccupied(Point2D_t *out, uint8_t max);

/* Ghi nhận một điểm chạm của vật lạ (toạ độ bản đồ, m), trọng số w (1 = một mẫu).
 * Trả true nếu vừa có thêm một ô "chắc chắn có vật". */
bool    OA_AddHit(float x, float y, uint8_t w);

/* Một số đo ToF thấy MẶT vật: tia từ (ox,oy) hướng (ca,sa), mặt cách z (m). Đánh dấu mặt + phần sau mặt
 * (vật dày 10 cm) và, nếu OA_SINGLE_LOCK, chốt / chỉnh khối 10x10 duy nhất. Trả true nếu có thêm ô vật. */
bool    OA_AddFace(float ox, float oy, float ca, float sa, float z, bool confirmed);

/* Đã chốt vật chưa; nếu rồi trả tâm khối (m) */
bool    OA_Locked(float *x, float *y);

/* Điểm (x,y) có thể là vật lạ thật không (trong ô 4/5, ngoài chữ U, không sát vật tĩnh). */
bool    OA_Accepts(float x, float y);

/* Tia ToF từ (ox,oy) theo góc ang đi xuyên tới khoảng cách dist (m) mà không chạm gì:
 * trừ 1 điểm cho mỗi ô nó đi qua (xoá dần vật ảo). */
void    OA_ClearRay(float ox, float oy, float ang, float dist);

/* Đường gấp khúc (px,py) -> pts[0] -> ... -> pts[n-1] trong phạm vi 'lookahead' (m)
 * có đi quá gần ô có vật không. */
bool    OA_PathBlocked(float px, float py, const Point2D_t *pts, uint8_t n, float lookahead);
/* Như trên nhưng đòi thêm 'extra' (m) khoảng hở tới ô vật (dùng khi CHỌN tuyến cố định:
 * ô vật trên lưới có thể lệch vài cm so với vật thật do chùm ToF rộng). */
bool    OA_PathBlockedMargin(float px, float py, const Point2D_t *pts, uint8_t n, float lookahead, float extra);

/* Lập đường từ (sx,sy) tới qua vạch đích. extra = hộp vật ngẫu nhiên đã biết (có thể NULL).
 * out[0] = (sx,sy). Trả false nếu không tìm được đường. Mất ~50–150 ms trên STM32. */
bool    OA_Plan(float sx, float sy, const Box2D_t *extra, Point2D_t *out, uint8_t max_out, uint8_t *n_out);

/* Điểm có nằm trong vùng lưới lập đường không */
bool    OA_InRegion(float x, float y);

/* Có ô vật lạ nào cách hộp b nhỏ hơn margin không (xác nhận R_k bằng số đo thật) */
bool    OA_HitsNearBox(const Box2D_t *b, float margin);

uint8_t OA_NumOccupied(void);
uint8_t OA_PendingEstimates(void);   /* 30/11: số ước lượng tâm vật đang chờ (chưa chốt); 0 khi đã chốt */
/* Khoảng cách (m) từ (x, y) tới ô có vật lạ gần nhất; 9 nếu chưa có ô nào */
float OA_DistOccupied(float x, float y);

#endif
