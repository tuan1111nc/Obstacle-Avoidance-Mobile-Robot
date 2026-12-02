/**
 * @file    robot_config.h
 * @brief   TẤT CẢ thông số có thể chỉnh của xe nằm ở đây.
 *
 * Ký hiệu trong chú thích:
 *   [ĐO]   = giá trị giả định, BẮT BUỘC đo lại trên xe/sân thật.
 *   [CHỈNH] = hệ số điều khiển, chỉnh dần khi chạy thử.
 */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#define PI_F            3.14159265f
#define DEG2RAD(d)      ((d) * (PI_F / 180.0f))

/* ======================= 1. HÌNH HỌC & CƠ KHÍ ======================= */
#define WHEEL_RADIUS_M      0.01733f    /* [DO] day 1 m x3: (3735+3767, 3743+3710, 3769+3728)/2 -> TB 3742 xung -> R = 407.5 / (2*pi*3742) */
#define WHEEL_BASE_M        0.0792f     /* [DO] test 4 phim b (motor + gyro), 4 lan: 79.3 79.1 79.2 79.1 mm */
#define ENCODER_CPR         407.5f      /* [DO] test 3: 10 vong -> trai 4077, phai 4074 xung (dem 4x) trung binh /10.
                                          N20: 7 xung x 4 x tỉ số truyền. Quay tay 10 vòng
                                          bằng bài test bring-up DIP=01 rồi chia 10.        */
#define METERS_PER_TICK     ((2.0f * PI_F * WHEEL_RADIUS_M) / ENCODER_CPR)

#define AXLE_TO_NOSE_M      0.055f      /* [DO] PCB: truc (y=84.4) -> dinh mui 53.7 mm + ToF nho ra */
#ifndef FINISH_MARGIN_M
#define FINISH_MARGIN_M     0.070f      /* 27/11: duoi xe phai qua vach dich y=0 them 7 cm (be rong bang dinh + sai so odometry).
                                         * [CHUA DO] be rong bang dinh vach dich: neu do duoc thi = be rong + 2 cm */
#endif
#define FINISH_V            0.30f       /* m/s doan di them qua vach dich sau diem cuoi tuyen */
#define AXLE_TO_TAIL_M      0.040f    /* [DO] PCB: truc -> mep sau 36.3 mm + ToF hong nho ra */

/* Dấu: đẩy xe TIẾN bằng tay, encoder phải TĂNG. Sai thì đổi +1 thành -1. */
#define ENC_LEFT_SIGN       (+1)
#define ENC_RIGHT_SIGN      (-1)   // test 3: quay tien ra -4074 -> doi dau
/* Dấu: lệnh PWM dương phải làm bánh quay TIẾN. Sai thì đổi dấu. */
#define MOTOR_LEFT_SIGN     (-1)   // do test 4: phim 1 (trai tien) lam banh trai lui
#define MOTOR_RIGHT_SIGN    (-1)   // test 4 (build trai=-1, phai=+1): phim 5 xoay, 6 lui -> banh phai nguoc

/* ======================= 2. GYRO (MPU6050) ======================= */
#define GYRO_SIGN           (+1)        /* Xe quay NGƯỢC chiều kim đồng hồ (nhìn từ trên) phải ra dương */
#define GYRO_SCALE          1.0f        /* [ĐO] xoay 10 vòng: GYRO_SCALE = 3600 / góc đo được (độ) */
#define GYRO_CAL_MIN_MS     500u        /* Thời gian đứng yên tối thiểu để có bias dùng được   */
#define BTN_DEBOUNCE_MS     30u         /* START: giu it nhat 30 ms moi tinh la 1 lan bam (chong doi) */
#define BRINGUP_HOLD_MS     1000u       /* 28/11: giữ START liên tục 1 s ngay lúc khởi động mới vào bring-up (test phần cứng) */
#define BTN_LONG_MS         3000u       /* START: giu >= 3 s = huy luot, ve cho (3 s de khong lo tay khi bam cho chay tiep) */
#ifndef START_CAL_MS
#define START_CAL_MS        1000u       /* 28/11: sau START_ARM_MS, đo bias gyro 1 s (chỉ đếm lúc xe đứng yên) rồi mới chạy */
#endif
#define START_ARM_MS        400u       /* bam xong cho 0.4 s (D5 nhay nhanh) de tay roi khoi xe roi moi chay */
#define GYRO_CAL_AVG_MS     2000u       /* Trung bình cộng trong 2 s đầu, sau đó lọc mũ          */
#define GYRO_CAL_TAU_S      3.0f        /* Hằng số thời gian lọc mũ của bias khi đứng chờ       */
#define GYRO_STILL_RAD_S    0.10f       /* Mẫu lệch bias quá mức này coi là xe đang bị chạm, bỏ */

/* ======================= 3. PWM & BỘ ĐIỀU KHIỂN BÁNH XE ======================= */
#define PWM_ARR             4199        /* Phải khớp Counter Period của TIM3 trong CubeMX */
#define PWM_MAX_DUTY        3050        /* Giới hạn 70 % để bảo vệ motor N20 / pin */

#define VEL_WINDOW_MS       10          /* Cửa sổ tính vận tốc (ms), tối đa 32 */
#define VEL_LPF_ALPHA       0.5f        /* Lọc thông thấp thêm cho vận tốc (0 = không lọc) */

#define WHEEL_KFF           3100.0f     /* [DO] test 4 phim k (banh treo, R=17.33 mm): 3110 PWM moi m/s; tren san PI bu them */
#define WHEEL_KP            3000.0f     /* [CHỈNH] PWM / (m/s) */
#define WHEEL_KI            20000.0f    /* [CHỈNH] PWM / m  (tích phân sai số vận tốc) */
#define WHEEL_I_MAX         1200.0f     /* Chặn tích phân (anti-windup), đơn vị PWM */
#define WHEEL_DEADZONE      290.0f      /* [DO] test 4 phim d: trai 280/220, phai 260/200 -> lon nhat 280 + 10 */
#define WHEEL_VREF_ZERO     0.002f      /* |v_ref| nhỏ hơn -> coi như dừng, PWM = 0 (phanh) */

/* ======================= 4. DẪN ĐƯỜNG (MOTION) ======================= */
#define V_MAX               0.70f       /* [CHỈNH] m/s tốc độ tối đa khi đi thẳng */
#define V_SET_MIN           0.10f       /* m/s: giới hạn khi đặt tốc độ qua Bluetooth (lệnh V..) lúc đang chờ */
#define V_SET_MAX           0.80f       /* m/s: trần lệnh BT (V.., C.., N..). 28/11: 0.80 (V_FAST tuyến chung); ô 4/5 vẫn nên N30. Chưa thử trên xe quá 0.21: tăng dần, đo odometry DIP bit1 */
#define V_MIN               0.04f       /* m/s tốc độ tối thiểu khi gần waypoint */
#ifndef A_DEC
#define A_DEC            1.2f       /* 28/11: 0.35 -> 1.2 (bo nhanh, chua thu tren xe) | cu: m/s^2 gia tốc hãm khi tới waypoint */
#endif
#ifndef V_ACC
#define V_ACC            1.2f       /* 28/11: 0.80 -> 1.2 | cu: m/s^2 giới hạn tăng tốc (chống trượt bánh) */
#endif
#ifndef W_ACC
#define W_ACC               10.0f       /* rad/s^2 giới hạn tăng tốc góc */
#endif
#define K_Y                 6.0f        /* [CHỈNH] hệ số kéo về đường (1/m), dùng nguyên ở tốc độ <= K_Y_V_REF */
#define K_Y_V_REF           0.20f       /* m/s: đi nhanh hơn thì K_Y giảm theo K_Y*K_Y_V_REF/v (giữ v*K_Y = 1.2/s).
                                         * 27/11 xe thật 0.6 m/s: võng ±5 cm trên G (v*K_Y = 3.6/s gần bằng K_H = 5/s) */
#define HEAD_V_FULL_DEG     8.0f        /* lệch hướng <= 8 độ: được chạy hết tốc độ */
#define HEAD_V_SLOW_DEG     25.0f       /* lệch hướng >= 25 độ: chỉ chạy V_TURN (chưa quay xong thì chưa tăng tốc lại) */
#define V_TURN              0.15f       /* m/s khi còn lệch hướng nhiều (ra khỏi góc) */
#ifndef K_H
#define K_H                 5.0f        /* [CHỈNH] hệ số bám hướng (1/s) */
#endif
#define K_ROT               4.5f        /* [CHỈNH] hệ số xoay tại chỗ (1/s) */
#ifndef W_MAX
#define W_MAX               2.5f        /* rad/s */
#endif
#define W_MIN_ROT           0.7f        /* [CHỈNH] rad/s tối thiểu khi xoay để thắng ma sát */
#define ROT_TOL_RAD         DEG2RAD(1.5f)
#define ROT_HOLD_STEPS      10          /* số chu kỳ 5 ms liên tiếp nằm trong dung sai (= 50 ms) */
#define ROT_TIMEOUT_MS      6000u       /* xoay tại chỗ quá 6 s chưa tới hướng (gyro chết/đứng số) -> dừng, vào STUCK */
#define GYRO_CHECK_RAD      DEG2RAD(60.0f) /* đang xoay: encoder thấy quay > 60 độ mà gyro < 1/3 -> nghi gyro đứng số, dừng */
#define GYRO_FAIL_MS        20u         /* app.c: không đọc được gyro liên tục 20 ms -> báo gyro_fail, xe dừng */
#define WP_REACHED_M        0.005f      /* còn <= 5 mm thì coi như tới waypoint */

/* Bo góc: không dừng/xoay tại chỗ ở waypoint, cắt góc nhưng lệch khỏi đỉnh góc <= CORNER_CUT_M. */
#define CORNER_EVERYWHERE   1           /* 1 = bo góc mọi tuyến (cả ô 4/5), 0 = chỉ tuyến chung */
#define CORNER_ENABLE       1           /* bo góc CHỈ trên tuyến chung (ô 1-3). Ô 4/5 vẫn dừng-nhìn-xoay. Bản cũ bo cả ô 4/5: 10 lần chạm vật/669, tắt 4 */
#define ROT_SKIP_RAD        DEG2RAD(25.0f) /* tuyến chung: lệch hướng < 25 độ thì vừa đi vừa quay (không đứng xoay lúc xuất phát) */
#ifndef CORNER_FF
#define CORNER_FF           1           /* 28/11: cung bo góc có omega tiến sẵn (v/R) + bám hướng theo cung. 0 = như cũ (chỉ phản hồi) */
#endif
#ifndef ROT_SKIP_FAR_RAD
#define ROT_SKIP_FAR_RAD    DEG2RAD(60.0f) /* 30/11: đổi tuyến khi xe còn cách tâm vật đã chốt > ROT_SKIP_FAR_DIST: lệch < 60 độ thì vừa đi vừa quay */
#endif
#ifndef ROT_SKIP_FAR_DIST
#define ROT_SKIP_FAR_DIST   0.30f
#endif
#ifndef V_SUSPECT
#define V_SUSPECT           0.45f       /* 30/11: tuyến chung (x > 0.6) có điểm chạm vật chưa chốt -> chậm để chốt từ xa. 0 = tắt */
#endif
#ifndef ROT_SKIP_BRANCH_RAD
#define ROT_SKIP_BRANCH_RAD 0.0f        /* 28/11: sau lập đường, lệch hướng < giá trị này thì vừa đi vừa quay thay vì đứng xoay. TẮT (0): mô phỏng 25 độ nhanh hơn 0,44 s nhưng lỗi 7 -> 25, 40 độ lỗi 58 */
#endif
#ifndef CORNER_CUT_M
#define CORNER_CUT_M           0.025f       /* 28/11: 0.015 -> 0.025 | cu: [CHỈNH] cho phép cắt góc tối đa 1.5 cm (tuyến chừa >= ~4.5 cm giữa thân xe và khối) */
#endif
#ifndef CORNER_T_MAX_M
#define CORNER_T_MAX_M            0.16f       /* 28/11: 0.10 -> 0.16 | cu: bắt đầu bo sớm nhất 10 cm trước đỉnh góc */
#endif
#define CORNER_MAX_TURN     DEG2RAD(100.0f) /* góc rẽ lớn hơn vẫn dừng và xoay tại chỗ như cũ */
#ifndef CORNER_W_RAD_S
#define CORNER_W_RAD_S            3.0f       /* 28/11: 1.8 -> 3.0 | cu: [CHỈNH] tốc độ góc khi vào góc -> v_góc = W * bán kính cung */
#endif
#ifndef V_SEARCH
#define V_SEARCH            0.30f       /* 29/11: ô 4/5 khi chưa chốt vật chạy tối đa tốc độ này; đã chốt vật thì chạy V_MAX/lệnh N. 0 = tắt */
#endif
#ifndef Q_APPROACH_V
#define Q_APPROACH_V        0.30f       /* 28/11: đoạn P -> Q chạy tối đa tốc độ này (vào góc Q chậm, ra khỏi góc đã thẳng). 0 = tắt */
#endif
#ifndef Q_EXIT_V
#define Q_EXIT_V            0.30f       /* 28/11: ngay sau góc Q, trong Q_EXIT_DIST đầu tiên chạy tối đa tốc độ này để xe thẳng hướng rồi mới tăng tốc */
#endif
#ifndef Q_EXIT_DIST
#define Q_EXIT_DIST         0.25f       /* m tính từ Q xuống. 0 = tắt */
#endif
#define V_FAST              0.80f       /* [CHỈNH] (28/11: 0.60 -> 0.80, CHƯA thử trên xe) m/s trên tuyến chung đã biết trước (trừ đoạn cuối vào Q); các đoạn khác dùng V_MAX */

/* ======================= 5. EKF ======================= */
#ifndef EKF_ENABLE_TOF
#define EKF_ENABLE_TOF      1           /* 1 = ToF sua vi tri (TOF_MOUNT da do tu PCB). Neu telemetry rej >> acc thi dat 0 */
#endif
#define EKF_ALPHA_S         0.03f       /* nhiễu quãng đường: sigma = 3 % quãng đi */
#define EKF_ALPHA_TH        0.02f       /* nhiễu góc: sigma = 2 % góc quay */
#define EKF_Q_XY0           1.0e-8f     /* nhiễu nền x,y mỗi bước 5 ms (m^2) */
#define EKF_Q_TH0           2.5e-9f     /* nhiễu nền theta mỗi bước 5 ms (rad^2) */
#define EKF_P0_XY           1.0e-4f     /* phương sai ban đầu x,y (1 cm)^2 */
#define EKF_P0_TH           3.0e-4f     /* phương sai ban đầu theta (~1 độ)^2 */

/* [DO] Sai so rieng tung ToF (met) = so do - khoang cach that, do o ~20-30 cm bang test 7.
 * Vd ToF3 doc 33 cm khi that la 30 cm -> 0.030f. Thu tu theo so test 7: ToF1=cheo trai, ToF2=hong trai, ToF3=cheo phai, ToF4=giua, ToF5=hong phai. */
#define TOF_OFFSET_INIT     { 0.031f, 0.015f, 0.010f, 0.009f, 0.035f }   /* [DO] test 7: TB offset o 200 va 400 mm */
#ifndef TOF_USE_MASK
#define TOF_USE_MASK        0x1Fu       /* 26/11: bật lại ToF4, chỉ để phát hiện vật, có lọc (TOF4_*). Trước: 0x17 */
#define TOF_USE_MASK_OLD    0x17u       /* bit i = dung ToF(i+1). 0x17 = TAM BO ToF4 (giua): luot 22/11 11:45 no lai doc 5-44 cm o cho trong
                                           (thay san) -> vat ao truoc Q -> lap lai duong, bo qua quet, ket o khe T2-T5.
                                           Sua goc lap xong thi tra ve 0x1F (khi tat ToF4, quet o Q KHONG thay duoc R2). */
#endif
#define TOF4_IDX            3u          /* ToF4 = giữa (chỉ số 0..4) */
#define TOF4_EKF            0           /* 0 = ToF4 KHÔNG sửa vị trí EKF (chưa tin), chỉ phát hiện vật */
#define TOF4_HIST           12          /* lưu mẫu ToF4 mỗi 1 cm xe đi */
#define TOF4_CHECK_M        0.04f       /* so với mẫu cách >= 4 cm quãng đi: khoảng cách phải giảm ~ đúng quãng đó */
#define TOF_SIGMA0          0.010f      /* sigma đo ToF = SIGMA0 + K * z */
#define TOF_SIGMA_K         0.030f
#define TOF_Z_MIN           0.03f       /* chỉ dùng số đo trong [3 cm, 80 cm] cho EKF */
#define TOF_Z_MAX           0.80f
#define TOF_PRED_MAX        1.40f       /* tia dự đoán không trúng gì -> bỏ */
#define TOF_GATE            9.0f        /* ngưỡng Mahalanobis (3 sigma) */
#define TOF_NUM_RAYS        3           /* 3 tia: mo phong chum ToF rong (do that tai xuat phat: ToF3 khop chum +-5 do) */
#define TOF_RAY_SPREAD      DEG2RAD(5.0f)
#define RAY_MAX_RANGE       1.50f       /* tầm xa tối đa của raycast (m) */
#define TOF_FAR_CUTOFF      1.20f       /* số đo/dự đoán > 1.2 m đều quy về RAY_MAX_RANGE */
#define H_XY_MAX            3.0f        /* |dh/dx| lớn hơn -> tia nằm ở mép hộp -> bỏ mẫu */
#define H_TH_MAX            2.0f        /* |dh/dtheta| lớn hơn -> bỏ mẫu (m/rad) */
#define JAC_EPS_XY          0.005f
#define JAC_EPS_TH          0.0087f

/* ======================= 6. QUYẾT ĐỊNH NHÁNH TẠI Q ======================= */
#ifndef Q_SCAN_ENABLE
#define Q_SCAN_ENABLE       0           /* 26/11: mặc định KHÔNG dừng quét/nhìn: ToF4 + bo góc mọi tuyến (mô phỏng 2085/2086 sạch, 15-18 s).
                                           DIP bit2 ON -> chế độ cũ: dừng quét Q, nhìn trước, tắt ToF4, chỉ bo góc tuyến chung (0/2086 lỗi, 22-29 s). */
#endif
#define Q_SCAN_DIP_VALUE    0x02u       /* DIP = bit2 ON, bit1 OFF -> DAO lai Q_SCAN_ENABLE (mac dinh: KHONG quet) ma khong can nap lai code */
#define SCAN_SETTLE_MS      80u        /* đứng yên chờ ToF ổn định trước khi lấy mẫu */
#define SCAN_COLLECT_MS     250u        /* thời gian gom mẫu ở mỗi góc quét */
#define HUBER_DELTA         0.04f       /* ngưỡng hàm Huber (m) */
#define DEFAULT_BRANCH      0           /* nhánh dùng khi không có mẫu nào */
#define SCAN_CONFIDENT_K    4.0f        /* tin kết quả nếu J(thứ nhì) > K * J(tốt nhất) + MIN */
#define SCAN_CONFIDENT_MIN  0.002f

/* ======================= 6b. LỚP 2: NÉ VẬT KHÔNG BIẾT TRƯỚC ======================= */
#define OA_ENABLE           1           /* 0 = tắt lớp 2 (chỉ dùng tuyến tính sẵn) */
#define OA_DETECT_DIFF      0.08f       /* đo ngắn hơn dự đoán >= 8 cm -> vật lạ */
#define OA_DETECT_MAX       0.60f       /* chỉ tin số đo <= 60 cm để đánh dấu vật lạ */
#define OA_HIT_MIN          3           /* số lần chạm để 1 ô được coi là có vật */
#define OA_STATIC_IGNORE    0.04f       /* bỏ điểm chạm cách vật tĩnh < 4 cm (do chùm tia rộng) */
#ifndef OA_CONE_DEG
#define OA_CONE_DEG         12          /* phát hiện vật: số đo phải ngắn hơn bản đồ ở CẢ tia ±12° (chùm VL53L0X ~25°). 0 = tắt */
#endif
#define OA_EMERG_DIST       0.07f       /* ToF phía trước thấy vật lạ < 7 cm -> dừng gấp */
#define OA_DRIVE_CLEAR      0.062f      /* lop 2 tren xe: tam xe cach vat >= 4.15 + 2 cm (tuyen lap san dung 2.5 cm) */
#define OA_WP_CLEAR         0.080f      /* quanh waypoint (chỗ xe dừng, xoay): tâm xe cách ô có vật >= 8 cm (vòng quay 6.9 cm) */
#define OA_ROT_CLEAR        0.086f      /* xoay tai cho: ban kinh quet ~7 cm + 1.5 cm */
#define OA_TAPE_DRIVE       0.045f      /* tam xe cach mep bang dinh >= 4.5 cm: IR goc (3.9 cm) va banh (4.1 cm) van o trong san */
#define OA_TAPE_ROT         0.060f
#define OA_LOOKAHEAD        0.45f       /* kiểm tra đường phía trước trong 45 cm */
#define OA_SLOW_DIST        0.25f       /* tâm xe cách ô vật đã thấy < 25 cm -> giới hạn tốc độ V_NEAR_OBS */
#define OA_SLOW_EXTRA       0.040f      /* ... va duong phia truoc di cach o vat < OA_DRIVE_CLEAR + 4 cm (27/11) */
#ifndef CORR_OBS_EXTRA_LOCK
#define CORR_OBS_EXTRA_LOCK 0.030f      /* da chot vat (OA_SINGLE_LOCK): chon tuyen chi doi them 3 cm thay vi 8 (log 16:59: R bi loai vi thieu 0.6 cm) */
#endif
#define CORR_MERGE_STEP     0.04f       /* nhap lan: thu diem vao moi 4 cm tren canh tuyen (khong chi o dinh) */
#ifndef CORR_TURN_PEN
#define CORR_TURN_PEN       0.10f       /* phat 10 cm moi rad phai xoay (xoay tai cho ~3 rad/s, chay 0.3-0.6 m/s) */
#endif
/* 29/11: chậm khi nhánh đi sát khối TĨNH (T5, T15, khe T12-T17...). Log thật 29/11: Y đi cách T5 56-85 mm (tâm xe -> mép khối),
 * x=160 cách T15 64-94 mm; thân xe rộng 83 mm nên chỉ còn ~1-4 cm, sai vị trí odometry 2-7 cm -> quệt. Chậm -> lệch khi cua nhỏ hơn.
 * Chỉ áp ở RUN_BRANCH. NEAR_STATIC_ENABLE 0 để tắt. */
#ifndef NEAR_STATIC_ENABLE
#define NEAR_STATIC_ENABLE  1           /* 0 = tắt */
#endif
#ifndef V_NEAR_STATIC
#define V_NEAR_STATIC       0.45f
#endif
#ifndef NEAR_STATIC_DIST
#define NEAR_STATIC_DIST    0.115f      /* tâm xe (hoặc điểm cách 10/20 cm phía trước) cách mép khối tĩnh < giá trị này -> chậm */
#endif
#define V_NEAR_OBS          0.15f     /* m/s khi đi gần vật đã thấy (ToF kịp thấy rõ mép vật, phanh kịp) */
#define OA_MAX_REPLANS      12
/* Nhìn trước khi đi: ToF4 tắt nên xe mù chính giữa (2 ToF chéo chỉ thấy vật 10 cm ở giữa khi còn ~5 cm).
 * Trước mỗi đoạn trong ô 4/5, xe xoay sang các góc này (so với hướng đoạn) để ToF chéo nhìn dọc đường. Theo chế độ quét ở Q (DIP). */
#ifndef PEEK_ENABLE
#define PEEK_ENABLE         1
#endif
#define LOOK_MAX_HITS       6           /* đứng nhìn: mỗi ToF cộng tối đa bấy nhiêu lần chạm mỗi góc */
#define PEEK_OFFSETS        { DEG2RAD(25.0f), DEG2RAD(-25.0f) }
#define PEEK_N              2u
/* Lùi trước khi lập lại đường nếu đang sát vật (không đủ chỗ xoay). Chỉ lùi trên đoạn vừa đi qua. */
#ifndef BACKUP_ENABLE
#define BACKUP_ENABLE       0           /* tắt: mô phỏng không khác gì, xe thật chưa thử lùi tự động */
#endif
#define BACKUP_MAX_M        0.08f
#define BACKUP_V            0.08f
#define BACKUP_MAX_MS       1500u       /* bánh không quay được thì thôi lùi, lập đường luôn (không treo) */
#ifndef CORR_STATIC_MIN
#define CORR_STATIC_MIN     0.055f      /* 30/11: tại chỗ xe đứng chỉ đòi 5.5 cm, tăng dần lên CORR_STATIC_CLEAR sau 3 cm */
#endif
#ifndef CORR_STATIC_CLEAR
#define CORR_STATIC_CLEAR   0.085f      /* doan noi tu cho xe dang dung toi 1 tuyen co dinh: tam xe cach khoi tinh >= 8.5 cm (29/11: truoc 5.5 -> xe cat goc T5 cach 5.6 cm, log 10:02:45) */
#endif
#ifndef CORR_OBS_EXTRA
#define CORR_OBS_EXTRA      0.080f      /* 26/11: CHON tuyen co dinh doi them 8 cm toi o vat (luc chay van 6.2 cm). O vat tren luoi
                                         * co the lech ~6-12 cm so voi vat that do chum ToF rong (mo phong vat (124,62): 4 cm chua du,
                                         * tuyen R quet goc vat). Mo phong 1912 luot: 8 cm va 10 cm cung ket qua; 8 cm con sua 5 loi truot banh */
#endif
/* 27/11: CHOT 1 VAT. Luat chi co 1 vat ngau nhien -> o dau tien du tin (OA_HIT_MIN) thi chot thanh 1 khoi 10x10,
 * tam = trung binh co trong so cua (mat cham + 5 cm theo huong tia), mau gan nang hon. Sau khi chot:
 *  - diem cham gan khoi (<= OA_LOCK_MERGE) chi de chinh tam;
 *  - diem cham xa bi bo, tru khi 1 o xa du OA_LOCK_FAR_HITS (hoac dung gap xac nhan) -> van them vao (loi thoat);
 *  - tia ToF di xuyen gan tam khoi thi tru diem khoi; het diem -> bo chot (chot nham vat ao). */
#ifndef OA_SINGLE_LOCK
#define OA_SINGLE_LOCK      1
#endif
#define OA_LOCK_DEPTH       0.05f       /* tam khoi nam sau mat cham 5 cm */
#define OA_LOCK_MERGE       0.12f       /* uoc luong tam cach khoi da chot <= 12 cm: cung 1 vat (chum +-12 do o 40 cm lech ~8 cm) */
#define OA_LOCK_FAR_HITS    12          /* o xa khoi can >= 12 diem moi duoc them (vat thu 2 / chot nham) */
#define OA_LOCK_CLEAR_R     0.03f       /* tia trong di qua cach tam khoi < 3 cm -> tru 1 diem khoi */
#define OA_LOCK_SCORE_MAX   30.0f
#ifndef OA_FAST_LOCK_N
#define OA_FAST_LOCK_N      4           /* 29/11: N uoc luong tam lien tiep gan nhau -> chot ngay (N=3: bench xo 7 s chot nham vat ao roi tong vat that (1.625,0.475); N=4 khong) (0 = tat, chi chot khi 1 o du OA_HIT_MIN) */
#endif
#ifndef OA_FAST_LOCK_TOL
#define OA_FAST_LOCK_TOL    0.025f      /* ... moi uoc luong cach trung binh <= 2.5 cm */
#endif
/* Chong vat ao (nguyen nhan chinh gay STUCK) */
#define OA_ZONE_X_MIN      1.20f       /* vat ngau nhien chi o o 4/5 (x >= 1.2 m): diem cham o cho khac = vat ao */
#define OA_MOVE_GATE        0.005f      /* 1 ToF chi duoc cong them 1 lan cham khi xe da di >= 5 mm (0.2 m/s: moi mau ~6.6 mm) ... */
#define OA_TURN_GATE        DEG2RAD(4.0f) /* ... hoac xoay >= 4 do ke tu lan cong truoc (dung yen thi khong cong don) */
#define OA_W_GATE           0.5f        /* dang xoay nhanh hon 0.5 rad/s: ToF tre -> khong danh dau vat */
#define OA_CLEAR_ENABLE     1           /* tia ToF di xuyen qua o -> tru dan diem cua o do (xoa vat ao) */
#define OA_EMERG_CONFIRM    2           /* dung gap chi khi 2 mau lien tiep cung thay vat sat mui xe */
#define STUCK_RETRY_MS      1000u       /* STUCK: cho 1 s roi tu xoa luoi vat la va thu lai */
#define STUCK_MAX_RETRY     3

/* ======================= 6c. TEST ODOMETRY TUYẾN CHUNG ======================= */
/* Gạt DIP bit1 (PB14) ON TRƯỚC khi bấm START -> chỉ odometry + gyro, chạy tới Q rồi dừng.
 * DIP bit1 OFF -> chạy thi bình thường. Không cần nạp lại code để đổi. */
#define ODO_TEST_DIP_MASK   0x01u
/* Gạt CẢ HAI bit1 và bit2 ON -> chạy FULL tới đích chỉ bằng odometry + gyro (không ToF, không quét tại Q):
 * tới Q thì đi thẳng nhánh ODO_FULL_BRANCH, qua vạch đích mới dừng. Dùng để kiểm tra odometry cả tuyến. */
#define ODO_FULL_DIP_MASK   0x03u
#define ODO_FULL_BRANCH     0           /* nhánh dùng khi chạy full: 0 = Q -> thẳng xuống đích (không có vật ngẫu nhiên) */

/* ======================= 6d. LUẬT 2 VẬT Ở 4 VỊ TRÍ CỐ ĐỊNH ======================= */
#ifndef PAIR_MODE
#define PAIR_MODE           1           /* 1 = bật luật 2 vật ở 4 vị trí cố định (KE_HOACH_2_VAT.md), 0 = tắt */
#endif
#ifndef PAIR_POS_CM
#define PAIR_POS_CM         { {145.0f, 66.0f}, {155.0f, 96.0f}, {155.0f, 35.0f}, {135.0f, 54.0f} }   /* vị trí 1..4 (cm) */
#endif
#ifndef PAIR_HALF
#define PAIR_HALF           0.05f       /* nửa cạnh khối (m) */
#endif
#ifndef PAIR_MAX_RANGE
#define PAIR_MAX_RANGE      0.55f       /* chỉ dùng số đo ToF <= 55 cm để bỏ phiếu (tránh tia sượt mép từ xa) */
#endif
#ifndef PAIR_HIT_TOL
#define PAIR_HIT_TOL        0.05f       /* |z - z_khối| <= 5 cm -> phiếu "có vật" */
#endif
#ifndef PAIR_PASS_TOL
#define PAIR_PASS_TOL       0.08f       /* z > z_khối + 8 cm -> phiếu "trống" (tia đi xuyên chỗ đặt khối) */
#endif
#ifndef PAIR_OCC_VOTES
#define PAIR_OCC_VOTES      3u          /* >= 3 phiếu có vật (và nhiều hơn phiếu trống) -> CÓ */
#endif
#ifndef PAIR_FREE_VOTES
#define PAIR_FREE_VOTES     5u          /* >= 5 phiếu trống (và > 2 lần phiếu có vật) -> TRỐNG */
#endif
#ifndef PAIR_DECIDE_DIST
#define PAIR_DECIDE_DIST    0.06f       /* cách P <= 6 cm (ToF3 nhìn thẳng tâm v4, ToF4 nhìn v1) mới dừng nhìn */
#endif
#ifndef PAIR_LOOK_MS
#define PAIR_LOOK_MS        1500u       /* dừng nhìn tối đa 1.5 s */
#endif
#ifndef PAIR_APPROACH_V
#define PAIR_APPROACH_V     0.35f       /* m/s trên đoạn (60.5;91.5) -> P khi x > 0.85 (để dừng ở P êm) */
#endif
#ifndef PAIR_LOOK_MAX_HITS
#define PAIR_LOOK_MAX_HITS  10u         /* số mẫu ToF tối đa mỗi cảm biến trong ST_PAIR_LOOK */
#endif

/* ======================= 7. AN TOÀN ======================= */
#define IR_LIFT_THRESHOLD   3500u       /* [DO] test 2: san max 3334, nhac 1 cm 3374-3800, nhac 3 cm >= 3670. Can ca 4 IR cung vuot */
/* IR chong ra bien: vi tri 4 IR trong he than xe (doc tu PCB, goc = tam truc banh) */
#ifndef IR_EDGE_ENABLE
#define IR_EDGE_ENABLE      1           /* 0 = tat IR chong ra bien */
#endif
#define IR_TAPE_THRESHOLD   3350u       /* [DO] test 2: san max 3000-3334 (ron gach), bang dinh giua 3454-3736 */
#define IR_TAPE_MS          30u         /* den lien tuc 30 ms moi tinh cham bien (bo qua ron gach hep) */
#define IR_EDGE_MAX_SHIFT   0.040f      /* chi sua vi tri neu uoc luong cach bien <= 4 cm */
#define IR_EDGE_BAND_Y      0.08f       /* bo qua khi y < 8 cm: vach xuat phat / dich */
#define IR_EDGE_SLOW_MS     400u        /* sau khi cham bien: giam toc trong 0.4 s */
#define RESUME_SEARCH_CM    30          /* chinh xe: do doc vach chia phan +-30 cm tim cho dat xe khong sat khoi */
#define RESUME_SEG_MARGIN   0.020f      /* doan di thang tu cho dat lai toi waypoint ke tiep: than xe cach khoi >= 2 cm */
#define RESUME_BODY_CLEAR   0.015f     /* than xe dat lai phai cach khoi tinh >= 1.5 cm (khi khong du cho xoay) */
#define IR_LIFT_MS          40u        /* phải liên tục 40 ms mới coi là bị nhấc */
#define BT_TIMEOUT_MS       400u        /* lái tay: mất lệnh quá thời gian này thì dừng */

#endif /* ROBOT_CONFIG_H */
