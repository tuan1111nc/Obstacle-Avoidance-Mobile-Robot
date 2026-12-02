# Xe đua tránh vật cản (STM32F401RCT6)

## Firmware
- Mở thư mục `firmware/xe_dua/` bằng **STM32CubeIDE** (File → Open Projects from File System), build cấu hình Debug và nạp qua ST-LINK.
- Mã nguồn chính: `Src/app.c`, `Src/robot_core.c`, `Src/obstacle_avoid.c`; hằng số: `Inc/robot_config.h`.
- `Src/map_data.c` do `src/tools/plan_routes.py` sinh ra, không sửa tay.

## Công cụ trên PC (`src/tools/`)
Cần Python 3 và gcc (để biên dịch mô phỏng).
- `python src/tools/plan_routes.py --sim`: sinh lại `map_data.c` từ `field.json`.
- `python src/tools/kiem_tra.py`: chạy bộ kiểm tra tự động.
- `Dashboard.bat`: mở `dashboard.html` (Edge/Chrome, Web Serial) để xem telemetry.
- `BT_Terminal.bat`: terminal Bluetooth (`bt_term.py`, cần `pip install pyserial`).
