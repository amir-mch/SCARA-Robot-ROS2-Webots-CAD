# شبیه‌سازی سه‌بعدی ربات اسکارا در Webots

این پوشه مدل سه‌بعدی پارامتریک ربات اسکارا (بر اساس ویدئوهای مرجع و پارامترهای پروژه) را برای **Webots R2025a** فراهم می‌کند.

## اجرای شبیه‌سازی

```bash
./webots_sim/launch_webots.sh
```

یا به صورت مستقیم:

```bash
webots webots_sim/worlds/scara_world.wbt
```

## تغییر ابعاد و بازتولید مدل

تمام ابعاد ربات (بر حسب میلی‌متر) در فایل `webots_sim/dimensions.json` قرار دارند.
هر زمان ابعاد دقیق فیزیکی را اندازه‌گیری کردید:

1. مقادیر داخل `webots_sim/dimensions.json` را ویرایش کنید.
2. اسکریپت زیر را اجرا کنید تا فایل `webots_sim/protos/ScaraRobot.proto` به‌روزرسانی شود:

```bash
python3 webots_sim/scripts/generate_scara_proto.py
```

3. سپس شبیه‌سازی Webots را دوباره باز کنید (یا Reload بزنید).

## ساختار فایل‌ها

- `dimensions.json`: ابعاد پارامتریک برج، کالسکه Z، بازوها (`L1`, `L2`)، مچ و گریپر (بر حسب میلی‌متر).
- `scripts/generate_scara_proto.py`: تولیدکننده خودکار فایل `.proto` از روی `dimensions.json`.
- `protos/ScaraRobot.proto`: مدل ربات اسکارا در Webots (شامل موتورها و سنسورهای آماده برای اتصال کنترلر در مرحله بعد).
- `worlds/scara_world.wbt`: دنیای شبیه‌سازی شامل میز کار، پد تیره، میله هدف و ربات.
- `launch_webots.sh`: اسکریپت اجرای سریع Webots.
