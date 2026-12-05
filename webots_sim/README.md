# شبیه‌سازی سه‌بعدی ربات اسکارا در Webots

این پوشه مدل سه‌بعدی پارامتریک ربات اسکارا (`L1=130mm`, `L2=100mm`, مثلث `7.5cm`، محدوده `270°/250°`) به همراه کنترلر چندحالته و صفحه مختصاتی را برای **Webots R2025a** فراهم می‌کند.

## ۱. اجرای شبیه‌سازی

```bash
./webots_sim/launch_webots.sh
```

سپس در Webots دکمه **Play (▶)** را بزنید. ربات در حالت `IDLE` منتظر دستور می‌ماند (با شروع شبیه‌سازی خودکار حرکت نمی‌کند).

## ۲. ارسال دستورهای حرکتی از ترمینال ([scara_cmd.py](scripts/scara_cmd.py))

```bash
# وضعیت فعلی ربات و سنسورها
./webots_sim/scripts/scara_cmd.py status

# سناریو ۱: اجرای هومینگ با میکروسوئیچ‌ها (توقف در نقطه صفر محور‌ها)
./webots_sim/scripts/scara_cmd.py home

# سناریو ۲: حرکت نقطه به نقطه هم‌زمان (S-Curve + Smart IK)
./webots_sim/scripts/scara_cmd.py ptp 200 0 165

# سناریو ۳: حرکت خطی مستقیم در فضای دکارتی (با ثابت ماندن زاویه مچ)
./webots_sim/scripts/scara_cmd.py line 140 110 175

# سناریو ۴: حرکت در فضای مفصلی
./webots_sim/scripts/scara_cmd.py joint 0 0 165

# سناریو ۵: چرخه کامل Pick & Place
./webots_sim/scripts/scara_cmd.py pick-place 200 0 135 140 120 135

# کنترل مچ و گریپر و توقف فوری
./webots_sim/scripts/scara_cmd.py wrist 30
./webots_sim/scripts/scara_cmd.py gripper 25
./webots_sim/scripts/scara_cmd.py stop
```

## ۳. تغییر ابعاد و بازتولید مدل

تمام ابعاد ربات (بر حسب میلی‌متر) در فایل `webots_sim/dimensions.json` قرار دارند:

```bash
python3 webots_sim/scripts/generate_scara_proto.py
python3 webots_sim/scripts/generate_coordinate_mat.py
```
