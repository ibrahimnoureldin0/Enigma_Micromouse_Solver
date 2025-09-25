#ifndef HARDWARE_API_H
#define HARDWARE_API_H

// تهيئة العتاد
void API_initializeHardware();

// استشعار الجدران (حسب العتبة المعايرة)
bool API_wallFront();
bool API_wallLeft();
bool API_wallRight();

// حركة خلية واحدة/دوران 90°
void API_moveForward();
void API_turnLeft();
void API_turnRight();

// إيقاف فوري
void API_halt();

// محاذاة أمامية اختيارية (يقف قريبًا من الجدار الأمامي إن وُجد)
void API_alignFront(int max_ms = 150);

#endif