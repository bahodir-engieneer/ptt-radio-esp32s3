# PTT Radio (ESP32-S3)

ESP32-S3 mikrokontrolleri asosida ishlaydigan Push-to-Talk (PTT) radio / ratsiya loyihasi. Ushbu repozitoriy loyihaning korpusi, bosma platasi (PCB) va dasturiy kodini o‘z ichiga oladi.

## Loyiha tuzilmasi

- `code/` — ESP32-S3 uchun proshivka va dasturiy kodlar
- `PCB/` — sxema, bosma plata (KiCad fayllari) va Gerber fayllar
- `case/` — 3D chop etish uchun korpus modellari (STL / STEP)

## Asosiy komponentlar (Hardware)

- Mikrokontroller: ESP32-S3
- Radio modul: [masalan, nRF24L01 / LoRa / Wi-Fi]
- Audio: [mikrofon va dinamik/kuchaytirgich modeli]
- Quvvat manbai: [masalan, Li-Ion 3.7V batareya + zaryad moduli]

## Ishga tushirish

1. `PCB/` papkasidagi sxemaga qarab komponentlarni yig‘ing.
2. `case/` papkasidagi 3D modellarni chop etib, platani korpusga joylashtiring.
3. `code/` papkasidagi kodni ESP32-S3 ga yuklang (PlatformIO / Arduino IDE / ESP-IDF).

## Muallif

Bahodir Saidakbarov
