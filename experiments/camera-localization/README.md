# Локалізація в басейні камерою й маркерами ArUco: код

Код до спроби, описаної в [`docs/LOCALIZATION_CAMERA.md`](../../docs/LOCALIZATION_CAMERA.md) (ідею відклали 12.12.2026).
Повна історія тестів, аналіз похибок і рішення — у [`PLAN.md`](PLAN.md).

Ідея: нерухома камера (телефон з IP Webcam) над басейном, маркери ArUco id 0–3 у кутах задають систему координат,
маркер id 10 стоїть на катері. Ноутбук рахує X, Y і курс катера та шле їх на ESP32 по UDP.

## Що в папці

| Файл / папка | Що це |
|---|---|
| `pool_sim.py` | основна програма: тест на екрані (віртуальний басейн) і режим справжнього басейну `--real` |
| `esp32_udp_receiver/` | прошивка ESP32 (PlatformIO): приймає `x,y,курс` по UDP. Перед прошивкою вписати назву й пароль Wi-Fi у `src/main.cpp` |
| `esp32_wifi_scan/` | прошивка ESP32: сканує мережі Wi-Fi і показує тип захисту |
| `markers/` | PDF маркерів для друку: кути (id 0–3) і катер (id 10, 12 і 18 см) |
| `logs/` | 3 найкращі логи, опис — у [`logs/README.md`](logs/README.md) |
| `presentation/`, `img/` | графіки траєкторій і скриншоти вікон програми |

## Як запустити

```bash
python3 -m venv venv && source venv/bin/activate
pip install -r requirements.txt
export QT_QPA_PLATFORM=xcb          # якщо Ubuntu з Wayland

# тест на екрані: телефон з IP Webcam знімає вікно POOL
python pool_sim.py --cam http://<IP_ТЕЛЕФОНА>:8080/shot.jpg

# без телефона: програма сама "знімає" екран
python pool_sim.py --cam fake

# справжній круглий басейн діаметром 4 м, координати на ESP32
python pool_sim.py --real --round 4 --cam http://<IP_ТЕЛЕФОНА>:8080/shot.jpg --udp <IP_ESP32>:<PORT>
```

- Брати саме `shot.jpg`, а не потік `/video`: потік накопичує затримку до кількох секунд.
- Закривати програму клавішею `q` у вікні, а не Ctrl+C.
- Інші опції: `--no-results` (без вікна RESULTS), `--no-camera`, `--mode smooth`, `--lag`, `--save-markers DIR` (PNG маркерів для друку).

## Вікна й координати

- **POOL** — віртуальний басейн 4×4 м з маркерами 0–3 по кутах і рухомим маркером 10 (ground truth). Лише в тесті на екрані.
- **RESULTS** — траєкторії, похибка, мініатюра кадру з камери.
- **CAMERA** — великий кадр з камери в режимі `--real`.

Координати в метрах: (0,0) — лівий нижній кут, вісь Y вгору. Курс у градусах проти годинникової стрілки від осі X.

Основні класи в `pool_sim.py`: `PoolGeometry`, `PoolRenderer`, `Motion` (step/smooth; circle/eight/square),
`Camera`, `SnapshotCamera` (рекомендовано), `FakeCamera`, `Tracker` (ArUco + гомографія), `Stats`, `ResultsView`.

Лог CSV: `t, mode, traj, gt_*, est_*, err_cm, heading_err_deg, settled, corners_seen, max_corner_age_s`.
