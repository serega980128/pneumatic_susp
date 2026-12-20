# Веб-UI: план реализации с чекбоксами

Дата: 2026-12-17. Основа: `WEB_UI_DESIGN.md`, `CHECKPOINT_2026-12-16.md`.

> **Обновление 2026-12-20 (`CHECKPOINT_2026-12-20.md`):** реализованы все 10 вкладок; HID — USB (per-device карты битов по VID+PID+дескриптору, 14 функций: углы/оси/ALL, живая привязка «зажал кнопку → Привязать», без пресетов) и BLE HID UI; «Выходы» — переключатель Classic/VAG, таблица назначений, тест-тумблеры; «Компрессор», «Журнал», «Система», «CAN» работают; загрузка STM32 через веб-форму починена (multipart).

---

## Уровни доступа

- [x] **Просмотр** — логин (Главная, статус, журнал)
- [x] **Настройка** — логин (Профили, пороги, CAN-привязки, маппинг выходов)
- [x] **SERVICE** — тумблер PA3 + скорость 0 (Калибровка, тест выходов, очистка журнала, CAN learn)
- [ ] Подтверждения: двойное для перезаписи калибровок, единичное для сброса журнала/дефолтов
- [x] SERVICE-баннер на всех страницах при активном PA3

---

## Слои отображения

- [x] Штатный слой: мм/бар (после калибровки)
- [x] Диагностический слой: raw counts + вольты пина АЦП (вкладка I/O, карточки углов)
- [ ] Переключатель слоев в UI (шум/диаг)

---

## Страницы (цель из WEB_UI_DESIGN.md)

### 1. Главная (Drive) — **РЕАЛИЗОВАНО** (вкладка "Главная")

- [x] Профиль (название + индикатор)
- [x] Ресивер бар
- [x] Бортсеть V
- [x] Компрессор: состояние + причина запрета + T °C
- [x] 4 угла: высота мм + давление бар + индикатор клапанов (UP/DN)
- [x] Hold-кнопки UP/DN/ALL (`/stm32/buttons`)
- [x] Баннер SERVICE
- [x] Источник истины STM32 online — `/stm32/diag.online`
- [ ] PASM duty по углам барами
- [ ] Pitch/roll от MPU (градусы + «устаканилось»)
- [ ] Скорость и источник (CAN/OBD/learn)
- [ ] Баннер ошибок (LED4-зеркало)

### 2. Управление — **ЧАСТИЧНО** (вкладка "Главная" есть кнопки)

- [x] Hold-кнопки углов/осей/ALL
- [ ] EXIT (сброс наружу/Gallery по маппингу)
- [ ] Компрессор вкл/выкл кнопкой (с видимыми защитами)
- [ ] Слайдеры PASM по углам
- [ ] Скорость >30 км/ч — кнопки disabled с подсказкой

### 3. Профили — **РЕАЛИЗОВАНО** (вкладка "Профили")

- [x] Таблица 4×4 высот мм
- [x] Активный профиль (выбор)
- [x] Редактирование ячеек (`/stm32/calib/prof`)
- [x] Сброс к заводским (`POST /stm32/factory` с подтверждением)
- [ ] Таблица давлений бар ×4
- [ ] Таблица PASM duty % ×4
- [ ] Пороги скорости переключения профилей (гистерезис вверх/вниз)

### 4. Компрессор — **НЕТ** (только на Главной)

- [ ] Автомат: состояние, клапан А, unload-стадия
- [ ] Пороги: T_stop/T_start °C, R0/β, окно сухого хода, ΔP, попытки, T_run_max, cooldown, unload мс
- [ ] Cut-in/out — отображение (прессостат аппаратный)
- [ ] Моточасы (счётчик, сброс в SERVICE)
- [ ] Счётчик сухого хода
- [ ] Кнопка сброса фолтов (SERVICE)

### 5. Калибровка [SERVICE] — **РЕАЛИЗОВАНО** (вкладка "Калибровка")

- [x] Предусловия чек-лист (скорость 0, SERVICE, подтверждение)
- [x] Нули давлений (vent DN всех)
- [x] Автоциклы MIN/MAX с прогрессом + abort
- [x] NORMAL: выставить кнопками, ввести 4 замера рулеткой
- [x] Давления: стравить в 0 / с манометром подгонка scale
- [x] Целевые высоты профилей
- [ ] Сохранить в STM32, проверить чексумму, отчёт

### 6. CAN [SERVICE для learn] — **ЗАГЛУШКА** (вкладка "Система")

- [ ] Источник скорости (OBD PID / learn-привязки)
- [ ] Список привязок: скорость, обороты, дверь, ручник
- [ ] Мастер обучения: «Сделай действие → устройство ищет кадр»
- [ ] Таблица кандидатов (ID, байты, что изменилось)
- [ ] Форма привязки (байт/бит, масштаб)
- [ ] OBD-путь: опрос PID 0x0D/0x0C вкл/выкл, период

### 7. Выходы [SERVICE для теста] — **НЕТ**

- [ ] Редактор таблицы назначений (dropdown на функцию, защита от дублей)
- [ ] Пресеты Classic/VAG одной кнопкой
- [ ] Тест выходов по одному (только SERVICE)

### 8. Журнал — **НЕТ**

- [ ] Кольцо фолтов таблицей (тики, код, повторы, freeze frame)
- [ ] Очистить (SERVICE+подтверждение)
- [ ] Blink-коды-подсказка

### 9. Система — **РЕАЛИЗОВАНО** (вкладка "Система")

- [x] Версия/память/IP
- [x] Wi-Fi scan/connect
- [x] OTA ESP + STM32
- [x] CAN (заглушка «не подключён к авто»)
- [x] Смена логина/пароля
- [ ] HID-привязки (USB HID + BLE HID): пресеты геймпад/клавиатура/брелок + diff-визард
- [ ] Диагностика raw: ADC counts всех каналов, I_PASM/I_VALVES мА, сырой MPU, свободная память/задачи

---

## Бэкенд API (ESP → STM32)

### Уже есть (реализовано в `web_server.c` + `stm32_flasher.c`)

- [x] `GET /stm32/diag` — полный снэпшот (ADC, клапаны, ошибки, калибровка, профили)
- [x] `POST /stm32/buttons` — hold-кнопки (GPA/GPB маска, TTL 3с)
- [x] `POST /stm32/calib/point` — точка калибровки (угол, точка, raw, мм)
- [x] `POST /stm32/calib/press` — нули/масштаб давления (idx 0..4)
- [x] `POST /stm32/calib/prof` — целевая высота профиля (профиль, угол, мм)
- [x] `POST /stm32/calib/ctrl` — deadband мм, ramp мм/с
- [x] `POST /stm32/calib/svc` — SERVICE offset мм
- [x] `POST /stm32/calib/cycle` — автоцикл (GET/POST)
- [x] `POST /stm32/factory` — сброс к дефолтам
- [x] `POST /stm32/sim` — sim plant on/off
- [x] `POST /stm32/vag` — VAG mode on/off (НОВОЕ)
- [x] `POST /stm32/pasm/prof` — PASM duty по профилю (НОВОЕ)
- [x] `GET /status` — ESP статус (WiFi, BT, версия, память)
- [x] OTA: `POST /upload` (ESP), `POST /stm32/upload` (STM32)
- [x] Wi-Fi: scan, connect, AP config
- [x] BT: pair, unpair, rename, pin, HID bindings
- [x] Auth: login, logout, cookie-based, lockout

### Требуется добавить

- [ ] `GET /stm32/journal` — кольцо фолтов
- [ ] `POST /stm32/journal/clear` — очистка журнала (SERVICE)
- [ ] `POST /stm32/compressor/cfg` — пороги компрессора
- [ ] `POST /stm32/compressor/reset_faults` — сброс фолтов (SERVICE)
- [ ] `GET /stm32/outputs/map` — таблица назначений выходов
- [ ] `POST /stm32/outputs/map` — запись назначений (SERVICE)
- [ ] `POST /stm32/outputs/test` — тест выхода по одному (SERVICE)
- [ ] `GET /stm32/can/bindings` — список привязок CAN
- [ ] `POST /stm32/can/bind` — привязка кандидата
- [ ] `POST /stm32/can/learn/start|stop|action` — learn режим
- [ ] `GET /stm32/can/learn/candidates` — кандидаты
- [ ] `POST /stm32/hid/bind` — HID привязки (USB/BLE)
- [ ] `GET /stm32/diag/raw` — raw ADC, токи, MPU, память

---

## Протокол STM32 (кадры link)

### Уже есть

- [x] 0x20 VALVES — remote valve mask
- [x] 0x21 BUTTONS — remote buttons
- [x] 0x24 BUZZER — buzzer on/off/freq
- [x] 0x26 COMP_CFG — compressor thresholds
- [x] 0x28 PASM — duty per corner
- [x] 0x2A SIM — sim plant/lift flags
- [x] 0x2C CALIB_SET — calibration point
- [x] 0x2E PRESS_SET — pressure zero/scale
- [x] 0x30 PROF_SET — profile height mm
- [x] 0x32 FACTORY — settings factory reset
- [x] 0x34 PROF_ACTIVE — active profile
- [x] 0x36 CTRL_SET — deadband/ramp
- [x] 0x38 SVC_SET — service offset
- [x] PONG расширение @42 (151 байт): калибровка, профили, флаги
- [x] PONG @151: SERVICE flag
- [x] PONG @152: VAG mode flag (НОВОЕ)

### Требуется добавить

- [ ] 0x3A VAG_SET — VAG mode on/off
- [ ] 0x3C PASM_PROF — PASM duty per profile
- [ ] 0x40 COMP_SECURE_RESET — compressor fault reset (SERVICE only)
- [ ] 0x42 OUTPUTS_MAP_SET — valve mapping table
- [ ] 0x44 OUTPUT_TEST — single output test
- [ ] 0x46 CAN_LEARN_START/STOP — learn mode control
- [ ] 0x48 CAN_LEARN_ACTION — user action correlation
- [ ] 0x4A CAN_BIND — bind candidate to function
- [ ] JOURNAL_GET — fault ring buffer
- [ ] HID_BIND — USB/BLE HID bindings
- [ ] PARAMS_GET/SET — registry by chunks

---

## Диагностика (вкладка I/O — **РЕАЛИЗОВАНО**)

- [x] MCP23017 @0x20: входы (углы/оси/ALL/резерв) биты
- [x] MCP23017 @0x21: выходы (GPA углы + GPB компрессор/сброс)
- [x] Все ADC каналы: counts, В пина, физ. оценка
- [x] Статус/ошибки/RTT/Vcar/T/компрессор
- [ ] I_PASM/I_VALVES в мА (новое API `adc_ipasm_ma()` / `adc_ivalves_ma()`)

---

## JS правила (AGENTS.md)

- [x] Источник STM32 online — `/stm32/diag.online` (не `/status.online`)
- [x] JS в C-строках — проверка синтаксиса перед заливкой (`node --check` / CDP)
- [x] STM32-запросы только по cookie (без `withSid` в URL)
- [x] Self-heal на 401/bfcache

---

## Приоритеты следующего спринта

1. **CAN страница** — FDCAN драйвер готов, нужен UI для OBD/learn
2. **Компрессор страница** — автомат + пороги + моточасы
3. **Выходы страница** — маппинг + тест (SERVICE)
4. **Журнал** — кольцо фолтов + freeze frame
5. **HID привязки** — единый движок USB/BLE
6. **Диагностика raw** — токи I_PASM/I_VALVES в мА