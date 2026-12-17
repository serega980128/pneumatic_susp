# Аудит проекта `pneumatic_susp`

Дата: 2026-12-11. Проект не является git-репозиторием.

## 1. Подключённые скилы

Ядровые (embedded):
- `embedded-architecture` — слои, зависимости APP→MODULE→INTERFACE→BSP→PLATFORM, чеклист валидации.
- `embedded-cstyle` — именование (`module_action`, `typename_t`, `MACRO`), include guards, отсутствие магических чисел, no malloc, правила `const`/`volatile`.
- `embedded-driver-design` — bus/device driver границы, `_reg.h`, device context, `error_t xxx_init(xxx_t *dev)`, mock bus.
- `embedded-isr-design` — Fast In, Fast Out; запрет обработки в ISR; ring buffer для UART RX.
- `embedded-rtos-design` — один task = одна ответственность, фиксированные периоды (`osDelayUntil`), очереди вместо глобалов, watchdog.
- `embedded-documentation` — README, docs/Architecture.md, TaskDesign, ISRDesign.

Утилиты и мета:
- `karpathy-guidelines`, `graphify` (подключён, но граф не строился — нет graphify-out), `kilo-config`.

Проектные кастомные (прочитаны напрямую):
- `stm32-firmware-structure` (workspace + проект).
- `version-bump` (esp32_firmware/.kilo/skill).
- `esp-flash-boot-confirm` (esp32_firmware/.kilo/skill).

Прочее (подключено как правила, но проекты не затрагивают эти платки):
- `debug-esp32-firmware`, `verify-esp-idf-build`, `find-memory-leaks`, `test-lvgl-ui`.
- Не применимы: atmega328p-nano, atmega32u4-beetle, lgt8f328p-minievb, esp32-wroom-30/36/38pin, esp32c3-oled042, esp32c6-lcd147, esp32c6-touch-lcd147, esp32p4-jc-m3-dev, esp32p4-jc4880p443, esp32s3-cam-40pin, esp32s3-rlcd42, stm32f401rc-blackpill, stm32f411-blackpill, stm32h750-weact, beu1000-evuba, ponytail, ponytail-audit, ponytail-debt, ponytail-gain, ponytail-review, skill-template.

## 2. Структура проекта (нарушения общие)

Площадка: `Q:\VScode_project\pneumatic_susp`

Проекты:
- `ble_min` — ESP-IDF (NimBLE BLE), `main/main.c`, CMakeLists.
- `esp32_firmware` — ESP-IDF (компоненты: web_server, bt_mgr, bt_stack, usb_hid, usb_msc_ota, stm32_flasher, led_indicator, common; main).
- `stm32_firmware` — bare-metal CMake (STM32G431), `main.c`, `modules/{delay,led,uart3}`, startup .s, linker .ld.
- `user_files` — `IO.xlsx` (мусор).

Нарушения (по embedded-architecture):
1. Отсутствуют слои `app/`, `module/`, `interface/`, `bsp/`, `platform/`, `middleware/`, `docs/`, `tools/`, `tests/` везде.
2. Нет README/AGENTS.md/CLAUDE.md на уровне проектов (только README внутри managed_components).
3. Vendor-код вне `platform/<target>/`: `esp32_firmware/managed_components/*`, `ble_min/build`, `esp32_firmware/build`, `stm32_firmware/build`.
4. Ни одного теста во всех проектах.
5. `.code-workspace` (`pneumatic_susp.code-workspace`) не включает `ble_min`.
6. `user_files/IO.xlsx` — несанкционированный файл.

## 3. stm32_firmware

Соответствует частично custom-скилу `stm32-firmware-structure` (модули в `modules/<name>/` с `.c/.h`, `main.c` короткий, CMake перечисляет исходники).

Нарушения:
- `modules/led/led.c`, `modules/uart3/uart3.c`: прямой доступ к регистрам через `#define REG32(addr)` и магические адреса (GPIOC 0x50000800u, USART3 0x40004800u) — нарушение: регистр-доступ только в `platform/`, а не в модулях.
- `main.c:8` вызывает `led_heartbeat()`, хотя внутри `led.c` бесконечный цикл `for(;;)` с `uart3_send`/`delay_ms` — оркестрация «никогда не возвращает»; логику нужно вынести в модуль с конечным API.
- `modules/delay/delay.c`: `volatile uint32_t d` — volatile только для ISR/DMA/регистров; busy-wait `while (d--)` запрещён (delay через Polling).
- `modules/uart3/uart3.c`: `uart3_send()` busy-waits на TXE с магическим `100000u` вместо проверки возврата интерфейса/timeout через интерфейс.
- `modules/led/led.c`: магические числа (`LED_PIN 6u`, битовые сдвиги), `REG32` макрос, неклассовые имена регистров.
- Заголовки `delay.h`, `led.h`, `uart3.h` без include guard (embedded-cstyle).
- Модули зависят друг от друга напрямую (`led` → `uart3`, `delay`; main → модули) — нет `interface/` контрактов.
- CMake: перечисление include-директорий вручную вместо `target_include_directories` по модулям; нет `-std=gnu11`, `-Wextra`, проверок.

## 4. ble_min

- `main/main.c`: `static const char *TAG = "BLE_MIN";` — глобальная (мутабельная) переменная; нарушение embedded-cstyle.
- Одна задача (super-task): `app_main` делает NVS, BT controller, NimBLE enable, `adv_start()` дважды с `vTaskDelay` — нарушение RTOS (одна задача = одна ответственность).
- `esp_nimble_enable(xTaskGetCurrentTaskHandle())` — NimBLE привязан к текущей задаче, затем основная задача `vTaskDelay`-ится; нет разделения задач (acquisition/control/communication).
- Нет интерфейсов/слоёв; `#include <stdio.h>` лишний.

## 5. esp32_firmware

- `main/esp32_firmware.c` — god-файл: ~20 HTTP-обработчиков (`/status`, `/wifi/*`, `/bt/*`, `/hid*`, `/stm32/*`, `/upload`), HTML/JS-строки, логика аутентификации/блокировки, NVS-сброс, задача reset button.
- Задача `reset_button_task`: polling `gpio_get_level()` с `vTaskDelay(50)` вместо EXTI-интервью/edge detection.
- Глобальные статики: `s_login_lock_until_ms`, `s_login_attempts`, `s_connect_sem`, `s_connect_result`, `s_expect_disconnect`, `s_wifi_lock`, mutable `TAG` — запрещённые глобалы (embedded-cstyle, RTOS inter-task).
- Магические числа: `RESET_BUTTON_STACK 2048`, `RESET_POLL_MS 50`, `RESET_SETTLE_MS 1000`, константы WEB_*, UART_NUM_1 и т.д.
- `extern void led_indicator_start_heartbeat();` и т.п. вместо `#include "xxx.h"` — нарушение минимизации include зависимостей.
- `web_server/web_server.c` — god-модуль: HTML/JS, ручная конкатенация JSON через `snprintf` в цикле с `pos`, state внутри файла.
- Компоненты содержат бизнес-логику (логин, блокировка, OTA-аутентификация) — должно быть в `module/`.
- `managed_components/*` закоммичены (vendor-код вне platform).
- Нет Doxygen-блоков на публичных интерфейсах.
- version-bump: версия в `CMakeLists.txt` (`set(PROJECT_VER ...)`) — соответствует кастомному скиллу.

## 6. Что соответствует (плюсы)

- stm32_firmware: структура `modules/<name>/` + CMakeLists перечисляет исходники (по custom skill).
- esp32_firmware: компоненты `components/<name>/` с CMakeLists/REQUIRES — по конвенции ESP-IDF.
- ble_min: IDF-структура `main/` + CMakeLists.
- Есть `.clangd`, `.gitignore` (esp32_firmware), `.code-workspace`, build-директории с артефактами.

## 7. Рекомендации (порядок)

1. Ввести общую структуру слоёв (embedded-architecture): `app/`, `module/`, `interface/`, `bsp/`, `platform/`, `middleware/`, `docs/`, `tools/`, `tests/`; vendor-код — в `platform/<target>/`.
2. stm32_firmware: перенести регистр-доступ из `modules/led`, `modules/uart3` в `platform/` (или драйверы через `interface/`); убрать infinite loop из `led.c`; `main.c` оставить коротким (init + loop); добавить include guards; заменить busy-wait на timeout API.
3. ble_min: разбить на задачи (BLE task, adv task); заменить `static const char *TAG` на `static const char TAG[]`; убрать лишний `#include <stdio.h>`.
4. esp32_firmware: разбить `main/esp32_firmware.c` и `web_server.c` на компоненты/модули (auth, web_server_http, wifi, bt, reset, ota); заменить глобалы на параметры задач/контексты; именовать магические числа макросами; подключить include-заголовки вместо extern; добавить Doxygen; убрать `managed_components` из репозитория (установить через idf.py).
5. Добавить документацию (embedded-documentation): README + docs/ (Architecture, Hardware, TaskDesign/ISRDesign по обнаруженным задачам/ИР).
6. Добавить минимальные тесты (`tests/`), по возможности без железа.
7. `.code-workspace`: добавить `ble_min`.

## 8. Чеклист валидации (embedded-architecture) — результат

- [ ] Структура по слоям — НЕТ (нет app/, module/, interface/, bsp/, platform/, middleware/, docs/, tools/, tests/)
- [ ] Нет HAL в app/ — n/a (слоёв нет)
- [ ] Нет register access вне platform/ — НЕТ (stm32 modules)
- [ ] Нет CubeMX-кода вне platform/ — НЕТ (managed_components, build)
- [ ] Все периферии через интерфейсы — НЕТ (нет interface/)
- [ ] Нет циклических зависимостей — n/a
- [ ] Нет бизнес-логики в BSP/platform — n/a
- [ ] Модули с единственной ответственностью — ЧАСТИчно (stm32 modules; esp32 web_server god)
- [ ] Interfaces — declarations only — НЕТ
- [ ] Директория зависимостей правильная — НЕТ (главное: модули зависят друг от друга и от регистров)


## 9. Addendum 2026-12-11: bring-up STM32<->ESP link

Найденные и исправленные причины (проверено на железе ST-Link V2 + CH340 COM8):
1. stm32_firmware: неверные оффсеты RCC (AHB2ENR 0x4002101C->0x4002104C, APB1ENR1 0x40021024->0x40021058) — записи уходили в CIFR/reserved.
2. stm32_firmware: GPIOC_BASE 0x50000800 -> 0x48000800 (G4 AHB2).
3. PC10/AF8 (UART4_TX) на данном чипе сигнал на пин не выводит; рабочий вариант — USART3/AF7 (PC10=USART3_TX, PC11=USART3_RX), модуль переименован uart4->uart3.
4. R83 (STM32 PC10 -> ESP IO1): дефект пайки/резистора; после замены diag стабильно отдаёт поток 55 + эхо aa.
5. esp32_firmware: uart_set_rx_full_threshold(1); фикс таймаута чтения pdMS_TO_TICKS; диагностика убрана, пины TX=GPIO2/RX=GPIO1 по io.xlsx.
6. LED1-4 (PA4-PA7) задействованы как индикаторы линии: LED2=UART ready, LED3=TX latch, LED1=RX от ESP, LED4=RX-ошибки.


## 10. Addendum: прошивка STM32 через ESP (IAP)

- ROM-bootloader STM32G431RBT6 (LQFP64) не слушает USART3 (PC10/PC11) — по AN5094 USART3-загрузчик только в корпусе E (100 пинов). Sync через ESP молчит при исправных BOOT0/NRST.
- Реализован кастомный IAP: stm32_bootloader (8 КБ @0x08000000, вход по флагу в SRAM 0x20007000, протокол BEGIN/DATA/END поверх того же USART3, CRC32 образа). Приложение на 0x08002000/120K + VTOR.
- Кадры протокола: [AA][SEQ][TYPE][LEN][payload][CRC8]; ping-pong heartbeat 500 мс, веб-индикатор в вкладке STM32 (ESP 1.1.1).
- Проверено: POST /stm32/upload с stm32_firmware.bin -> OK за ~6 с, STM32 перезапускается в приложение, пинг-понг онлайн.
- USART3/AF7 (не UART4/AF8): на PC10 AF8 сигнал на пин не выводится (проверено edge-счётчиком ESP).


## 11. Addendum: лампы и USB-обновление

- LED3 (PA5, внешняя): горит постоянно при штатной работе (пинг-понг жив <2 с и нет свежих RX-ошибок).
- LED4 (PA6, внешняя): горит при ошибках (нет связи/устаревшие пинги/свежие RX-ошибки); в норме выключена. LED5 (PC6) — heartbeat по пингам. LED1/LED2 пока не задействованы.
- Обновление STM32 через USB-флешку: ESP (USB Host) читает /usb/stm32.bin -> IAP -> переименование в stm32.bin.done. Проверено на железе.
