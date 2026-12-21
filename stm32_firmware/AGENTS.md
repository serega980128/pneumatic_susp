# STM32G431 (G4) — инструкции платформы

Общие правила, Session bootstrap, UART-протокол и решения устройства — в корневом `../AGENTS.md`. Открывай только файлы G4 (`stm32_firmware/**`, `stm32_bootloader/**`); исключение — задача про UART-протокол (`modules/link/` + `esp32_firmware/components/stm32_flasher/`).

## Железо и прошивка

- **МК:** STM32G431RBT6 (LQFP-64), bare-metal, модульная структура `stm32_firmware/modules/*` (main.c только инициализация/оркестрация), без HAL/RTOS.
- **Загрузчик:** кастомный IAP-загрузчик 8 КБ @0x08000000 (`stm32_bootloader/`), приложение — A/B слоты по 58 КБ: A @0x08002000, B @0x08010800, в каждом заголовок 512 Б (алигмент VTOR!) + образ 58880 Б макс (`stm32_firmware/`, варианты линкуются под базу слота). Страницы настроек 62/63 @0x0801F000 — вне слотов, OTA их не стирает. Вход в загрузчик — флаг в SRAM по адресу 0x20007000 (значение 0xB00710AD), ставит приложение по команде UPDATE_REQ от ESP. Детали: `../CHECKPOINT_2026-12-13.md`, модуль `stm32_bootloader/modules/slots/`.
- **ROM-bootloader STM32 по USART3 (PC10/PC11) в корпусе RBT6 (LQFP64) не работает** (AN5094: USART3 только в старших корпусах) — не тратить время на sync-переборы.
- **Сборка:** CMake/Ninja/gcc из `C:\ST\STM32CubeCLT_1.23.0`.
- **OTA STM32:** A/B — см. корневой AGENTS.md; `stm32.bin` собирает `stm32_firmware/tools/make_ota_package.py` (ABPK из двух образов A/B); обновление через веб `POST /stm32/upload` (ESP) или `stm32.bin` на USB-флешке (`usb_msc_ota`).

## Карта пинов G4 (дополнено 2026-12-20)

- **USART3 ↔ ESP:** `PC10=TX` (AF7) → R44 22 Ом → ESP `IO1` (UART1_RX); `PC11=RX` (AF7) ← R83 22 Ом ← ESP `IO2` (UART1_TX). 115200 8N1, FIFOEN. Не UART4; на PC10 AF8 (UART4_TX) сигнал на пин не выходит. R83 (PC10→ESP) — пайка критична, замер по пэдам не показывает холодный контакт.
- **SWD:** `PA13=SWDIO` (X19.6), `PA14=SWCLK` (X19.8). X19 (2×4): 1/3=3.3V, 2=`NRST` (PG10), 4=`BOOT0` (PB8), 5/7=GND, 6=SWDIO, 8=SWCLK.
- **Сброс/BOOT от ESP:** ESP `IO10` → R64 1к → Q1 BSS138 → `NRST` (IO10=1 = сброс, IO10=0 = run); ESP `IO11` → R65 1к → `BOOT0/PB8` (IO11=0 — пользовательский загрузчик @0x08000000, IO11=1 — ROM bootloader).
- **Прочее:** FDCAN1 PA11/PA12 (AF9); I2C3 PC8/PC9 (MCP23017@0x21, MPU6050@0x68); TIM1 CH1–CH4 PC0–PC3; ADC1_IN14 PB11; U6 (CD74HC4067) — ADC-мультиплексор; LED/зуммер/SERVICE (PA3/LED2 PA7).

## Тактирование и UART G4 (дополнено 2026-12-20)

- HSI 16 МГц → SYSCLK 16 МГц; AHB /1, APB1 /1, APB2 /1 → `PCLK1=PCLK2=16 МГц`; SysTick 16 МГц (1 мс); TIM1/TIM7 16 МГц.
- HSE 8 МГц на плате есть, но не настроен; PLL не настроен; переход на HSE/PLL — Ф6 «по необходимости».
- USART3: `BRR=139` при 16 МГц → 115200 8N1.
- RCC G431: AHB2ENR=0x4002104C, APB1ENR1=0x40021058; GPIOC=0x48000800.
- FDCAN тактирование: RCC_APB1ENR1 FDCANEN бит 25, RCC_CCIPR FDCANSEL[25:24]=PCLK1 (0b10), PA11/PA12 AF9; 500k при PCLK1=16МГц: NBTP=(1<<25)|(1<<16)|(12<<8)|1.
- RTC_BASE=0x40002800, BKP0R=+0x100 (флаг переноса данных через reset не понадобился — используется SRAM).

## Сборка и прошивка STM32 (дополнено 2026-12-20)

- **Сборка:**
  `$env:PATH = "C:\ST\STM32CubeCLT_1.23.0\GNU-tools-for-STM32\bin;C:\ST\STM32CubeCLT_1.23.0\CMake\bin;C:\ST\STM32CubeCLT_1.23.0\Ninja\bin;$env:PATH"`
  `cmake -S stm32_firmware -B stm32_firmware/build -G Ninja`
  `cmake --build stm32_firmware/build`
  Результаты: `stm32.bin` (ABPK OTA), `stm32_slotA_full.bin`/`stm32_slotB_full.bin` (recovery с заголовком слота), `stm32_firmware_A.bin`/`_B.bin` (сырые образы под слоты, без заголовка).
- **Прошивка ST-Link (CubeProgrammer CLI, UR + NRST):**
  `STM32_Programmer_CLI -c port=SWD freq=400 mode=UR reset=HWrst -d <bin> <addr> -v -rst` — ОДИН `-w`/`-d` на вызов; bootloader 0x08000000; recovery слота A: `stm32_slotA_full.bin` @0x08002000; слот B: `stm32_slotB_full.bin` @0x08010800. Перед запуском остановить все `openocd` (`Get-Process openocd`).
- **OTA STM32:** `stm32.bin` через веб `POST /stm32/upload` или USB-флешку.
- **MCP для G4:** `mcu-docs` + `openocd` (конфиг `stm32_firmware/openocd-mcp.json`, SVD `C:\ST\STM32CubeCLT_1.23.0\STMicroelectronics_CMSIS_SVD\STM32G431.svd`, ELF `stm32_firmware/build/stm32_firmware_A.elf`). `allow_flash_erase=false`.

## Запретные зоны G4

- Не править вручную `startup_*.s` и содержимое `build/`.
- Не менять Option Bytes G4 (RDP, BOR, nBOOT, WDG и т.п.) — только чтение.
- Не выполнять массовое стирание Flash (STM32 mass erase, chip erase); прошивать только целевой образ/слот.
- Не использовать ROM-bootloader по USART3 (см. выше).

## Грабли STM32 (уже наступили, не повторять)

- **STM32G431: нет BKP SRAM!** 0x40002C00 — несуществующий адрес (HardFault, bootloop). Журнал живёт в CCM SRAM 0x10000000 (CPU-only, тёплый reset переживает, снятие питания — нет). Не путать с F4/G0.
- **IWDG G4:** PR — код делителя (0=/4, 1=/8, 2=/16, 3=/32, 4=/64), НЕ значение делителя. Для 4 с: `PR=4`, `RLR=2000`. `PVU/RVU` не сбрасываются, пока IWDG не запущен: сначала `KR=0xCCCC`, потом unlock `0x5555` и настройка.
- **CubeProgrammer CLI (ST-Link):** ОДИН `-w file addr` на вызов. Несколько `-w` в одной команде пишут неверно (даже с `-v verified`). Проверять запись чтением (`-r32`) или одноразово. UR-режим (ST-Link) работает с подключённым NRST.
- **FDCAN у STM32G431** (FDCAN1 @0x40006400, FDCAN_CONFIG @0x40006500 (CKDIV), **SRAMCAN_BASE @0x4000A400** — не 0x4000AC00! — фиксированный формат: 0x000 28 std filters×4Б, 0x070 8 ext×8Б, 0x0B0 RXF0 3×72Б, 0x188 RXF1 3×72Б, 0x260 TEF 3×8Б, 0x278 TX 3×72Б, всего 0x350) — НЕ Bosch M_CAN-смещения: RXGFC@0x80, XIDAM@0x84, HPMS@0x88, RXF0S@0x90, RXF0A@0x94, RXF1S@0x98, RXF1A@0x9C, TXBC@0xC0, TXFQS@0xC4, TXBRP@0xC8, TXBAR@0xCC, TXBCR@0xD0, TXBTO@0xD4, TXBCF@0xD8, TXBTIE@0xDC, TXBCIE@0xE0, TXEFS@0xE4, TXEFA@0xE8 (у ST нет SIDFC/RXF0C/RXESC/TXESC/NDAT1/2). Драйвер `fdcan.c` переписан под эту карту + accept-all std-фильтр→FIFO0 (polling RXF0S/RXF0A, без IRQ), внутренний loopback self-test проходил (TX+RX+данные+возврат в normal).
- **Link-кадр журнала (общий с ESP):** LEN — 1 байт (≤255), STM32 `s_payload_buf[240]`, ESP `s_fl_pl[240]` → одна страница журнала ≤ 7 записей (1+7×32=225 Б); длинные ответы резать/пагинировать. ESP-фреймы включают CRC всегда (`f[5]`/`f[4]`), для len=0: `crc8_up(link_crc8(seq,type),0)`.
- **`adc_current_tare()`** требует уже инициализированного ADC — вызывать после `adc_init()`.
- **PC5 и peak&hold клапанов:** у STM32G431 на PC5 **нет TIM3_CH2** (TIM3_CH2 = PA4/PA7/PB5/PC7; у PC5 из таймеров только TIM1_CH4N, занят PASM CH4). Старый `AF2`-код оставлял пин мёртвым → U10 (BTS6143D) не включался. Сейчас PC5 — GPIO + программный PWM в `TIM7_IRQHandler` (IRQ55): **350 Гц, 20 шагов** (TIM7 @7 кГц, ARR=2284), peak 100% **300 мс**, hold **40%** обычно и **45%** при работающем компрессоре (`compressor_permit()/valve_a()`); при включении нового клапана/старте rail duty снова 100% на 300 мс. Runtime-подстройка: `valves_pwm_config(freq,hold)` / `POST /stm32/pwm?freq=&hold=` (LINK 0x4E; hold=0 — сброс). Крупные катушки GPB0/1/3: ~1.35–1.65 А на 70% (углы ~0.35 А); **для рекуперации при high-side ШИМ обязателен внешний диод GNDPWR→12V_valve** (D17…D33 — низкосторонние flyback, не работают при закрытом BTS!). Владелец поставил 3×1N5408 (аноды X17.15/16, катоды X17.7/8) — дребезг больших катушек ушёл; на 40% RECV+PILOT 618 мА / тройка 1148 мА, 35% на грани, 30% срывается. BTS6143D IN активен низким уровнем (замыкание IN на GND = ON), поэтому Q19 инвертирует: PC5 high = ON. 500 Гц/30% и 85% с малым OFF дают рваные импульсы/дребезг штока — BTS ton/toff 250–500 мкс; 1 кГц не использовать. Монитор тока: OVC 0.9 А/выход Classic, **1.8 А/выход VAG** (соленоиды ~1.5 А); при повторном peak settle монитора сбрасывается на 300 мс.
- **VAG (2026-12-20):** один датчик давления в галерее — ресивер читать через GPB3 (открыть → пауза → `adc[12]` → закрыть; сейчас on-demand по `compressor_request_eff()`), углы — через `UP_*` в `control.c` (периодически в покое); при открытом ресивере/RUN — живой датчик. Ручные `up/dn` углов и `FAX/RAX/ALL` идут через `valves_apply_buttons()`; в `main.c` её нельзя звать каждый круг (в VAG затирает `s_vag_up/dn` от control — вызывать только при смене маски кнопок, включая remote). `12V_power` через U10 питает все катушки: предохранитель 3 А мал (≥5–10 А slow), пик 300 мс на 2 VAG-катушки >3 А.
- **Мастер калибровки (проверен 2026-12-18 с одним датчиком C_RR)**: цепочка `/stm32/calib/*` работает: MIN/MAX-циклы открывают нужный клапан (MIN=DOWN, MAX=UP + компрессор), точки пишутся, `valid=0xFFF` → `calibrated=1`, профили и нули давлений переживают `/stm32/reset`. При `calibrated=1` control активен и в SERVICE (цель = профиль[1]+svc_offset, с гейтом LIFT_DROOP: угол на крайней точке raw при давлении ≤0.5 бар → ошибка 32 и клапан не трогается). Для отключения управления на стенде: `POST /stm32/calib/ctrl?db=255&ramp=12`; перед реальной калибровкой сделать factory reset (`POST /stm32/factory`) — тестовые точки/профиль остаются в настройках.
- **Номера IRQ сверять по CMSIS/RM**, а не по памяти и не по файлу startup: наш startup был от другого варианта G4 — таблица от IRQ47 сдвинута на +3 (LPDMA1/FMC/ADC3/SAI1), TIM6_DAC стоял на позиции 73 вместо 70 (аппаратный IRQ54) — зуммер молчал. Таблицы обоих startup исправлены 2026-12-14 под G431 CMSIS (IRQ47–63: reserved/LPTIM1/SPI3/UART4/TIM6_DAC@54/TIM7/DMA2/UCPD1); таблицы обоих startup исправлены и загрузчик перепрошит в железе 2026-12-14 (проверено: приложение грузится через новый загрузчик, линк жив).
- **ST-Link для STM32** надёжен в UR-режиме (нужен провод NRST). Фоновый OpenOCD (GDB) эксклюзивно держит пробу по USB — CubeProgrammer получает DEV_CONNECT_ERR/access, пока сервер жив. Перед прошивкой останавливать все openocd (`Get-Process openocd`, background_process stop). Диагноз «ESP держит NRST» оказался ложным — сначала проверять процессы на ПК.
- **Мультиплексор U6 (CD74HC4067)** — входы напрямую на 5 В при Vcc=3,3 В не коротить: вероятная причина гибели чипа 2026-12-12 (I0 мёртв, при sel12/sel13 открываются оба I12+I13). На новом чипе входы тестировать только через резистор/делитель.
- **RCC G431 проверено по libopencm3/CMSIS:** I2C3EN = APB1ENR1 бит30 (бит22 = I2C2!), I2C3_BASE=0x40007800, RXDR=+0x24, TXDR=+0x28. Базы/биты не по памяти — сверяться с хидером.
- **I2C-шина:** ведомый (MCP23017/MPU) после сброса MCU посреди транзакции может зависнуть, держа шину; без recovery цикл встаёт навсегда. Bit-bang I2C: короткий SCL-таймаут + 9-клок recovery при ошибке; кнопк polling троттлится, клапаны пишутся только при изменении, IWDG 4 с страхует от зависания цикла.
- **Мультиплексор U6 повреждён (2026-12-12), новый заказан:** I0 мёртв; стоит бодж владельца пин 9→18 (нога 18 поднята с GNDA) и remap `sel=13` для ch0 в `stm32_firmware/modules/adc/adc.c:81` (активен в залитой прошивке). Симптом: X7/X16 дёргают оба C_FR и P_RESEIVER, X9 — только C_FL; КЗ 18–19 нет, маппинг в коде везде тождественный — гипотеза: внутри чипа sel12/sel13 открывают оба I12+I13. STM32 все прочие каналы видит. После замены чипа: убрать перемычку, вернуть `sel = ch`, перепрошить, проверить X7/X16 по отдельности. Детали: `../CHECKPOINT_2026-12-12.md`.
- **GDB inferior-вызовы функций (`call`)** могут оставить PRIMASK=1 после detach: SysTick мёртв, s_ms заморожен, ресинк парсера и LED-логика по времени дохнут при живой связи. Предпочитать halt+read/poke; после вызовов проверять `$primask=0`. Страховка в коде: `cpsie i` в начале link_poll.
- **STANDBY:** STM32 спит до пробуждения (EXTI кнопок MCP23017, UART от ESP, рост напряжения). Wake-on-CAN — позже, когда CAN будет подключён к авто (сейчас CAN может быть не подключён).
