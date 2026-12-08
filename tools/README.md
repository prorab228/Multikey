# Serial-монитор

Два способа посмотреть вывод платы:

## 1. Готовые .cmd (двойной клик)

| Файл | Порт | Скорость | Куда пишет лог |
|---|---|---|---|
| `monitor-c3.cmd` | COM3 | 115200 | `logs/c3.log` |
| `monitor-old.cmd` | COM4 | 921600 | `logs/old.log` |

Порт и скорость при необходимости поправьте в `.cmd` или запустите
`serial-monitor.ps1` вручную.

## 2. PowerShell

```powershell
# C3: слушать до Ctrl+C, писать в logs\c3.log
.\tools\serial-monitor.ps1 -Port COM3 -Baud 115200 -NoReset -Log logs\c3.log

# C3: записать 30 секунд и выйти
.\tools\serial-monitor.ps1 -Port COM3 -Baud 115200 -NoReset -Log logs\c3.log -Seconds 30

# старый MultyKey / ESP8266
.\tools\serial-monitor.ps1 -Port COM4 -Baud 921600 -Log logs\old.log
```

`-NoReset` не дёргает DTR/RTS — иначе ESP32-C3 может уйти в reset или
download. Для старых плат с USB-UART этот флаг можно не указывать.

## Важно

Порт может быть открыт только одним процессом. Закройте Serial Monitor
в Arduino IDE (или другой терминал), прежде чем запускать скрипт, и наоборот.

## Что смотреть в выводе C3

```
KEY : FF 8C A6 4A 98 F8 CA 96
ID  : 878082202 (0x3456789A), version 0x12
NUM : 878082202
DIAG: dt=40.0us swing=345 edges=500 cells=639
```

- `KEY` — 8 байт в формате MultyKey;
- `DIAG dt` — реальный период опроса АЦП (норма ~40 мкс);
- `DIAG swing` — размах огибающей (десятки-сотни; 0 — детектор молчит);
- `edges/cells` — сколько фронтов и полубитов восстановлено.

Команды в Serial Monitor:

| Команда | Что делает |
|---|---|
| `d` | выгрузить сырые отсчёты АЦП (каждый 4-й) |
| `h` | выгрузить восстановленные полубиты |
| `f` | переключить скважность поля 50 % → 25 % → 12.5 % |
