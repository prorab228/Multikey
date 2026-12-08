# OneWireHub (minimal subset)

This directory contains a minimal, modified subset of
[OneWireHub](https://github.com/orgua/OneWireHub) version 2.2.3.

It is used only for Dallas (DS1990/DS2401) **emulation** on ESP32-C3:
`OneWireHub` + `OneWireItem` + `DS2401`. The rest of the library's device
classes are not included.

## Modifications

- `platform.h`: in the ESP32 branch, `microsecondsToClockCycles()` is
  redefined as `((a) * 160L)`. On Arduino-ESP32 3.x it is a runtime
  function (`getCpuFrequencyMhz()`), so the `constexpr` timing literals in
  `OneWireHub_config.h` do not compile with GCC 13. ESP32-C3 runs at
  160 MHz by default.
- Unused device sources (DS2430, DS2431, DS2502, ...) are not copied; some
  of them fail a static assert on the C3 address space.

## License

GNU GPL v3 — see [LICENSE.md](LICENSE.md). This is why the whole MultyKey
project is distributed under GPLv3.
