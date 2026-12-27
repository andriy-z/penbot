# Архів контролерів

Активна плата — `hardware/controller-antenna/`. Тут лежать попередні версії, на випадок повернення.

- `controller/` — колишня основна плата. Відкривається в KiCad прямо звідси.
- `controller-and-lite-2026-12-27.zip` — знімок до перенесення: основна плата, lite, спільна бібліотека `lib` і тодішній `docs/PCB.md`.

## Повернутися до основної плати

1. Закрити KiCad.
2. Перенести `hardware/archive/controller/` у `hardware/controller/`.
3. У її файлах `fp-lib-table` і `sym-lib-table` замінити `../../lib` на `../lib`.

Піни в неї інші, ніж в antenna: таблиця є в `docs/PCB.md`.

## Дістати lite

Розпакувати zip в окрему порожню папку й відкрити `hardware/controller-lite/controller-lite.kicad_pro`. Шляхи до бібліотеки там правильні.
