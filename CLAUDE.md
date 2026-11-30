# penbot — instructions for Claude

Two-wheeled pendulum robot on a Seeed XIAO nRF52840. See README.md and
docs/SPEC.md for hardware, pins and stages.

## Language

- **Code is English only**: identifiers, comments, Serial output, string
  literals, comments in `platformio.ini` / `.gitignore` / SVG source, and
  git commit messages.
- **Docs for people are Ukrainian**: README.md, docs/SPEC.md, visible labels
  in diagrams (docs/img/*.svg). Chat with the user in Ukrainian.

## Style

- The owner is a beginner: prefer simple, readable code with short
  explanatory comments over "industrial best practice" abstractions.
  Reference project for style: ../co2check (same controller).
- Pins and constants live in `include/config.h`; keep them in sync with the
  schematic in `hardware/` and the pin table in README/SPEC.
- Firmware must start safe: STBY = LOW and all driver inputs LOW first.
- Do not block on `while (!Serial)`.

## Build

```sh
pio run                 # build
pio run -t upload       # flash
pio device monitor      # Serial, 115200
```

KiCad project is KiCad 10 (`hardware/penbot.kicad_pro`); edit it there, not
in the old ../xiaoPCB folder.
