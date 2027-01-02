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
  pin tables in README and docs/PCB.md ("Контролер antenna"). The pin table
  in docs/SPEC.md is the old stage 1 breadboard, kept as history.
- Firmware must start safe: STBY = LOW and all driver inputs LOW first.
- Do not block on `while (!Serial)`.

## Firmware architecture

Read docs/ARCHITECTURE.md (tasks, files, breadboard wiring, next steps) and
docs/PROTOCOL.md (BLE contract with ../penbot-host) before writing firmware.

## Build

```sh
pio run                 # build
pio run -t upload       # flash
pio device monitor      # Serial, 115200
pio test -e native      # tests on the PC, without the board
```

KiCad 10 projects: `hardware/controller-antenna/` (controller) and
`hardware/sensors/` (sensor board). Read docs/PCB.md before changing them.
