# Smart Bathroom Light

CH32V006 controller driving a 12 V WS2811 strip with presence (door reed + microwave radar), ambient-light (LDR) and a single push button.

## Layout

```
firmware/        PlatformIO project (platformio.ini, src/main.cpp)
docs/            GitHub Pages site
docs/simulator/  Browser simulator of the firmware logic
blog/            Wix blog post body (HTML)
```

## Build and flash

```bash
cd firmware
pio run               # build
pio run -t upload     # flash via WCH-LinkE (requires `wlink` on PATH)
```

Confirm the board ID with `pio boards ch32v` and adjust `platformio.ini` if needed.

## Pinout

| Function | Pin |
|---|---|
| WS2811 data (via 74AHCT125 + 330 Ω) | PC6 |
| RCWL-0516 OUT | PC5 |
| Reed switch (pull-up, LOW = closed) | PC4 |
| Push button (pull-up, LOW = pressed) | PC7 |
| LDR divider | PA2 (ADC) |
| WCH-LinkE SWIO | PD1 (reserved) |

Verify against your package's datasheet.

## Behaviour summary

- Door opens → light fades on (Day or Amber, from LDR).
- Door closes while on → occupancy locks on until the door opens again.
- Motion just after close → locks on.
- Door open and no motion for 30 s (and not locked) → fades off.
- Short press → next look (off → on in the current look; after Rainbow, press turns off).
- Long press (2 s) → bypass on/off (light stays on, sensors ignored, strip blinks twice).

## Tuning

Edit the constants at the top of `src/main.cpp`: `NUM_ICS`, `COLOR_ORDER`, timeouts, LDR thresholds, brightness, and the WS2811 `T*_NOPS` timing values (calibrate with a logic analyser at 48 MHz).

## Licence

Hobby project. Use at your own risk; mains and high-current wiring should be done by a qualified person.
