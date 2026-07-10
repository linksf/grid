# Particle Life LED Simulation — Design Spec

**Date:** 2026-07-10  
**Target:** ESP32-S3 + 16×16 WS2812B zigzag grid + FastLED  
**Status:** Approved for implementation planning

## Goal

A continuous “Particle Life” simulation on a 16×16 LED matrix: several color species of particles interact via a drifting attraction/repulsion matrix, move under Newtonian-style forces on a toroidal grid, and render with short motion trails.

## Decisions (from brainstorming)

| Topic | Choice |
|-------|--------|
| Density | Medium — ~48–64 particles |
| Trails | Short fade (`fadeToBlackBy`) |
| Affinity over time | Slow drift (±1 nudges, clamped −8…8) |
| Edges | Wrap (toroidal) |
| Species count | Drifts in 3–6 via particle recoloring |
| Species change | Population conserved — particles recolor into other/new species |
| Physics | Continuous positions + velocity (Approach 2) |
| Sketch | New file `firmware/particle_life.ino` (keep `kalidascope.ino`) |

## Hardware

- Board: ESP32-S3
- LEDs: WS2812B, GRB, data pin **12**
- Layout: 16×16 horizontal zigzag (even rows L→R, odd rows R→L)
- Brightness: modest default (~32), adjustable
- Library: FastLED only (no LEDMatrix / LEDSprites)

## Architecture

Each frame:

1. **Drift** — nudge affinity entries; occasionally recolor a particle (species count stays in 3–6).
2. **Forces** — pairwise interactions within sense radius; accumulate acceleration.
3. **Integrate** — velocity (friction + speed cap) and position; wrap into `[0, 16)`.
4. **Render** — fade buffer for short trails; plot each particle at nearest integer pixel; `FastLED.show()`.

```
┌─────────────┐     ┌──────────────┐     ┌─────────────┐     ┌──────────┐
│ Affinity &  │ ──▶ │ Force        │ ──▶ │ Integrate   │ ──▶ │ Fade +   │
│ species     │     │ accumulation │     │ v, pos, wrap│     │ plot LEDs│
│ drift       │     │              │     │             │     │          │
└─────────────┘     └──────────────┘     └─────────────┘     └──────────┘
```

## Data model

### Particle

```cpp
struct Particle {
  float x, y;      // continuous position in [0, MATRIX_SIZE)
  float vx, vy;    // velocity
  uint8_t color;   // species index 0..MAX_COLORS-1
};
```

- Array size: compile-time max (e.g. 64); active count ~48–64.
- All slots used (fixed population); species membership changes via `color` only.

### Affinity matrix

- `int8_t affinity[MAX_COLORS][MAX_COLORS]` with `MAX_COLORS = 6`
- Each value in **−8…8**
  - **Sign:** `>0` attract, `<0` repel, `0` no interaction
  - **Magnitude:** sense radius in pixels **and** force strength scale
- Includes self-affinity `affinity[i][i]`
- Only rows/columns for **active** species matter; inactive species ignored until reintroduced

### Palette

- Fixed table of 6 distinct `CRGB` hues mapped 1:1 to indices `0..5` (always the same color per index)
- A species is **active** iff at least one particle has that `color` index
- Inactive indices simply have zero particles until recoloring introduces them again

## Physics

### Distance

- Toroidal shortest-vector between particles A and B on the 16×16 wrap grid
- Interaction only if distance ≤ `|affinity[colorA][colorB]|` and affinity ≠ 0
- Skip `A == B`

### Force

- Direction: unit wrap-vector toward B if affinity > 0, away if < 0
- Magnitude: `FORCE_SCALE * |affinity| * (1 - d / r)` where `r = |affinity|` and `d` is wrap distance (linear falloff; zero at/beyond radius). Sign is applied only via direction.
- Accelerations summed per particle each frame
- No separate near-field collision force — overlap is allowed and resolved only at render (last write wins)

### Integration

- `v += a`
- `v *= FRICTION` (e.g. 0.85–0.95)
- Clamp speed to `MAX_SPEED`
- `pos += v`
- Wrap: `pos = fmod(pos + SIZE, SIZE)` (handle negatives)

## Species & affinity drift

### Affinity drift

- Every `AFFINITY_NUDGE_FRAMES` frames: pick **one** random cell `(i, j)` where both `i` and `j` are currently active
- Add −1 or +1 (50/50); clamp to [−8, 8]
- Default interval: on the order of 1–2 seconds at target FPS

### Species recoloring

- Every `RECOLOR_FRAMES` frames: select one random particle and change its `color` as follows:
  1. If active species count **< 3**: recolor onto an unused index (introduce a species)
  2. If active species count **== 6**: recolor onto a different **active** index only (may retire a species if it was the last member)
  3. If active species count is **3–5**: mostly recolor onto another active species; occasionally onto an unused index (introduce) or away from a singleton species (retire)
- Invariants: particle count fixed; active species count stays in **3–6**; indices always in `0..5`
- Default recolor interval: slower than affinity nudge (tens of seconds between recolors)

## Rendering

1. `fadeToBlackBy(leds, NUM_LEDS, FADE_AMOUNT)` — short trails
2. For each particle: `leds[XY((int)x, (int)y)] = palette[color]`
3. Overlap: last write wins (acceptable at medium density)
4. `FastLED.show()`

### XY mapping

```text
index = y * WIDTH + (y odd ? (WIDTH - 1 - x) : x)
```

## Tunables (sketch header)

| Symbol | Role | Starting ballpark |
|--------|------|-------------------|
| `NUM_PARTICLES` | Population | **56** (within medium 48–64) |
| `FORCE_SCALE` | Force multiplier | tune on device |
| `FRICTION` | Velocity damping | ~0.9 |
| `MAX_SPEED` | Speed cap (px/frame) | ~1.0–1.5 |
| `FADE_AMOUNT` | Trail length | ~32–64 |
| `AFFINITY_NUDGE_FRAMES` | How often matrix drifts | every few seconds |
| `RECOLOR_FRAMES` | How often a particle recolors | slower than affinity nudge |
| `BRIGHTNESS` | Global LED brightness | ~32 |

## Project files

- **Add:** `firmware/particle_life.ino` — full sketch
- **Unchanged:** `firmware/kalidascope.ino`
- **Docs:** this spec under `docs/superpowers/specs/`

## Out of scope

- Wi‑Fi / remote control
- Multiple simultaneous animation modes / pattern switcher
- Audio reactivity
- LEDMatrix / sprite libraries
- Persisting affinity state across reboots

## Success criteria

- Particles visibly cluster, orbit, and flee based on color relationships
- Chemistry and species mix change noticeably over minutes without a reset
- Motion reads as smooth streaks (short trails), not harsh teleporting
- Stable on ESP32-S3 at interactive frame rate (≥30 FPS) with ~64 particles
- Wrap edges produce continuous flow (no wall pile-ups)
