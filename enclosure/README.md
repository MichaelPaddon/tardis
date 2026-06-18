# ESP32-PoE-ISO + Adafruit Ultimate GPS enclosure

Parametric two-part case (base tray + lid) for the Olimex **ESP32-PoE-ISO**
and **Adafruit Ultimate GPS v3**, mounted side-by-side on standoffs.

## Process & material
- **JLCPCB MJF**, material **HP PA12-HP**, black-dyed.
- Chosen for ~100 °C usable temp (PoE dissipation), isotropic strength,
  no-warp on a ~110 mm part, and support-free internal features.
- ASA was the FDM runner-up (better UV, worse warp/iteration).

## Key dimensions
| | mm |
|---|---|
| Interior | 83.4 × 109.2 × 30.0 |
| Exterior | 87.4 × 113.2 × 34.5 (+ RJ45 protrusion, south) |
| Wall / floor / lid | 2.0 / 2.0 / 2.5 |
| Standoff height (airflow gap) | 12.0 |

## Layout
- Olimex **West**, GPS **East**. 10 mm board-to-wall and board-to-board gaps.
- **South** wall: RJ45 (proud) + vent slots.
- **North** wall: SMA bulkhead bore (Ø6.5) with anti-rotation flat + vents.
- **Lid**: two vent columns (incl. over the GPS antenna) + central spine.
- Boards are held on their screw standoffs only (no passive supports). Corner
  posts are tucked into the corners; `check_clearances()` verifies the boards
  clear them (min nominal gap 2.3 mm, worst-case after MJF tolerance 1.7 mm).

## Bill of materials
| Qty | Item |
|---|---|
| 3 | M2 brass heat-set insert (~Ø3.2 melt, ~4 mm) — Olimex |
| 2 | M2.5 brass heat-set insert (~Ø3.6 melt, ~5 mm) — GPS |
| 4 | M3 brass heat-set insert (~Ø4.0 melt, ~6 mm) — lid posts |
| 3 | M2 × (6–8) screw — Olimex |
| 2 | M2.5 × (6–8) screw — GPS |
| 4 | M3 countersunk (flat-head) screw — lid |
| 1 | SMA bulkhead jack + U.FL→SMA pigtail |

All standoffs/posts are **hollow through to the floor**: inserts melt in the
top, excess bolt length escapes down the bore (length-tolerant) and the bore
doubles as an MJF powder-escape/drain path.

### Insert installation (MJF PA12 — no drying)
PA12 is low-absorption (~1–1.5 % vs ~9 % for PA6), so heat-set inserts go in
fine **without oven-drying**. Process:
- Temperature-controlled iron, run **a bit hotter than ABS**, light pressure.
- **Go slow** — let heat conduct in over a few seconds; this locally drives off
  surface moisture (most of the benefit of drying) and avoids over-melting the
  low-viscosity nylon.
- **Tune on a sacrificial boss first** (print/order 1–2 spares).
- Let each insert **cool fully** before loading a screw.
- Minor cosmetic foam at the insert mouth is harmless.

## VERIFY ON A REAL BOARD before ordering
1. **RJ45 protrusion** — extracted footprint says the jack overhangs the PCB
   edge by **8.14 mm**, so it sits **~5.1 mm proud** of the outer south wall.
   `ESP_SOUTH` (1.0) trims this. Confirm against a physical board.
2. **RJ45 cutout window** — now *derived*: `RJ45_W = RJ45_BODY_W + 2·RJ45_CLR`
   and `Z = STANDOFF_H + PCB_T ± …`, giving 18 wide × Z 12.6–28.1 with the jack
   at Z 13.6–27.1 (1.0 mm margins, 2.9 mm lid headroom). The only number to
   verify is **`RJ45_BODY_H` (13.5 mm assumed)** from the LPJ4112CNL datasheet —
   the opening and box height follow from it. Verified by `_check` scripts:
   jack-vs-base interference = 0 mm³.
3. **SMA bore** — `SMA_D` 6.5; you specified SMC originally then SMA. Set the
   flat to match your connector's anti-rotation.
4. **Tall components** — RJ45 ~13.5 / electro caps ~11 assumed; `IH`=30 gives
   ~3 mm headroom under the lid. Check your board's tallest part.
5. **Insert melt diameters** — match `M2/M2_5/M3` dicts to the exact inserts
   you buy (brands vary).

## Regenerate
```
. ../.venv-cad/bin/activate      # cadquery 2.7
python enclosure.py              # writes base/lid .step + .stl
```
Edit parameters at the top of `enclosure.py`. Upload `base.step` + `lid.step`
to JLC (STEP preferred over STL for MJF).
