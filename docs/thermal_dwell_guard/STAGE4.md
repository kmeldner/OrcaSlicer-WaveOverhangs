# Thermal Dwell Guard — Stage 4 Specification: Calibration Model

**Status:** Part A (model) implemented; Part B (calibration test print + result entry)
implemented, not yet printed on a machine
**Placement:** `docs/thermal_dwell_guard/STAGE4.md`
**Relationship to SPEC.md:** refines SPEC §5 "Threshold vs flow" and §8 "Stage 4". Stages 1–3
carry forward unchanged; this stage only changes *when* the limit is reached.

---

## 1. Objective and non-goals

Stages 1–3 use one constant, `thermal_dwell_max_time`: the same safe dwell whether the filament
crawls at 0.3 mm³/s or ambles at 1.9 mm³/s. Physically the safe dwell **shrinks as flow falls**
(SPEC §5): slower flow brings less cold filament into the melt path per second, so the heat
front climbs further before anything is exchanged. Stage 4 lets the guard carry a per-filament
**calibration table** `(flow → safe seconds)` and accumulate *dwell fraction* against it.

**Non-goals (hard):**
- No change to scheduling (Stage 3), the flush sequence (Stage 2) or the reset rows (Stage 1).
- With an **empty table** the guard is byte-identical to Stage 3: `max_time` stays the limit.
- No runtime sensing. The table is produced by a calibration print and typed/stored once.

## 2. Model — dwell fraction (Part A)

Let `T(q)` be the safe dwell at volumetric flow `q`, taken from the table by **linear
interpolation in q**, clamped to the first entry below the table's lowest flow and to the last
entry above its highest. `T(q)` is only consulted for flow at or below `thermal_dwell_flow_threshold`
(row 1 of STAGE1 §4); faster flow is governed by the reset rows exactly as before.

The accumulator keeps, per episode:

- `acc` — slow-flow seconds, as before (reported in the markers, used by `--tolerance` checks);
- `frac` — **dwell fraction**: `frac += Δt / T(q)` for every slow move (row 1), and
  `frac += Δt / T_static` for non-extruding time inside an episode (row 7), where
  `T_static = T(lowest tabulated flow)` — static filament soaks at least as fast as the slowest
  flow we calibrated.

A flush is due when `frac ≥ 1` (Miner's rule: the damage fractions of segments at different
flows add). Resets (rows 4/5/6) and flushes zero both `acc` and `frac`. With an empty table
`T(q) ≡ max_time`, so `frac = acc / max_time` and the crossing condition is the Stage-3 one;
the implementation keeps the exact `acc ≥ t_max` comparison in that case so the output stays
byte-identical.

`thermal_dwell_max_time` remains meaningful as the **fallback** when the table is empty, and as
the documented "calibration placeholder" (SPEC §6).

## 3. Configuration

| Key | Type | Default | Unit | Purpose |
|---|---|---|---|---|
| `thermal_dwell_calibration_table` | coString | `""` | — | `flow:seconds` pairs separated by `;`, e.g. `0.5:45;1:70;2:120`. Empty = use `max_time`. |

Parsing is tolerant: whitespace ignored, pairs sorted by flow, entries with non-positive flow or
seconds dropped, duplicates collapsed (last wins). The parsed table is echoed back in the CONFIG
marker so the checker can reproduce it. Mode `comAdvanced`, same page/group ("Trigger") and
master-toggle gating as the other thermal options. It is wired through all five touchpoints of
SPEC §7 (declare, member, —, `Preset.cpp`, `Tab.cpp`/`ConfigManipulation.cpp`).

`// TODO: candidate for per-filament` applies to this key above all others — ASA, PETG and PLA
soak differently. v1 keeps it in print config beside its siblings.

## 4. Marker grammar (extends STAGE3 §7; keep stable)

```
;THERMAL_DWELL_CONFIG ... lookahead=<f> table=<q:t;q:t;...|none>
;THERMAL_DWELL_FLUSH_POINT id=<n> acc=<f>s layer=<n> z=<f> sched=<kind> early=<f>s frac=<f>
;THERMAL_DWELL_POINT id=<n> layer=<n> z=<f> acc=<f> sched=<kind> early=<f> frac=<f>
```

`frac` is the dwell fraction at the anchor (≥ 1 for a forced flush; for a scheduled one it is
the fraction at the break). With an empty table `frac = acc / max_time`.

## 5. Checker

`check_thermal_dwell.py` parses `table=` and `frac=`; its naive accumulator computes `frac`
with the same interpolation. Check 1a becomes: forced → `frac ∈ [1, 1 + tol]`; scheduled →
`frac ≥ 1 − lookahead / T_static`, `early ≤ lookahead`. The `acc`-vs-`max_time` test is kept
only when `table=none`. Everything else is unchanged.

## 6. Calibration print (Part B — the time ruler)

**What is measured.** For one filament and one flow `q`, how long continuous extrusion at `q`
can run before heat creep shows as a defect (a thin, broken or missing line). That time is
`T(q)`. The operator watches the print and stops it at the first defect, so the test does not
have to run on to a jam. It cannot rule a jam out: a test that locates a limit has to approach it.

**Test print.** `Calibration > Thermal dwell guard > Test print` builds the whole plate as
generated G-code (`CalibMode::Calib_Thermal_Dwell`, emitted in `GCode.cpp` the way the PA line
test is; the flat placeholder object on the plate is not printed). In printing order:

1. **Scale** (plain layout only) — tick marks and the elapsed seconds, printed in a column on
   the left.
2. **Reference witness** — one line whose flow steps up through the probe flows (default
   2 / 4 / 8 / 12 mm³/s, capped to the filament's maximum volumetric speed). It also leaves the
   melt zone freshly exchanged.
3. **Ruler** — one continuous extrusion at the constant flow `q`: long straight lines along X
   joined by short steps along Y, starting at the front (door) edge and advancing towards the
   back (flush) edge. The nozzle speed is constant, so path length is time. Two layouts:
   - **Time marks** (`time mark every` > 0, default 10 s): at every mark the line itself
     writes the elapsed seconds, as single-stroke digits standing on the line, without a
     retraction or a stop. Each digit is one walk over the seven-segment corners from its
     bottom-left to its bottom-right corner, so the ruled line is every digit's bottom bar;
     segments walked twice print bolder. A number starts exactly at its time. Passes span a
     fixed X length (`time per line` of straight travel, capped to the bed) and are spaced for
     the 3 mm digits (about 4 mm), so a line with digits takes longer than `time per line` and
     **the numbers, not the line count, are the scale**. A mark that would not fit before the
     end of a pass, or that falls due while a number is still being written, is left out.
   - **Plain** (`time mark every` = 0): every **time unit** takes exactly `time per line`
     seconds (default 20 s), the Y step included, so counting units gives the time. When one
     unit is longer than the bed, it becomes a narrow block of the fewest passes that fit, at
     solid line spacing. Units are `gap between lines` apart (default 0.2 mm, near solid). This
     layout holds roughly ten times more time on a bed than the marked one.
4. **Probe witness** — the same stepped-flow line straight after the ruler, with no retraction
   from the ruler start to its end. Compare it with the reference.

Line speed is `q / (line cross-section × flow ratio)`; the ruler uses the process line width at
the first layer height, on the bed. The print runs at the normal (other layers) nozzle
temperature and the filament's maximum fan speed unless a fan value is given. The dialog
switches the guard off for the test project, because the test measures the unprotected hotend.

**Markers** (keep stable):

```
;THERMAL_DWELL_CALIB_CONFIG flow=<f> line_time=<f> max_time=<f> units=<n> passes=<n> line_length=<f> pitch=<f> speed=<f> mark_interval=<f> marks=<n> probe=<q/q/...> fan=<n>
;THERMAL_DWELL_CALIB_PHASE name=<scale|reference|ruler|probe|end> [t=<f>]
;THERMAL_DWELL_CALIB_LINE n=<1..units> t=<seconds at the start of the line>
;THERMAL_DWELL_CALIB_MARK t=<seconds written by the line, starting here>
```

**Procedure.** Start with the highest slow flow (`flow_threshold`) and work down to the lowest
flow the prints produce. For each flow: print, stop at the first defect, read the last number
the line wrote before it (plain layout: the clean lines times the time per line, or the seconds
beside them). A print that reaches the end clean, with a probe witness matching the reference,
gives a **lower bound** (`T ≥ maximum time`).

**Result entry.** `Calibration > Thermal dwell guard > Enter result` takes the flow, the clean
time in seconds and whether a defect was seen, and merges `flow:seconds` into
`thermal_dwell_calibration_table` of the current process preset: 80 % of the clean time after
a defect, the full time for a clean run. A clean run at a time long enough for the user's
prints marks the flow as sustainable; `thermal_dwell_flow_threshold` may then be set just
below it (left to the user).

**Code.** `src/libslic3r/GCode/ThermalDwellCalib.{hpp,cpp}`: `plan_calibration()` is pure
(parameters in, move list out) and unit-tested in `tests/libslic3r/test_thermal_dwell_calib.cpp`
(`[ThermalDwellCalib]`); `emit_calibration_gcode()` and `make_calib_params()` are the
GCodeWriter / config adapters. Dialogs: `Thermal_Dwell_Test_Dlg`, `Thermal_Dwell_Result_Dlg`
in `calib_dlg.cpp`; `Plater::calib_thermal_dwell()`.

**Superseded.** The earlier design (a single-wall cylinder printed until extrusion fails) was
dropped: it ran to a jam by construction, and its height was a poor time scale.

## 7. Acceptance checklist

1. Slicer build succeeds.
2. Guard OFF: byte-identical to Stage 3.
3. Guard ON, empty table: byte-identical to Stage 3 apart from the appended `table=none` and
   `frac=` marker fields.
4. Guard ON with a table on the slow test model: flush count changes in the expected direction
   (a table stricter than `max_time` at the model's flows gives more flushes; a looser one
   fewer), `frac ≥ 1` on every forced point, checker passes with `--baseline`.
5. Unit tests: interpolation (inside, clamped both ends, single entry), empty table equals the
   constant model, mixed-flow episode sums fractions, static time uses `T_static`, parser
   tolerance.
6. SPEC.md §5/§6/§8/§10 and CLAUDE.md updated in the same commit.

## 7a. Known limitation surfaced by the table (all stages): single-move overshoot

STAGE1 §1 forbids move splitting, so a flush is anchored after the move that crossed the limit
and the real dwell overshoots by up to that move's duration. On the cantilever test model the
wave paths at 2 mm/s are single ~15 s extrusion moves: with the constant `max_time = 30 s` two
such moves land exactly on the limit, but with a table giving `T = 20 s` the crossing happens
mid-move and the flush lands at ~30 s (`frac ≈ 1.5`). The checker accepts an overshoot that
stays within the crossing move (its naive model confirms the limit was unreached before it).

For slow, long paths this margin can be a large fraction of the safe time. The natural fix is
**pre-emptive anchoring**: when the *next* move alone would carry the episode past the limit,
anchor the flush at the end of the previous move (any move end is a valid forced anchor) so the
limit is never exceeded, at the cost of flushing early by up to one move. It fits the Stage-3
scheduler (it is a one-move backward pull with a different trigger) and is the recommended
next refinement; it is not in Stage 4.

## 8. Out of scope for Stage 4

Per-filament placement of the thermal keys; proportional decay of `acc`/`frac` by exchanged
volume (STAGE1 §9); multi-material; a live print of the calibration test (§6) on the X1C.
