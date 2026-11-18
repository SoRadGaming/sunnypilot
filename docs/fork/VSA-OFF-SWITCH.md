# The driver's VSA OFF switch (push20)

HONDA_ACCORD_9G_AU only. Owner decision 2026-11-18, **option A**: when the driver switches VSA off, openpilot still
disengages and still refuses to engage while VSA is off - upstream's rule - but it says so calmly, MADS lane keeping
pauses and comes back by itself, and the brake ceiling goes back to 320 when VSA is on again. Anything that is not
clearly the driver's switch behaves exactly as push19, and a VSA fault indication during a switch episode ends it with
push19's end state (section 6a).

Times below are seconds from each route's first carState. Notation bB.k = byte B, bit k (k=7 the MSB), which is also
the DBC start bit 8B+k.

## 1. What the driver gets

| | push19 (route 191, 2026-11-17) | push20 |
|---|---|---|
| openpilot engaged when VSA OFF is pressed | "TAKE CONTROL IMMEDIATELY / Electronic Stability Control Disabled", the looped critical sound, the red alarm for the last half second, disengaged after 3 s | "openpilot will disengage / VSA switched off" with one prompt, disengaged after the same 3 s with one disengage chime |
| only MADS engaged (route 191's case) | the same alarm, then MADS **off** | one prompt, "VSA Off / Lane keeping paused until VSA is on"; MADS **paused** (dashed lanes) and back on by itself when VSA is on |
| the dash | "Steering Required" lamp and a chime from the EPS-LKAS board (0x500 STEERING_REQUIRED) | nothing: no alert carries a visual, so 0x500 STEERING_REQUIRED stays 0 |
| while VSA stays off | nothing, until a press: "openpilot Unavailable / Electronic Stability Control Disabled" and a refuse | a silent banner "VSA Off / Turn VSA back on to use openpilot"; a SET or LKAS press: "openpilot Unavailable / VSA Off: Turn VSA On to Engage" and one refuse |
| LKAS while VSA is off | refused | MADS paused by the switch: a press turns it off (disengage sound); MADS off: a press arms it paused (one refuse, the calm text), and it resumes by itself when VSA is on |
| SET while VSA is off, unified engagement mode on | refused, MADS stays off | the same: refused, MADS stays off (a refused SET does not arm it) |
| VSA back on inside openpilot's 3 s | openpilot stays engaged | the same |
| brake ceiling | 255 from the press **to key-off** | 255 while VSA is off, **320 again** when it is on - to a request that earns it again (a brake beyond the old ceiling still running then keeps 255 until it eases) |
| VSA back on | engage again by hand | MADS resumes by itself; openpilot needs SET/RES as always |
| a VSA fault indication while VSA is off by the switch | - | push19's end state: brake320 latched to key-off, upstream's texts; a MADS paused by the switch is switched off with push19's "TAKE CONTROL IMMEDIATELY / Electronic Stability Control Disabled" alarm and never resumes by itself; openpilot's soft disable, if still running, carries on as push19's |

Every sound belongs to a press or an event: the AlertManager no longer brings the prompt, or a press's refuse, back
after another sounding alert (route 191's three LKAS presses: prompt, disengage, refuse, disengage).

Nothing on any bus changes. 0x1A4 still reaches the radar and the camera untouched, so CMBS sees the real VSA state;
the radar's stand-down 0x1A6 is byte-identical to push19's (section 5); panda and both boards are unchanged.

## 2. The signals

| signal | where | sender | meaning |
|---|---|---|---|
| `ESP_DISABLED` | 0x1A4 `VSA_STATUS` b3.4 (`28\|1@0+`) | VSA | the VSA OFF lamp: toggles on each long press and stays set; also lit by the start-up bulb check from the VSA's first frame. `carState.espDisabled` is this bit, unchanged. |
| `VSA_TOGGLE` (new) | 0x1A6 `SCM_BUTTONS` b0.4 (`4\|1@0+`) | SCM | the VSA OFF button, high only while held |
| `VSA_MODE_PULSE_B4_3` (new, logged only) | 0x1A4 b4.3 (`35\|1@0+`) | VSA | ~100 ms pulse starting ~20 ms before each switch edge |
| the fault guard | 0x1A4 b2.2, b2.3, b3.3, b6.0, b4.0 (from the VSA's first frame); b3.5, b3.6, b3.7, b4.1 and 0x1EA b6.2 (after the start-up window); `accFaulted` (0x1B0 BRAKE_ERROR, after the window); `carStateSP.vsaFault`, `vsaStoredFault`; the VSA fault monitor raising | VSA | any of them: not the switch |

`VSA_TOGGLE` is in `_nidec_scm_group_a_elesys.dbc`, the pulse in `_honda_elesys_base.dbc`; both fragments are imported only
by `honda_accord_au_2015_can.dbc`. The generated DBC is built in memory at import (`opendbc/__init__.py`), so only the
sources change.

## 3. The rule (`opendbc/sunnypilot/car/honda/vsa_switch.py`)

`carStateSP.vsaOffSwitch` (cereal `CarStateSP @7`, mirrored in opendbc's `structs.CarStateSP`) is True from an
ESP_DISABLED rising edge until ESP_DISABLED reads clear on two fresh 0x1A4 frames, when at the edge:

1. the VSA's start-up window is over (5 s from its first frame, restarted after a 0.5 s silence - `VsaFaultMonitor.settled`);
2. 0x1A6 is fresh and `VSA_TOGGLE` has been held **0.25-1.5 s** (or was released at most 0.2 s before the edge after a hold of at least 0.25 s - a frame-phase tolerance);
3. no fault indication from the guard above, on that frame or at any time earlier in the drive.

A fault indication at any time ends a confirmed episode at once and blocks every later confirmation for the rest of
the drive. ESP_DISABLED set without an edge (the bulb check, frames resuming after a silence) is never the switch.
It is decided on the edge frame itself, before brake320 reads it. Windows are counted in CarState frames (100 Hz), as
in `vsa_fault.py`; the module never raises, and if it ever did it would read "not a switch" for the rest of the drive.
Each confirm, unconfirmed edge, fault drop and clear logs one `vsaswitch:` line in errorLogMessage (in the qlog).

Why two ECUs: the button bit comes from the SCM, ESP_DISABLED from the VSA. A VSA fault that lit ESP_DISABLED by itself
would also have to land 0.25-1.5 s into a deliberate button hold, with none of the ten fault bits, BRAKE_ERROR or the
inertial-invalid bit up, to be taken for the switch - and even then openpilot still disengages (only the words differ)
and the brake ceiling is 255 while the bit is set.

## 4. The evidence

**Route 06 (comma_logs 00000006).** Press held 0.80 s; ESP_DISABLED set 0.53 s into it, button still down (565.5 s).
A second press 0.28 s after the release; ESP_DISABLED clear 0.53 s into it (566.6 s). No fault bit.

**Route 191** (push18 on the car, whose VSA paths equal push19's):

| | OFF | ON |
|---|---|---|
| press | 511.875, 17 km/h, braking for a red light | 536.601, 73 km/h |
| hold | 0.855 s | 0.754 s |
| ESP_DISABLED edge | 512.407, **0.532 s into the hold**, button still down (released 0.323 s later) | 537.133, **0.531 s**, still down (released 0.222 s later) |
| b4.3 pulse | from 0.019 s before the edge, 0.099 s long | from 0.020 s before, 0.101 s long |

No fault bit after 5 s anywhere in the route; vsaFault, vsaStoredFault and accFaulted False throughout. Only MADS was
engaged (the brake had disengaged openpilot 6.4 s earlier): the alarm, the board's Steering Required lamp and chime
(0x500 STEERING_REQUIRED for 1.5 s), then the driver's LKAS presses (one disengage, two refuse) were all openpilot's and
the board's. Car-side only the VSA's own state bits moved: no radar, CMBS, EPS or camera reaction (STEER_STATUS 0 on
every frame). brake320 latched 255 on the edge frame and kept it to key-off.

**All four edges came 0.530-0.532 s into the hold**: the VSA acts on a ~0.5 s long press. The 0.25-1.5 s window has a
wide margin both ways; a tighter one buys nothing, because the fault guard is separate.

**Every route on disk** (push20's own `VsaFaultMonitor`, `VsaSwitchMonitor` and `Brake320Fallback`, at 100 Hz, over the
210 routes with full-rate 0x1A4): exactly **two** ESP_DISABLED rising edges after the start-up window - routes 06 and
191 - both classified as the switch (0.53 s, button held, pulse seen); **none unconfirmed**. No VSA fault ever set
ESP_DISABLED: the live episodes (110, 112, 155, 158) and stored starts (111, 113) still latch brake320 exactly as before.
Route 84 shows the cost of the strict guard: its older b3.5 + b4.1 lamp state (braking worked) would have blocked a
switch confirmation there - push19's behaviour, not a hazard.

## 5. The radar's 0x1A6 stays push19's

The ACC stand-down re-sends the car's `SCM_BUTTONS` to the radar with `MAIN_ON` 0, copying every DBC signal. Defining
`VSA_TOGGLE` would have started copying the button through, so `hondacan.create_scm_buttons_no_cruise()` forces it to 0
(owner decision 2026-11-18) - the only change in the stand-down path. Proof:

* every 0x1A6 of routes 06 and 191 - 103,690 frames, the 161 with the button held among them - through push19's and
  push20's CarState parse and stand-down packer: identical bytes on every frame;
* `test_vsa_switch.py`: the fixture's frames against push19's own output (computed with push19's code and DBC), random
  frames with the button held, and the 40 frames openpilot actually sent the radar during route 191's two presses;
* without the zeroing line the button bit would reach the radar (the test checks the line is load-bearing).

Stock ACC mode forwards the car's own 0x1A6 and is untouched.

## 6. What each layer does

| layer | change |
|---|---|
| opendbc `carstate_ext.py` | runs `VsaSwitchMonitor` after `VsaFaultMonitor`, sets `carStateSP.vsaOffSwitch`, hands it to brake320 |
| brake320 (`brake_ceiling.py`) | espDisabled with the switch is no latch: `Brake320Fallback.hold` = `vsaOffSwitch`, and `ElesysBrakeCeiling` uses 255 while it holds (the walk-down from 320 mid-brake is the latch's: 320 -> 288 -> 256 -> 255), 320 after. The hold ends when ESP_DISABLED reads clear, not when the flag drops with it still set (a 0x1A4 silence restarts the start-up window; the hold keeps 255 until espDisabled latches). A hold that ends under a request earning more than 255 keeps 255 until the request no longer does (`ElesysBrakeCeiling.post_hold`), so 320 never returns as a 65-count step mid-brake. Unconfirmed espDisabled, vsaFault, vsaStoredFault, accFaulted and a monitor error latch as before; a fault during the hold latches. customReserved14's `ceilingCounts` shows 255 during the hold (and the post-hold wait) with `vsaFallback` False; `hondabrake hold=...` / `hold released` lines in errorLogMessage |
| openpilot (`vsa_off_alert.py`, `selfdrived.py`) | upstream's `espDisabled` stays in `events` (soft disable, no entry); with the flag, the SP events `vsaOffSwitch` (calm SOFT_DISABLE / NO_ENTRY / silent PERMANENT), `vsaOffAnnounce` (the one prompt when only MADS was engaged) and `vsaOffDisengaged` (the disengage chime) are raised, and upstream's `espDisabled` alerts are dropped - also any already in the AlertManager. The episode's one-shot alerts (the prompt, the disengage chime's banner, a press's refuse) come off when a new sounding alert arrives and when the episode ends, so the AlertManager never replays them. `vsaOffFault` and the carStateSP pairing: section 6a |
| MADS (`mads.py`, `state.py`) | `silentVsaOff` pauses MADS (the `silentDoorOpen` pattern, on `GEARS_ALLOW_PAUSED_SILENT`); with openpilot engaged MADS follows openpilot's soft disable and lands paused; it resumes through the ordinary silent resume when VSA is on. While `silentVsaOff` is raised, unified engagement mode does not arm MADS on a refused SET/RES (`block_unified_engagement_mode()`); an LKAS press still does |
| EPS-LKAS board, BLR, panda | unchanged (no visual alert on the calm path, so no 0x500 STEERING_REQUIRED; the fault ending's alarm is push19's and does carry it) |

## 6a. When the episode ends some other way

**A fault indication.** `vsa_switch.py` drops the flag on the first frame any guard indication appears (or the VSA's
frames stop for 0.5 s, or the monitor itself fails) and confirms nothing again that drive. In selfdrived that is the
flag gone while upstream's `espDisabled` is still raised. From that frame `vsa_off_alert.py` stops replacing upstream's
alerts and raises `vsaOffFault` (`OnroadEventSP @46`, IMMEDIATE_DISABLE with push19's "TAKE CONTROL IMMEDIATELY /
Electronic Stability Control Disabled", warningImmediate and steerRequired - the alert upstream's espDisabled ends its
soft disable on) while MADS is still enabled and openpilot is off - that is, MADS paused by the switch. selfdrived's
state machine never reads `events_sp`, so it moves only MADS: paused -> disabled, on that frame, and it does not come back
when VSA is switched on. Not raised beside another IMMEDIATE_DISABLE (accFaulted, which disables MADS with the VSA's own
text), nor while openpilot is still soft-disabling: that soft disable carries on as push19's, alerts included, and MADS
ends with it. The calm one-shot alerts are taken off the screen; nothing calm returns until ESP_DISABLED has cleared.
brake320 latches on the same frame in opendbc. The episode's earlier frames were calm, so this is push19's end state,
not push19 frame for frame. A drop that is only one frame after the edge (0x1EA arriving a batch late) is handled the
same way.

**selfdrived behind.** selfdrived takes carState with `recv_one` (the oldest queued) and carStateSP with `sm.update(0)`
(the newest). When VSA comes back on, the flag clears two fresh 0x1A4 frames after `carState.espDisabled`, so with
selfdrived three or more frames behind it could see the flag gone beside `espDisabled` - which used to bring back
upstream's alarm for about half a second, and with the fault ending above would read as a fault. card creates carStateSP
before carState on every frame, so a carStateSP whose logMonoTime is larger than the carState being processed is from a
later frame: selfdrived now records the carState's logMonoTime in `data_sample()` and passes `sp_ahead`; while it is
true a drop of the flag waits for its own carState, at most 0.5 s (`AHEAD_HOLD_FRAMES`). A rise is taken at once.

## 7. Not known, and next-drive checks

* n = 2 switch episodes, both pressed at low speed or standstill with openpilot not engaged. The engaged path (calm 3 s
  soft disable, disengage chime, MADS landing paused) is proven only by the tests and a synthetic replay. So is the
  fault ending (section 6a): no route on disk has a fault indication during a switch episode.
* There is still no evidence that the VSA carries out openpilot's 0x1FA brake requests with VSA off, which is why
  openpilot is not kept engaged (option C), and route 191's EPS was never asked for torque with VSA off (option B).

Next drive with VSA OFF: one `vsaswitch: VSA OFF by the driver's switch` line per press (and `VSA back on`), no
`hondabrake fallback=espDisabled`, a `hondabrake hold=vsaOffSwitch` / `hold released` pair, `carStateSP.vsaOffSwitch`
over the episode, `ceilingCounts` 255 then 320; no "TAKE CONTROL IMMEDIATELY", no Steering Required lamp or board chime,
MADS shown paused and back on its own; and on bus 2, 0x1A6 bit 4 always 0.
