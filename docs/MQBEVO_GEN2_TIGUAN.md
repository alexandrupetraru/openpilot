# Volkswagen Tiguan Mk3 (2025-26, MQB Evo Gen 2) — camera-integrated harness

This branch adds a native platform for the third-generation Tiguan and fixes the MQB Evo Gen 2
bring-up issues that made infiniteCable2 master unusable on it (`Unknown Vehicle Variant` = CAN
error) and made Intelligent Cruise Button Management walk the set speed down on its own.

## Install (Custom Software)

Repository: `https://github.com/alexandrupetraru/openpilot`, branch `tiguan-mk3`.
The `opendbc_repo` submodule points at `https://github.com/alexandrupetraru/opendbc` (same branch name).

Branch `tiguan-mk3-jetlink` is `tiguan-mk3` plus Jetlink and SCC-L (below); its opendbc is the `tiguan-mk3` commit
plus the stock Lane Assist read (2026-11-23) and SCC-L's Fast Steps (2026-11-28, below).
`tiguan-mk3` stays as the fallback. Custom Software URL: `alexandrupetraru/tiguan-mk3-jetlink`.

## Upstream merge (branch `tiguan-mk3-jetlink-merge`, 2026-11-29)

`tiguan-mk3-jetlink` with infiniteCable2's master (to 2026-11-26) and sunnypilot's (to 2026-11-28) merged in, openpilot
and opendbc both; every feature of this branch kept. What it brings: the Cheddar / Fairy Tale / Flip Flop models,
modeld's new runner (a separate warp artifact, shared model loading), the low-speed curvature floor, fewer false
"excessive actuation" faults, pandad not starting in the last drive's safety mode, AGNOS 20.x and camerad fixes,
the startup cruise-cancel chime, and sunnypilot's safety refactor (state in two redundant copies the panda checks
against each other, 100 % mutation coverage).

* **Panda safety (the part that guards the car):** infiniteCable2's MEB / MQB Evo safety and this branch's rules (no
  rocker taps or distance button while openpilot is off) ported onto the redundant state, not picked by hunk. The
  MEB EPS's curvature rate limit still restarts from the measured curvature (opt-in, `inactive_curvature_is_measured`).
  All 12,123 safety tests pass, each checking after every case that the two copies agree.
* **Found by the newer tests:** infiniteCable2's newer carstate read a standstill bit that the Gen 2 DBC (this
  Tiguan's) does not have: carstate would have failed every frame. Now Gen 2 reads its motion state, the hold
  confirmation stays `ESP_Haltebestaetigung` as before.
* **Jetlink, re-ported:** modeld builds `driving_warp_{w}x{h}_tinygrad.pkl` itself now (tinygrad's
  `compile_warp.py --layout yuv420 --frames 2`), the very warp Jetlink needs, so `compile_driving_warp.py` is gone;
  the hooks moved onto the new model loading. Jetlink's own conformance checks (`check_adapter`, `check_seam`) and a
  byte-for-byte warp test pass on the Mac. **Test it in the car with the iPad before relying on it.**
* **Log numbering:** this branch's events keep their numbers (the owner's logs stay readable); infiniteCable2's own
  moved where sunnypilot took theirs: `dashcamModeRadDisEngOn` @109, `radarDisableFailed` @110, Blendful @31-32.

## Jetlink: the large driving model on a connected computer or phone (branch `tiguan-mk3-jetlink`)

[Jetlink](https://github.com/zoompilot/jetlink) (v0.9.0, `jetlink_repo`) runs openpilot's large driving model on a
computer or phone on the comma's USB-C port. Off by default; with it off the branch behaves as `tiguan-mk3` (same
selfdrived output on replayed drives, same model output).

**Setup.** Settings → Models → **Jetlink**: *USB* for a Jetson Orin Nano Super, a Linux PC with an NVIDIA GPU, an
Apple-silicon Mac or an Android phone (experimental); *iPhone* for an iPhone/iPad with USB-C (TestFlight app, keep it
on screen and the phone unlocked). Change it only when parked. Turning it on turns ADB off (the link uses the port).
* **Charge iPhone or iPad** (shown with *iPhone* selected, parked only): the comma charges the phone/tablet at up to
  7.5 W over a direct USB-C cable, no hub. Off by default; it applies at the next plug. If the link drops while
  charging, Jetlink stops charging until the next plug. On the M1 iPad with Light Speed 2, 7.5 W may only slow the
  drain on a long drive.
* Power the comma 3X from the car harness only, and the computer from its own supply: never let the host's port power
  the comma. A USB 3 cable (USB 2 is over the 50 ms frame budget on a Mac). Engine start and start-stop can brown a
  host out; the comma then simply falls back.
* Pick the big model in the Jetlink app / on the host; with none picked, Jetlink runs its default (Cinque Terre V3).
  The comma's own **Big Model** list (Settings → Models) is sunnypilot's pick for comma's big-model hardware (a
  chestnut) and is never read by Jetlink on this branch: while Jetlink is on and no chestnut is fitted, that row shows
  the model Jetlink will run and its SELECT is locked. Jetlink's docs saying to pick on either end describe zoompilot,
  which hands its model manager's pick to Jetlink. On a curvature-steered VW the model's request goes almost
  straight to the rack, so prefer one users rate as well-centred (Lebowski on a Mac/iPhone; a 766 MB model on a Jetson);
  if the 10-minute benchmark says Tight, a 766 MB model leaves more of the 50 ms budget.

**Driving.** The big model swaps in only while openpilot and lateral (MADS) are fully off: when **Big Model Ready /
Re-engage to switch** shows, turn them off and on again; the second after a swap refuses engagement (a MADS enable in
it waits and resumes on its own), then a chime. If the link drops or lags while engaged (5 late frames in a row, more
than 20 in 10 s, a 0.2 s silence or modeld dropping frames), the built-in model takes over **on the same frame** and
**TAKE CONTROL: Big Model Lost / Using built-in model** warns for 5 s: nothing disengages, steering continues (its change
is rate-limited as always), and ICBM does not raise the set speed during the warning. The big model comes back only
after you disengage. **Smooth Big Model** (Settings → Models, shown with the link on) adds 0.1 s of curvature smoothing
for the big model only; leave it off unless the big model weaves on straight roads (Smooth Steer already smooths).

**Checkpoint drills** (empty straight road, hands on the wheel): unplug the cable while engaged; quit or lock the host
app while engaged; load the host until it lags. Each: the warning shows, steering carries on smoothly, nothing
disengages, the set speed is not raised during the warning.

## ICBM curve speed (branch `tiguan-mk3-jetlink`, 2026-11-21)

Decided on the owner's drives (7 drives, ~2 h, Cluj city and local roads up to 72 km/h), replayed closed loop:

* **SCC-Map camera gate** (stock ACC + ICBM only, `smart_cruise_control/camera_gate.py`). The map's slow points on
  junctions or wrong road matches were the main "slows down too much": 6 of 11 map slowdowns were on roads driven
  straight (down to the 20 km/h floor; three at the same spot near 46.7500, 23.516 in two drives). The camera's
  near-field read now vetoes a map target once its point is within ~3 s (4 s on the Jetlink big model) and the camera
  has seen a straight road there for 0.5 s; it lifts at once when the camera sees a bend. On the logs: all 9 straight-
  road map events vetoed, all 5 real map curves kept. In a replay of a phantom 100 m ahead at 54 km/h the set speed
  bottoms at 42 instead of 30 km/h; a real curve is followed exactly as before. Logged as
  `longitudinalPlanSP.smartCruiseControl.map.cameraVeto` / `targetDistance`.
* **Restore after a limiter: 1.5 s instead of 2 s, counted from the last drop.** Replayed, 1.5 s saves ~10 s of waiting
  under a higher target over the 2 h with no more +/- flicker bursts (1.0 s doubled them). The wait no longer restarts
  each time the set speed catches up with a target that keeps rising (a curve exit in small steps).
* **Not changed: SCC-Vision's 4 s deceleration lead.** Shortening it would have taken one logged city bend (R ~44 m,
  already 2.3 m/s^2) at ~2.7 m/s^2: the car reaches a lowered set speed late (the stock ACC lags), and the lead is what
  makes up for that. To be revisited with highway / country drives and with the big model.
* **Owner settings to try:** a livelier ACC driving profile in the car (the stock ACC accelerated at a median
  0.14 m/s^2 while ICBM raised the set speed); check the car's own predictive / curve ACC is not also active, as it
  stacks with SCC.

**Where it will not do what you might expect**
* A map phantom still *starts* a slowdown: its point is far when the map asks (~6-7 s at 50-60 km/h), beyond what the
  camera can confirm; the gate ends it once the point is near. A persistent phantom spot shows as a short dip.
* A trusted camera that misreads a real curve as straight inside its near field vetoes the map until it sees the bend
  (replayed: 2 km/h less slowdown when the bend is seen 2 s out). Vision's own curve slowdown and lateral control run
  on the same read.
* For 5 s after modeld starts or after any Jetlink swap / hand-back the gate never vetoes (the model's history is
  reset): phantoms then slow the car as before.
* After a Jetlink hand-back ICBM does not raise the set speed for 5 s (lowering still works); a pick-up due then
  waits for the warning to end.
* ICBM never presses below 7 km/h or at a standstill, never while you press the accelerator or for 1.5 s after a stalk
  press, and only with the stock ACC engaged: with MADS lateral and ACC off there is no curve slowdown at all.
* Pick-up stays bounded by ICBM's press rate (one press per 0.2 s, ~5 km/h per s) and the car's own ACC acceleration.
* Fast curves: vision sees a bend late at speed (the model reads far curvature low); map data is what slows early, and
  the gate leaves far map points alone.

## SCC-L: the driving model sets the ACC's speed (branch `tiguan-mk3-jetlink`, 2026-11-28)

New option, **off by default**: Settings → Cruise → **Smart Cruise Control - Model (SCC-L)**. Stock ACC + ICBM cars
only, set offroad, needs **ICBM: Hold Set Speed**. With it off nothing changes (same planner output, same presses).

**What it does.** The driving model's own plan (the small model, or the big model over Jetlink) lowers the car's set
speed for what it plans ahead, and ICBM raises it back afterwards. Your set speed is the ceiling and Speed Limit Assist
still caps it at the limit plus your offset; SCC-L only ever lowers. Cars ahead stay with the car's radar ACC.
Replaces SCC-Vision (its toggle is greyed, not changed); SCC-Map, with its camera gate, can stay on for bends beyond
the camera's range.

| Slows for | How | Guards against phantoms |
|---|---|---|
| Bends | the plan's curvature, at a lateral limit of about 2.2 m/s^2 at 40 km/h down to 1.8 at 130 (Standard), over the whole plan | 0.3 s near / 0.5 s far persistence; the bend must stay where it is on the road as the car drives toward it |
| Slowdowns the model plans (junctions, roundabouts, villages, ...) | the plan's own speed, the first 5 s (6 s on the big model) | a drop of 4.5 km/h (Standard) at an average 0.5 m/s^2 or more, persisting 0.5 s and approaching (1 s if it starts now); not started in a lane change or overtake (blinker above 50 km/h, and 8 s after); at first only under 90 km/h and at most 15 km/h unless a bend or stop agrees; held at most 20 s |
| Stops the model plans with no car within 40 m | under 70 km/h: down to 25 km/h (Standard; Relaxed 20, Aggressive 30) and **"Stop Ahead / Brake to stop"**; over 70: the chime only | 1 s persistence; the car cannot stop by itself, you brake |
| Behind a car (within 3.5 s) | never under its speed + 5 km/h (Standard; Relaxed 3, Aggressive 7): the radar follows it and you keep up with traffic | |

* **When and how much.** The stock ACC brakes by how far its set speed is under the car's speed, so SCC-L does not drop
  the set speed at once: it lowers it as far under the car's speed as the braking the bend needs, starting when the bend
  needs 0.3 m/s^2, so the car slows on the model's timing. It counts the presses still needed before a lower set speed
  bites.
* **Landing on the bend's speed.** The ACC only coasts while its set speed is within ~1 km/h under the car's (fitted
  from your drive), so while the car is still faster than a bend's speed SCC-L sets that much under it, then the bend's
  speed once there. A bend or stop is judged at the speed the car will have reached there: leaving a slow bend with the
  set speed coming back up, the next one is not missed.
* **Alerts.** **"Slow Down / Too sharp for cruise"** when the road ahead needs more braking than the ACC gives
  (about 0.8 m/s^2 on this car), or a bend is tighter than it can slow for at all (even at its lowest speed, ~21 km/h, the
  car would be more than 0.8 m/s^2 over the profile's limit); not for a turn you signal on its side under 50 km/h. **"Curve Ahead / Set speed is
  high"** just after engaging with the set speed 20 km/h over a bend.
* **You win.** Nothing is pressed while you are on the accelerator, and ICBM does not count toward raising then.
  The model's own slowdown you overrode stays dropped until its point has passed; bends and stops are looked at again
  as soon as you let go, so a touch of the pedal never switches the bend safety net off. `+`/RES during a slowdown is
  for that bend only: SCC-L stops lowering for it, and once it is over your set speed from before comes back (each new
  bend is a new slowdown); `-` never cancels one. The distance button stops Fast Steps' rocker taps for 3 s (its open
  menu can turn a tap into a gap change); 1 km/h presses carry on, so a bend never waits.
* **Stops over 70 km/h only chime,** including a slowdown at speed whose end the plan does not show yet (it may be a
  stop). A stop is recognised on the plan's own speeds too, and a plan whose first speed is far off the car's (more
  than 3 m/s) never drives the model's slowdown or a stop's lowering.
* **After you brake.** Braking cancels the ACC; RES within 60 s brings back the set speed you had before, not the one
  SCC-L had lowered to (SET still engages at the current speed; any `+`/`-` after RES keeps yours).
* **HUD:** an `SCC-L` chip, blinking while it lowers. Logged in `longitudinalPlanSP.smartCruiseControl.longControl`.

**Driving Personality (Settings -> Toggles) picks SCC-L's profile.** On a stock-ACC car it was greyed out: it only
tunes openpilot's own longitudinal planner (following distance 1.25 / 1.45 / 1.75 s and braking jerk), which never
drives here, and neither driving model has a profile input. With SCC-L on it is selectable and sets how early and how
far SCC-L slows and how fast it picks up. It is applied after the model, so it acts the same on the built-in model and
on Jetlink's big model. The guards against phantom slowdowns are the same in every profile. The following distance
stays with the car's own distance button (it is not used to cycle the profile).

Re-tuned 2026-12-02, at the owner's request: **Standard took the old Relaxed's values** (what the owner drove and
liked), and Relaxed and Aggressive were searched again around it.

| | Relaxed | Standard | Aggressive |
|---|---|---|---|
| Bend lateral limit, 40 -> 130 km/h (every plan held to 2.2) | 2.1 -> 1.65 m/s^2 | 2.2 -> 1.8 | 2.9 -> 2.1 (2.2 up to ~120 km/h) |
| Starts slowing once a point needs | 0.12 m/s^2 | 0.23 | 0.3 |
| Smallest planned drop acted on | 4.2 km/h | 4.5 | 5 |
| Lets a slowdown go after | 1.0 s | 0.9 | 0.2 |
| Back up after a slowdown: wait | 2.4 s | 1.5 | 0.8 |
| Behind a car, set speed kept over it by | 3 km/h | 5 | 7 |
| A planned stop (under 70 km/h) lowers to | 20 km/h | 25 | 30 |
| Reaches a bend's speed before it by | 2.0 s | 1.5 | 0.75 |
| Held-out roads: pace / back to the set speed after a bend | 0.876 min/km / 7.4 s | 0.86 / 6.8 s | 0.837 / 5.7 s |
| Bends over 2.55 m/s^2 without 2.5 s of warning (closed loop, Fast Steps) | 27 | 27 | 28 (the extra one: a 90 km/h R 250 -> R 90 bend, "Slow Down" 6.8 s before the tight part, in the R 250) |
| Owner's drives (1.55 h, Fast Steps): "Slow Down" / slowdowns / set speed changes | 12 / 57 / 335 | 12 / 49 / 331 | 13 / 47 / 353 |

**Standard is SCC-L with no profile chosen** (the same frame for frame, tested) and is never searched (its ICBM wait
stays 1.5 s, ICBM's own; the old Relaxed had 1.6). Relaxed and Aggressive were searched in closed loop
(`tools/scc_long/tune_profiles.py`, 401 candidates each, SCC-L + ICBM + the fitted ACC model), each kept on its own side
of Standard, scored on reaching its target lateral acceleration in bends (calm 1.7 -> 1.2 m/s^2 from 40 to 130 km/h,
Standard 2.0 -> 1.4, brisk 2.3 -> 1.7) with hard rules: no press on noisy or phantom-laden roads, never over the set
speed or under 20 km/h, no over-target bend and no bend over the steering's tested 2.5 m/s^2 without a "Slow Down"
first, stop line under 40 km/h. With every plan held to 2.2 m/s^2 for the steering, the profiles differ less in how
hard they corner than in when they act: Relaxed starts earlier, has the bend's speed 2 s before it, takes fast bends
gentler and waits longer to pick up; Aggressive starts later, enters closer and picks up at once. Behind a car all
three keep up alike: the car's radar ACC follows it. Relaxed's extra slowdowns on the owner's drives were bends of
1.5-2.0 m/s^2 slowed for earlier, a planned stop taken to 20 (the give-way T-junction of 2026-11-30, where the owner
wanted 20), a 1 s, 6 km/h dip at 125 km/h on a near-straight and one model slowdown on a straight in town. The stop
target, the margin over a car ahead and the entry time are preferences, not searched. `test_scc_long_profiles_tuned.py`
keeps every profile to the hard rules on held-out roads.

The older history below is of the profiles before 2026-12-02 (then: Relaxed 2.2 -> 1.8, Standard 2.4 -> 1.8,
Aggressive 3.0 -> 2.0).

Re-searched on the fitted ACC (2026-11-28, below): the search's best was no better on held-out roads (Relaxed 9.67
against 9.69, by taking bends faster than its calm target; Aggressive 10.68 against 10.63), so the profiles are
unchanged, and all three pass the hard rules on the fitted ACC, mountain and motorway roads included.

Simulated on the fitted ACC, before the 2026-12-01 changes below (far-bend gain, entry margin): bends now start
slowing earlier (Fast Steps off unless noted; the same on both models, whose real differences only more drive logs
will show):

| | Relaxed | Standard | Aggressive |
|---|---|---|---|
| City bend R 44 m from 60: entry speed / peak lateral | 35 km/h / 2.2 m/s^2 | 37 / 2.3 | 41 / 3.0 |
| ... back to 60 after it | 7.7 s (4.8 with Fast Steps) | 7.0 s (4.2) | 5.5 s (3.6) |
| Country bend R 120 m from 90 | 64 / 2.6, "Slow Down" 150 m before | 64 / 2.6, 121 m | 66 / 2.8 |
| Motorway exit R 60 m from 100 | 75 / 7.1, "Slow Down" 269 m before: you brake | the same | the same |
| Hairpin R 15 m from 50 | 21 / 2.3 | 21 / 2.4 | 24 / 3.0 |
| Behind a car at 40 (set 70): lowest set speed | 45 | 47 | 52 |
| Stop from 50 with no car ahead: speed at the line | 27 | 30 | 35 (chime 112 m before) |
| 10 min of a noisy straight at 90 (twice the noise too) | 0 presses | 0 | 0 |
| 12 random twisty 4 km roads: bends over 3 m/s^2 / average speed | 31 / 70 km/h | 31 / 71 | 33 / 74 |
| 8 mountain roads of 3 km (bends every 50-200 m): alerts per km / average speed | 2.3 / 37 km/h | 2.0 / 39 | 1.8 / 42 |

Bends and the motorway exit come out the same with Fast Steps: with this ACC the set speed follows the car down no
faster than 1 km/h presses go, so Fast Steps mostly shortens the climb back up after a bend.

Recommended: Standard; Relaxed on mountain passes, wet roads and at night; Aggressive only on dry roads you know. This
ACC brakes at most ~0.8 m/s^2 for a lowered set speed, so a sharp bend from speed (a motorway exit, a tight bend after a
straight) is beyond set-speed control in the camera's range: SCC-L slows and says "Slow Down" early, you brake.

**Hardened after two independent reviews (2026-11-28, an adversarial safety review and a bug hunt).** Fixed, each with a
regression test (`test_scc_long_review_regressions.py`, opendbc `test_mqbevo_gen2.py` / `test_volkswagen_meb.py`):
plain ICBM presses crashed on MQB and PQ VWs (Fast Steps' arguments passed to their builders, SCC-L on or off); a `+`
in one bend waved the next, tighter one through (10.7 m/s^2); a touch of the accelerator switched a bend's slowdown
off (8.2-10.4 m/s^2) and a held one ran its veto on after release; a gentle bend being driven hid a sharp one (8.75
m/s^2); stops ahead at 85 km/h were lowered for; a 0.7 s glitch at 130 km/h with Fast Steps took the set speed to
60-100; Fast Steps could pass the target upward with a car answering a tap twice or late, and a car ignoring taps
lowered slower than without them; the distance button got through the panda with openpilot off; a stale "Slow Down"
for 20 s; a stop released on a Jetlink swap; the depth cap missed on a slowdown's first frame; aTarget down to -137
m/s^2; the set-speed memory armed by the main switch; settings that could not turn SCC-L off with Hold off. Not fixed
yet: a Jetlink hand-back that resets the built-in model without changing `big` (needs modeld to publish Jetlink's
handover count); the panda still lets the stock frame's `GRA_Tip_Stufe_2` / `GRA_Hauptschalter` through (openpilot
copies them from the stalk). To check on the car: which values your distance button sends (it was never pressed in
the logged drives, so they do not show it yet).

**Found on your drive (2026-11-28) and fixed:** a slowdown held right at your set speed (behind a car, with its floor
of the car's speed + 7 km/h equal to the set speed) flipped between 1 km/h under it and nothing every frame: 1 km/h
presses back and forth, and a new slowdown each time, which drops your `+` veto. A slowdown now starts only 2 km/h under
your set speed and ends at it only after the profile's release time (`test_an_output_held_at_the_set_speed_never_flickers`).

**Fast Steps (10 km/h), a sub-toggle, off by default.** ICBM moves the set speed 1 km/h per press, at most 5 km/h per
second (90 -> 50 takes 8 s). With Fast Steps, big changes use the rocker's taps (a driver's tap moved the set speed to
the next multiple of 10 on this car), then 1 km/h presses to land exactly: 87 -> 52 is 80, 70, 60, then 8 x -1, about
2 s. What a tap sent by openpilot does is not known until tested, so nothing relies on it:
* a tap is used only where it cannot pass the target whether the car moves to the next multiple of 10, by 10, or by 1
  (a first-stage press): down only with 10 km/h to spare, up only with 20 (so even a tap applied twice stays under
  your set speed);
* a tap only once a slowdown has held for 1 s and its bend is still seen (a short glitch at 130 km/h never gets
  one), and up only toward a target that has held 0.1 s;
* after an up tap nothing is pressed until the car shows it, then 1 s more in which the set speed must not move again
  (a second, late answer); an up tap that never shows blocks raising for 10 s and turns Fast Steps off if it lands
  later. A down tap is waited for 0.3 s, then 1 km/h presses down carry on (a late one can only land lower);
* a tap that moves the set speed the wrong way or by more than 10, a second answer, or two taps that never show turn
  Fast Steps off until the next drive (1 km/h presses carry on); braking with a tap pending does not count;
* the panda (the comma's safety chip, `volkswagen_meb.h`) now refuses rocker taps and the distance button, like
  SET / RES, whenever openpilot is not engaged. Installing the branch reflashes the panda.

**Test it once before turning it on**: empty road, engaged at 60 km/h with SCC-L on, hands on. Watch the dash set
speed when SCC-L lowers for the first bend: it should go 60 -> 50 in one step, then by 1; afterwards back up in one
step when there is 20 km/h of room. If a tap does anything else (a gap change, a jump past the target), turn Fast
Steps off and send the drive.

**What it will not do.** Stop the car (20 km/h floor), brake harder than the ACC (the alert says so), or see a bend
much beyond ~150 m at speed (keep SCC-Map on for that). Over 90 km/h only bends and stops are followed until highway
drives have been replayed. During the 5 s after modeld starts or a Jetlink swap or hand-back it freezes model
slowdowns (bends still work).

**Fitted from your drive (2026-11-28).** Route `00000094` (102 min kept on the comma, 65 engaged and moving: Cluj and
around at night on snow, 45 km/h median, 93 max) and `00000095` (8 min of city):

* **The stock ACC brakes gently for a lowered set speed.** `fit_acc_plant.py` simulates the ACC on the logged set
  speeds of every clean engaged stretch (no pedal, no car within 80 m: 42 stretches, 15.5 min) and fits the logged
  acceleration: 0.2-0.3 s lag plus a 0.8-1.0 s drivetrain response (SCC-L's 1.0 s), braking from a ~1 km/h gap at 8 km/h
  per m/s^2 up to **0.7-0.9 m/s^2** (bootstrapped). The guesses were a 4 km/h coast band and 1.5 m/s^2 (rms error 0.34
  against 0.14 fitted). Of 5 clean drops of 8 km/h or more the hardest braked at 1.23 m/s^2, the median at 0.6. Only 15 s
  of that braking was clean and none over 72 km/h: refit after faster drives.
* **What that means:** gentle bends come out slightly better (R 44 m from 60: 2.3 m/s^2), but a bend that needs more
  than ~0.8 m/s^2 from 10 s out cannot be slowed for in full by the set speed alone: 72 -> R 45 m enters at 3.4 m/s^2,
  87 -> R 70 m at 4.1, a motorway exit R 60 m from 100 at 7.1, each with **"Slow Down" 6-10 s before** (earlier than on
  the guesses, because SCC-L now knows the ACC is weak). Fast Steps rarely help with this ACC: the set speed follows the
  car down at its braking rate, which 1 km/h presses keep up with; a 10 km/h tap only fits a big drop at once.
* **Phantom slowdowns: 1 in 1.1 engaged hours,** on a snow-covered straight past a fuel station at night (the big
  model planned 49 -> ~20 km/h for 4 s; you drove on). Shorter big-model horizons (4-5 s) or a longer persistence (1 s)
  did not remove it and only made the real slowdowns later, so they are unchanged. 20 slowdowns in all (13 bends, 7 the
  model's own), the model's starting 1.1-3.1 s before you braked. One bend over 2.3 m/s^2 with no slowdown: at 23 km/h,
  at the ACC's 20 km/h floor.
* **Bends and snow:** in your bends the model's own plan matched your speed (39 / 39 km/h median, 51 / 52 over 40 km/h)
  and was under SCC-L's bend limit in 96 % of them, so on snow the model term already slows as you do; the bend limit
  (2.4 -> 1.8 m/s^2) is the safety net and stays.
* **Kept:** the horizons (the big model's plan swings more than the small one's at every horizon, but 6 s found the real
  slowdowns earliest with no more phantoms), the 90 km/h limit on the model's own slowdowns (no highway drive yet).
  **ACC_19's lead fields are no use:** the lead object flag never set in 131k frames, so the vision lead stays.

```bash
PYTHONPATH=/data/openpilot python tools/scc_long/fit_acc_plant.py /data/media/0/realdata/<route>--*
PYTHONPATH=/data/openpilot python tools/scc_long/plan_swing.py /data/media/0/realdata/<route>--*
PYTHONPATH=/data/openpilot python tools/scc_long/replay.py /data/media/0/realdata/<route>--* --json /tmp/scc_long.json
```

`replay.py` runs SCC-L on any logged drive (it only needs the logged model), each drive in one piece, so drives with
SCC-L off count too: slowdowns per hour by reason, phantoms (lowered, then driven straight with no braking, or
overridden) and missed bends (over 2.3 m/s^2 with no slowdown before). After a refit, re-run `tune_profiles.py`.

**Recommended settings with SCC-L.** ICBM on, Hold Set Speed on, SCC-L on, SCC-Map on once Romania's OSM data is
downloaded, Speed Limit Assist with your offset, set speed at your highest wanted speed. Turn off the car's own
predictive / curve ACC if it is on (it stacks). Drive Cluj city / local first, then national roads, then motorway.

## After the first long drive (2026-12-01)

From the owner's night drive of 2026-11-30 (Relaxed, the big model, Cluj to Bucharest): curves slowed for late, speed
limits taken only after the sign, the ACC racing toward the set speed in a bend when it lost the car ahead, a
"Controls Mismatch" at the start and an "LKAS Fault: Restart the Car" late at night.

* **Bends read gentler far ahead.** The model's curvature for a bend, against the curvature measured when the car got
  there (252 bends of the owner's drives): right up to 3 s ahead, 0.90 at 5 s, 0.77 at 7 s, 0.70 at 8 s. At the 7-8 s
  this ACC needs to slow from, a 50 km/h bend looked like 56-60 (a8, 58 km/h into a R ~55 m bend: started 1 s before
  it, slowed inside it). SCC-L now divides by that median (`CURVE_GAIN`, held from 8 s). Replayed on the drives (1.5 h):
  real bends start up to 2.3 s earlier; that bend now asks for 46 km/h from 2.3 s earlier, not 51.
* **The bend's speed before the bend.** Each bend's speed is aimed at the profile's `entry_s` before its point: Relaxed
  1.5 s, Standard 1.0, Aggressive 0.5. "Slow Down" is still judged on the real distance.
* **Silent info:** while SCC-L slows for a bend, a small alert without sound: "Curve: slowing to 45 km/h", or "Curve:
  holding 52 km/h" for the hold below.
* **Bend hold (a car ahead lost in a bend).** Following a car close (2.5 s), over 30 km/h, with your set speed at least
  8 km/h over the car's speed and over a bend's own speed: a bend coming within 4 s takes the set speed down to the
  speed the car has (+2 km/h), or to what the bend takes gently (70 % of the profile's limit) if higher. It never
  brakes the car and lets go 2 s after the last such bend. Closed loop: following at 50 with the set speed at 70, the
  car ahead lost 10 m into a R 120 m bend: 52 km/h through it, against 57-58 without. Narrow on purpose: a hold in every
  bend under the set speed tripled the slowdowns and presses on the owner's town drives for nothing.
* Replayed on all the stored drives (1.5 h engaged): 37 slowdowns (26 before), 3 that looked unneeded (1 before: a 1 s
  hold at 37 km/h while the driver accelerated, a 0.8 s 4 km/h dip at 125 km/h), 1 bend missed at 23 km/h (as before).

**Speed limits ahead (stock ACC + ICBM).** The car's own map (PSD) knows the limits on its most likely route: on the
night's drive it announced 12 of 13 drops that needed slowing, 400-2256 m ahead, the point within 45 m in 9 (else
early). `SpeedLimitManager.get_speed_limit_ahead()` gives the most demanding lower one within 1.5 km (`carStateSP`
`speedLimitAhead` / `speedLimitAheadDistance`); behind a fork only from roads of 70 km/h and more (in town the route guess
fails at junctions: 13 of 28 listed there never came), and carried by the distance driven through a short ambiguous map
match. The speed-limit resolver (ICBM cars only) takes it over once reaching limit + offset at the point needs 0.6 m/s^2
of this ACC, counting its lag, the presses still to make and a 1 s margin, and only once the point has stayed where it is
on the road for 1 s; it lets go when the source switches, 150 m past the point, or 2 s after the announcement went
well before the point. 90 -> 50 with +19 km/h at the set speed: from about 290 m. Replayed on the night's drive: 6 early
switches (from 103-770 m), all 6 limits came. OSM's own look-ahead was dead (a GPS wall-clock time taken against the
monotonic clock); fixed, it is used the same way. **Set Speed Limit Source to Car First** (Settings -> Cruise -> Speed
Limit): the comma was on Map First, where OSM (whose look-ahead sees only the next change) was the source 96 % of the time.
Note: the car's map has a 60 zone on the A3 near 44.779, 26.246 where OSM says 130; with Car First the car slows there.

**Faults.**
* **LKAS Fault: Restart the Car** is the EPS reporting DISABLED or FAULT. On this Tiguan both are now a temporary fault:
  "Steering Temporarily Unavailable", and openpilot engages again as soon as the rack reports ready, no restart. (The
  minute it took after the restart that night was the comma rebooting: restarting the engine dropped its power.)
* **Red alerts and rack faults are kept now.** The night's two were gone by morning: the comma deletes old drives when
  /data is near its 5 GB floor. Any take-over alert while engaged, a fault that blocks engaging (Controls Mismatch, LKAS
  Fault, relay, CAN), or the steering rack refusing openpilot (carState's steering fault while openpilot steers or
  within 5 s after, whatever alert shows: with hands on the wheel there is a quiet one or none) marks the segment
  preserved (the deleter keeps it and the two before) and writes `selfdrived.fault_report` to the text log (events,
  panda state, steering state). A steering fault is kept once, where it starts, not again while it lasts, and at most 3
  segments a boot are kept (every report is still logged): the deleter protects only its 5 newest kept segments.
  Reviewed 2026-12-02 and fixed: the segment kept was the one before the fault's (loggerd touches the old segment last
  when it rotates; now the newest route's highest segment); the deleter cached "not kept" and never saw a flag set
  later by another process (now read fresh); and a fault that disengages at once (cruise fault, CAN missing) was never
  reported (judged engaged before the state machine acts on it). Send the drive after the next one.

## Ports from other forks (2026-12-02)

From a survey of other forks (sunnypilot, zoompilot, FrogPilot / StarPilot, carrotpilot / kisapilot, another 2025-26
Tiguan Mk3 port, a Skoda Superb Mk4 port), each checked against the owner's own drives (routes 94-97, a8, a9: 3 h, 1.55 h
engaged) before it went in.

**Steering**
* **No cap on the rack.** Ported first as a 2.4 m/s^2 lateral acceleration cap from another Tiguan Mk3 port, whose rack
  latched a fault (until the ignition was cycled) at 2.6 on a ramp; removed the same day after the owner's own logs
  were checked (routes 94-97, 9a, a8, a9, aa: 4.2 h of driving, 1.46 h of openpilot steering):
  * the rack reported only ACTIVE or READY, never FAULT, DISABLED, REJECTED or PREEMPTED;
  * it followed every request, up to 2.47 m/s^2 at 52-57 km/h, at 93-99 %;
  * it drops openpilot's request to READY for 10-40 ms once a second (Travel Assist off), as the other Tiguan and the
    Superb Mk4 do: 4,202 times, 92 % exactly 1.00 s apart, and it took the request back every time, 99 of them at
    1.25 m/s^2 or more (5 at 2.0+, up to 2.35) and 29 at 90-165 deg of wheel. On the Superb 6 of 161 such loaded
    releases latched a fault;
  * no stall (the command rising while the measured curvature stays flat) in any drive.
  Nothing above 2.47 has been seen on this car, so the rack gets openpilot's standard limits (3.6 m/s^2, the panda's)
  and openpilot warns from **2.5** (`values.RACK_TESTED_LATERAL_ACCEL`) instead of limiting.
* **"Prepare to Take Over If Needed / Sharp bend: steering at its tested limit"** (`steer_limit_warning.py`, Gen 2 only):
  openpilot asks the steering for 2.5 m/s^2 or more, or the model's path needs it within the next 2 s at the speed the
  car is heading for (braking as it is, speeding up only a little and never past the model's own speed there), for
  0.3 s (a count that frames under it slow rather than reset). Orange, one short chime, held 2 s after the need ends
  (one chime per bend); in every mode where openpilot steers (engaged, MADS lateral only, with or without SCC-L). It
  never limits the steering, and never shows over a take-over alert: low priority, and left out while openpilot already
  asks to take over (the saturation alert, a soft or immediate disable). Replayed
  on the owner's drives: once in 1.56 h, 0.4 s before the hardest bend (58 km/h, 2.47 asked a moment later); shorter
  peaks up to 2.9 stayed silent.
* **Known limit, kept: HCA start while the wheel turns fast.** Engaging (MADS resuming) while the driver turns the wheel
  faster than ~4-5 m/s^3, with openpilot's reading of it 20-40 ms old, the ramp can start from a frame the panda
  refused and stay refused until the target meets the wheel (a review sweep). The rack then simply stays READY under the
  driver's hands: on the owner's car the rack moved that fast 0.00-0.15 % of the time, 55 engagements on the installed
  build had at most one refused frame, and an older build's 148 refused frames in one engagement never faulted it. A
  fix that held the measured curvature while the wheel moved was refused frame after frame (14 of 108 cases, against 0)
  and was not kept.
* **Not ported: that port's hard stop at 85 deg of wheel.** On the owner's car openpilot steered roundabouts at 18-22 km/h
  up to 166 deg (with the driver's hands on the wheel for much of it) and the rack never faulted (route 94). The stop
  would have frozen the wheel there. The roundabout LKAS fault of 2026-11-30 is still unexplained (its drive was
  deleted); the likeliest cause is a once-a-second release that did not come back. The next one is kept by the fault
  report.
* **Travel Assist:** turning it on stops the once-a-second release, but on the Superb the rack then carried out only 3-7 %
  of openpilot's corrections (the car's own system steers), and it is the same conflict as the car's Lane Assist below.
  Keep it off.

**SCC-L and the steering's limit**
* No profile plans a bend over **2.2 m/s^2** (`A_LAT_PLAN_MAX`): the rack's tested 2.5 minus a margin. Relaxed is unchanged; Standard
  and Aggressive take town bends a little slower (all three alike there).
* A bend the car would take over 2.4 m/s^2 is slowed for however small the drop (a 5 km/h drop at 70 km/h was let go
  and taken at 2.55).
* A bend is now slowed for under 20 km/h too, when the car is speeding up with nothing close ahead: pulling away from a
  give-way line into a roundabout, or a slow car ahead turning off before a turn. The set speed comes down to the bend's
  (20 km/h at least) instead of the ACC heading for 50 or 70 in it. With Fast Steps such a roundabout is entered at
  20-22 km/h.
* **"Slow Down / Too sharp for cruise" also past the steering's tested range**: a bend within 6 s of plan the car would
  reach over 2.5 m/s^2 even with the ACC braking its hardest (after its lag), or at the lowest speed it can have there
  (20 km/h; or, while it is speeding up toward its set speed, as far as it gets before the presses bring that down). An
  ACC seen braking weaker than fitted (another drive mode) counts; a car ahead's braking never does, and a slow car ahead
  never silences it (it may take the first exit). The alert stays 2 s after it clears: one chime a bend.
* Closed loop (SCC-L + ICBM + the fitted ACC, plans read as the model reads them), every profile, 50-90 km/h, R 10-250 m,
  roundabouts, a hairpin, S-bends, an ACC braking a third as hard, a slow or braking car ahead turning off before a turn
  (144 cases), pulling away into a roundabout: every bend is taken under 2.5 m/s^2 or announced at least 2.5 s before
  (3.8 s at least when a car ahead turned off). Relaxed reaches each bend's speed 1-2 km/h under what it needs (no
  over-slowing); between bends 40-150 m apart it does not speed up for nothing.
* **Roundabouts from 50 km/h:** R 15-30 m are driven at 20-25 km/h under 2.2 m/s^2 without a word; R 10-12 m (2.7-3.3
  m/s^2 even at 20 km/h) are announced 7-14 s before. Brake for those.
* **After an independent review (2026-12-02):** "Slow Down" is judged on what the ACC is asked to brake and gives for
  it (its set speed's gap under the car's speed), not on the car's acceleration while the presses still bring a high
  set speed down; while SCC-L lowers a set speed the car is still speeding up toward, the car peaks and then the ACC
  brakes from there (the peak is no floor for the whole road ahead); 10 km/h steps are counted only from 1 s into a
  slowdown, as they are pressed; a bend is slowed for on the steering alone only within 4 s of plan (further out the
  curvature gain made bends read right look tighter: short phantom slowdowns); and the curvature of a plan that
  crawls (a roundabout planned at 12 km/h) is read in full (V_KAPPA_MIN 3 m/s, was 5), so a tight one is announced.
  Not taken: counting the ACC's acceleration toward a set speed over the car's into the slowdown's start (+16 events
  and +126 set speed changes on the owner's drives for one closed-loop pull-away alert spared).
* Closed loop, Relaxed, every road above (1.55x the cases of the first matrix): bends taken over 2.55 m/s^2 without
  2.5 s of warning 27 with Fast Steps (42 on the build before these changes), 29 without (51), 30 with a slower ACC
  (37), 50 with a weak one (62), the same as before the review; alerts on roads taken under it 18, 25, 20, 19, none
  more than before the review in any suite (speeding up toward a bend: 3, was 8).
* Replayed on the owner's drives (Relaxed, 1.55 h engaged, Fast Steps on / off): 12 / 18 "Slow Down" episodes (8 / 11 on
  the build before), 49 / 49 slowdowns (48 / 48), 331 / 324 set speed changes (325 / 318). Open loop: the logged speeds
  were not SCC-L's, so this counts alerts generously.
* Not changed: how soon the set speed goes back up after a bend (SCC-L's release, then ICBM's 1.5 s wait, tuned on the
  owner's drives), and only as far as the next bend in view allows.

**Start-up and faults**
* **pandad** no longer aborts when CarParams reads back empty (sunnypilot #2126): a candidate for the Controls Mismatch at
  the start of the 2026-11-30 drive.
* **"Driving Model Loading"** (no-entry) instead of a "Communication Issue" while modeld loads at boot (zoompilot): the
  merge build began drives with a 1-2 s commIssue burst. Bounded: 5 s after the first model frame, 30 s from start, once
  a boot; MADS is refused through it as it was through the commIssue.
* **micd / soundd** start once the sound card exists and start again if they die (zoompilot): a slow boot no longer
  leaves openpilot unable to engage for the drive. One that dies within 45 s of starting (soundd gives up its stream
  after ~30 s) backs off and reports down, so engaging is refused rather than allowed with no sound.
* **Gear at boot:** before the gear message's first frame the CAN parser's default (no gear) reads as park, not unknown;
  from its first frame on the car's value is reported as it is. On the owner's car the unknown gear was only ever that
  default, card's first 1-5 frames at each start (5 starts, 180 segments).
* **Not ported: locationd riding out a dropped camera frame** (zoompilot). Its budget turned two dropped frames within
  ~15 s into a 3-10 s "locationd Temporary Error", which disengages; as it is, each one is a 50 ms blip. None mid-drive in
  the owner's logs.
* **Not needed here: Front Assist's AWV_Unavailable debounce** (Superb Mk4 port). This car's camera harness sets
  DISABLE_RADAR, so AWV_03 is never read: its flicker (0.04-0.34 s on the owner's car) cannot fault the cruise.
* **Predictive curve speeds** (the car's map, "VW: Predicative - Reaction to Curves", off on the owner's car) are planned at
  2.2 m/s^2, not 2.8, under the steering's tested 2.5.

## SCC-L slows for the map's bends (2026-12-02)

**Why.** The camera reads a bend well only 3-4 s ahead, and gentler further out. The stock ACC brakes at 0.8 m/s^2 after
a second, so from 90-130 km/h it needs 300-550 m to come down for a sharp bend. With the camera alone the car reaches
those bends far too fast (closed loop, Standard):
* 100 km/h into a motorway exit (R 60 m): 7.1 m/s^2;
* 90 km/h into a hairpin (R 25 m): 12.6 m/s^2;
* 130 km/h into a motorway bend (R 250 m): 3.4 m/s^2.

Each came with "Slow Down".

**What.** With SCC-L and SCC-Map both on, SCC-L reads the map's bends and times them on the ACC exactly as the camera's:
* **Source:** mapd's `MapCurvatures` (a curvature per OSM node of its path ahead), placed on the road from the car's fused
  GPS fix (`smart_cruise_control/map_bends.py`).
* **SCC-Map's own target no longer sets the speed under SCC-L.** It was planned for 1.2 m/s^2 with no lag, then dropped
  straight to the bend's speed.
* **Display:** SCC-Map's HUD state shows when SCC-L is slowing for a map bend, and the info line reads "Curve (map):
  slowing to X km/h".
* **Logs:** `longControl.mapBend`, `mapBends`, `mapState`, `mapPhantoms`, `mapBendDist` and `mapBendCurv`.

**Timing.**
* **Start:** a map bend starts a slowdown once reaching its speed needs the profile's start braking + 0.3 m/s^2. That is
  1.3-1.6 x the distance the ACC needs (median: Aggressive 1.34, Standard 1.43, Relaxed 1.62), a long gentle slowdown
  rather than a late one at the ACC's limit.
* **At the bend:** the car reaches the bend's speed no more than ~8 s (~50 m on a slow bend) before it.
* **Before the camera confirms the bend:** the map only brings the car down to the speed from which the ACC can finish
  at 0.55 m/s^2 after confirmation. The camera confirms when, within 8 s of the bend, it reads at least 40 % of the map's
  curvature there.
* **Alerts:** only confirmed map bends can raise one.

**GPS.**
* **Fix quality:** a fix worse than 25 m is not used: the camera alone, as before.
* **Placement margin:** bends are placed 5 m + 1.5 x the reported accuracy nearer than the fix says, so a weaker fix
  starts earlier, never later.
* **Smoothing:** distances are smoothed against GPS jitter.
* **Off the path:** if the car is off mapd's path (more than max(12 m, 2 x accuracy)) or heading over 40 deg against it,
  the map is not used. A parallel road, the other carriageway and a wrong junction match are refused this way. A fix that
  strays for under 2 s is ridden out.
* **Lost fix:** through a tunnel, or while mapd has cleared its path, the bends already placed are dead-reckoned on the
  car's speed for up to 1 km / 60 s, their margin growing by 5 % of the distance driven.

**A map bend that is not there** (mapd matched the wrong way): the camera sees straight road within 8 s of it, so the
bend is dropped for the rest of the drive. The cost is one slowdown with no alert, picked up again within 18 s:
| Start | Phantom bend | Lowest speed |
|---|---|---|
| 100 km/h | R 50 m | 67 km/h |
| 70 km/h | R 20 m | 46 km/h |
| 130 km/h | R 250 m | 99 km/h |
| 50 km/h | R 15 m | 40 km/h |

**Closed loop** (`car/tests/test_scc_long_map.py`). 8 bends from 50 to 130 km/h, with GPS fixes of:
* 3 m, 10 m and 25 m;
* 15 m behind or ahead while saying 5 m;
* 25 m behind while saying 25 m;
* 10 m to the side;
* a 300 m tunnel ending 100 m before the bend;
* lost 250 m before the bend.

Standard with every fix, Relaxed and Aggressive with the 3 m and 25 m fixes, and Standard also with 1 km/h steps (Fast
Steps off): 112 drives. Each bend is taken:
* at 1.86-2.18 m/s^2;
* never over its speed;
* with no alert;
* with the set speed never going back up on the way.

**What it cannot fix** (pinned in the tests so it cannot get worse):
* **Over a crest** (the camera sees 80 m), the camera calls the bend a phantom and confirms it only once over the crest:

  | Bend | Peak with the map | "Slow Down" | Camera alone |
  |---|---|---|---|
  | 100 km/h into R 60 m | 2.7 m/s^2 | 4.9 s before | 12.2 m/s^2 |
  | 90 km/h into R 25 m | 3.5 m/s^2 | 5.8 s before | 23.1 m/s^2 |
  | 130 km/h into R 250 m | 2.5 m/s^2 | 2.5 s before | 5.2 m/s^2 |
* **A map gentler than the road** (OSM's R 120 m for a real R 60 m): 3.0 m/s^2 with "Slow Down" 8 s before (7.1
  camera alone).
* **OSM nodes 60 m beyond the real bend:** 2.2 m/s^2.

**Unchanged without map data:** the owner's 6 drives replayed identically in every profile.

**Fixed on the way.** mapd's `MapCurvatures` was not a registered param, and the installed build raises
`UnknownKeyName` reading it: plannerd would have crashed with SCC-L and SCC-Map both on. It is in `params_keys.h` now
(the build on install compiles it).

**Needs:** SCC-Map on and the OSM data downloaded (Romania, 448 MB, already on the comma). The car's own map (next
section) needs only SCC-Map on.

## The car's own map, town stops and model switches (2026-12-02)

**What the car's own map is worth.** VW's navigation map sends the car its most likely route on CAN (PSD). It was
replayed on the owner's 6 drives (2.2 h moving) through opendbc's `SpeedLimitManager`.
- **Bends:** it showed 196 of 202 real bends (R ≤ 250 m) 150-400 m before them.
- **Placement:** within −22..+23 m of where they began (p10..p90).
- **False bends:** 10 of the 575 bends it showed were driven straight (2 %).
- **Range:** its route reached 808 m ahead (median), and under 500 m only 12 % of the time.
- **Sharpness is coarse:** VW's 8-bit code saturates near R 66 m and read 0.60-1.16 of the measured curvature. Turns at
  junctions are branch angles, not curvature, so it shows town corners far too gently.
- **Town boundary:** its flag for each road (inside a built-up area: the legal town boundary) matched the car's own
  limits:
  - 50 km/h 90 % of the time inside, 90 km/h 78 % of the time outside;
  - 25 changes, none flipping back within 15 s.

`SpeedLimitManager.get_route_ahead()` hands the bend segments ahead (to 1 km) and the street type on, independent of
the car's own predictive settings. They are logged in `carStateSP.routeAheadValid`, `routeCurvatureDist`,
`routeCurvature` and `streetType`.

**Town stops** (owner's choice):
- **In town** (the car's map says built-up area), a stop ahead lowers the set speed to 20 km/h at any speed, with the
  chime. That includes a 70 km/h boulevard; the ACC's 0.8 m/s² cannot stop from there, so you brake.
- **Out of town**, as before: the profile's 20 / 25 / 30 km/h under 70 km/h, a chime only above.
- **When the car's map does not know** (the first minutes of some drives): the last known state for 2 km, else a car
  limit of 50 km/h or less counts as town.
- **Changes** are taken after they hold 3 s.
- **Logged:** `longControl.inTown`.

**Fixed:** "Stop ahead" when pulling away from a crawl (route 97, 13 km/h). A stop now has to be one the plan slows to
from 23 km/h or more. On route 97 the false chime is gone, and the give-way stop chimes as before and now lowers
30 → 20.

**The car's map as a second source of bends for SCC-L** (with SCC-Map on, `car_map_bends.py`):
- **Same rules as mapd's:** a gentle start; only a partial slowdown until the camera confirms the bend; dropped for the
  drive when the camera sees straight there; alerts only once confirmed.
- **Taken sharper until confirmed:** as up to 1/0.75 sharper than it reads, and a read at VW's limit as at least
  R 40 m. This only deepens the first partial slowdown, never under the bend's own speed.
- **Once confirmed:** the camera's read sets the speed.

Closed loop (`test_scc_long_map.py`), the car's map alone, Standard, 8 bends from 50 to 130 km/h, read at its median,
40 % gentle, 16 % sharp, or 23 m either way:
- **Every bend taken under 2.3 m/s²** with no alert, the 90 → R 25 m hairpin included (2.6 m/s² before the
  "sharper until confirmed" rule).
- **A 16 %-sharp reading** costs one set-speed bounce and an entry 2-4 km/h under the bend's speed.
- **With mapd too, nothing changes.**
- **A bend only the car's map shows** costs 100 → 64 km/h once, with no alert.
- **Not fixed:** a route reaching only 500 m at 120-130 km/h is late (2.4-2.6 m/s², "Slow Down" 7-10 s ahead).

On the owner's drives (open-loop replay, 1.55 h engaged):

| | Without the car's map | With it |
|---|---|---|
| Slowdowns | 49 | 53 |
| Phantoms | 2 | 2 |
| Misses | 0 | 0 |
| "Slow Down" | 12 | 12 |

The 12 "Slow Down" alerts were all town corners and junction turns at 23-58 km/h, where the car's map has no curvature
to give: it neither helped nor hurt on those drives. Its gain is on fast rural bends, which those drives had few of.
Logged: `longControl.carMapState`.

**Crests: the owner's toggle, off by default** ("SCC-L: Keep Map Bends Over Crests", `SccLongCrestBothMaps`, VW with
SCC-L on, changed offroad only). With it on a bend both maps show is not ruled out by a camera that cannot see past a
crest. Logged: `longControl.crestBothMaps`. Closed loop, the camera seeing 80 m:

| | Off | On |
|---|---|---|
| Hairpin from 90 | 3.52 m/s², "Slow Down" | 2.26 m/s² |
| R 40 m from 70 | 3.29 m/s², 2 set-speed bounces | 2.22 m/s² |
| Other bends | — | unchanged |
| Price: a bend both maps show that is not there, from 100 | lowest 52 km/h | lowest 45 km/h |

**Model switches (Jetlink).** modeld counts every change of the driving model, published as
`modelDataV2SP.modelSwaps`:
- a Jetlink swap or hand-back;
- a fallback to the small model;
- a swap that falls back within its own frame, which leaves `modelV2.big` as it was.

SCC-L and the SCC-Map camera gate distrust the model for 5 s after any of them; before, they watched `big` alone.

**Unchanged:** the owner's 6 drives replay identically in every profile, with 10 km/h steps on and off. The only
difference is the removed false chime.

## plannerd crashed at the first map bend: fixed, and errors contained (2026-12-04)

**What happened.** Both drives on 2026-12-04 (routes `000000ba` and `000000bc`) ended in "TAKE CONTROL IMMEDIATELY /
Process Not Running: plannerd", about 3.5 and 5 minutes in, and openpilot stayed unavailable until the ignition was
cycled.
- **The trigger:** each time, SCC-L was about to slow for a map bend 200-220 m ahead, at 52-56 km/h.
- **The error:** `capnp KjException: Tried to set field 'active' ... unsupported type numpy.bool`.
- **The cause:** once engaged, openpilot's planner keeps its speed as a numpy scalar (`np.clip`) and hands it to SCC.
  The map bends' distances (both maps' dead reckoning) carried it, so a map bend's slowdown made SCC-L's flags numpy
  booleans, which capnp refuses. Camera bends and stops never touched it, which is why it only showed with map bends.
- **Why it never recovered:** manager does not restart a process that died: plannerd stayed dead until the ignition
  was cycled.
- **Reproduced** by replaying route `000000ba` through the real SP planner with the planner's numpy speed: the same
  exception at 207.3 s (the car: 207.8 s).

**Fixed at the cause.** Plain floats at every entry point: `SmartCruiseControl.update`, both map-bend sources,
`LongitudinalPlannerSP.update_targets`, SCC-L's `_publish`. Every field the planner publishes is coerced (bool, float,
int, numpy scalars to Python).

**Contained, in layers.**
1. **The SP planner** (`longitudinal_planner.py`) runs each feature apart: SCC (vision, map, SCC-L), the speed-limit
   resolver, Speed Limit Assist and the e2e alerts.
   - One that raises is paused for the rest of the engagement: its targets are dropped and the alert "Smart Cruise
     Paused: Error / Speed control resumes when you re-engage" shows (`sccFault`).
   - Meanwhile ICBM holds the car's set speed where it is: it never raises it into a bend a paused SCC-L was slowing
     for, and the driver's + / - still move it.
   - Once disengaged it is built afresh (at most once a second), so the next engagement starts clean.
   - A section of `longitudinalPlanSP` that cannot be filled is sent with its targets unset, never half filled.
2. **plannerd** skips a frame that raises (logged at most every 5 s). If frames keep failing for 1 s, it exits.
3. **manager** restarts plannerd when it dies (`RestartingPythonProcess`): a crash costs a few seconds and a
   re-engagement, not the rest of the drive.
4. **selfdrived:** ICBM raising is contained (built afresh, inactive, tried again after 1 s, the driver told for 3 s),
   and so is the steering warning.
5. **The car interface** (opendbc VW `carstate.py`): the car's speed limits and map (PSD) raising leave no limit and no
   route for that frame; steering and cruise carry on.

**Tests:**
- `test_planner_robustness`: the crash itself with the planner's numpy speed into a map bend, numpy values published,
  a refused value, a raising feature paused, alerted and rebuilt, all features failing, and plannerd restarted by
  manager.
- `test_selfdrived_sp_guards`, and opendbc `TestGen2SpeedLimitsNeverTakeCarStateDown`.
- **Mutation-checked:**
  - with the type fixes undone, the crash test fails and the guard reports the same capnp exception (SCC-L paused, no
    crash);
  - with the carstate guard undone, its test raises.

**Red lights that day (small model all day: the Jetlink link never came up, "no phone dialed in").**
- Three of the four stops were seen by the model late or not at all: 1 s before the driver braked, or never.
- At the fourth, the model showed it 3 s ahead. SCC-L asked for 20 km/h within a second, but ICBM still held off its
  1.9 s after the driver's own Set and + presses, and the driver braked first.

## Map phantoms in town and slowdowns too early: fixed (2026-12-05)

**What the owner reported** after city drives on Relaxed with 5b480d47e8: many phantom slowdowns from the map, and
for real bends the slowdown came far too early; it should account for the car's current speed.

**What the logs and the closed loop showed** (routes `000000ba`, `bb`, `bc` replayed with the logged OSM points and the
car's own map; `map_sim` with the fitted ACC):
- **Phantoms:** in town the maps' sharp "bends" are mostly junction corners on the path they guessed (VW's most likely
  path, mapd's way), which the car drives straight through.
  - An unconfirmed map corner took the car from 50 to 36-44 km/h.
  - The camera could rule it out only 8 s before, by which time the car had been slowing for 5 s or more.
  - On the city drives, 11 map slowdowns in 36 min: at least 2 on roads driven straight, and one taking a gentle
    town bend (R 190 m) from 75 to 52 km/h.
- **Too early:** a bend's slowdown started at the profile's `a_start`, as soon as it came into view: Relaxed's is
  0.12 m/s^2. A map bend started at `a_start` + 0.3.
  - The set speed came down 1.4-2.1 x the distance the ACC needs (at its 0.8 m/s^2).
  - The car then crawled at the bend's speed for 4.5-7 s before it.
  - On the logs, map slowdowns began 14-20 s before the bend.

**What changed** (`long_controller.py`):
1. **The maps' bends are used out of town only.** In town (the car's map: inside a built-up area, `Town`) they are
   ignored. With the town unknown (no position on the car's map yet, no limit), they are used only once the car has
   been over 60 km/h, and not again under 50 (a running bend slowdown carries on). The camera handles town bends.
2. **Just in time, from the current speed.** A bend's slowdown, the camera's or a map's, starts once reaching its speed
   from the speed the car will have there needs the profile's `curve_a_start`: Relaxed 0.5, Standard 0.55, Aggressive
   0.62 m/s^2, under the ACC's 0.8. The ACC is then asked for about that braking. The model's and stops' terms keep
   `a_start`.
3. **An unconfirmed map bend** still only lowers to the speed from which the ACC can finish once the camera confirms
   it. It now starts on the bend's own speed at `curve_a_start`, and only if that held speed is a real drop.
4. **A map bend the camera rules out while the car is slowing for it is held, not sped back up for.** The set speed
   stays where it is until the bend's place is in the camera's near field. Over a crest (the camera sees 80 m) the
   camera reads straight; without this the car sped back up and met a hairpin from 90 at 46 km/h.
5. **`Town`** no longer starts "out of town" from nothing: the car's map's first word is taken at once. Before, the
   map was used for the first 3 s of a drive in town.
6. **New logged fields:** `longControl.mapOff` (the maps not used now) and `mapDropHold`.

**Results, closed loop** (the map tests' 12 bends from 50 to 130 km/h, typical fix and the car's map; "start" is where
the set speed first came down, as a multiple of the distance the ACC needs at its 0.8 m/s^2; "crawl" is the time at the
bend's speed, within 5 km/h, before it):

| | Before: start, crawl | After: start, crawl |
|---|---|---|
| Relaxed, map bends | 1.40-2.11 x, 4.5-7.1 s | 1.09-1.83 x, 3.6-6.7 s |
| Standard, map bends | 1.13-1.82 x, 3.5-6.1 s | 1.13-1.77 x, 3.5-6.0 s |
| Aggressive, map bends | 1.18-1.79 x, 3.2-5.2 s | 1.16-1.68 x, 2.5-5.1 s |
| Relaxed, town bends (camera) | 1.09-1.47 x, 3.6-5.1 s | 1.09-1.29 x, 3.6-4.4 s |

| | Before | After |
|---|---|---|
| Map junction corner in town, 50 km/h (Relaxed) | 50 -> 36-44 km/h | nothing |
| Hairpin from 90 over a crest, one map | 3.52 m/s^2, 1 raise | 3.21 m/s^2, no raise |
| R40 from 70 over a crest, one map | 4.21 m/s^2, 4 raises | 3.10 m/s^2, no raise |

- No bend in any profile was taken over the plan's limit or raised an alert it did not raise before.
- A phantom out of town costs the same, within 1 km/h either way; a car-map one at 100 km/h about 1.5 km/h more (the
  hold).

**Results on the logs:**
- **City (open loop, Relaxed):** map slowdowns went from 11 to 3 in 36 min. All 3 are out of town: real bends at 85
  and 112 km/h, and a sharp turn already being driven at 25 km/h.
- **National roads and motorway at night** (route `a8`, car map): curve slowdowns 8 -> 6, 54 -> 46.6 s slowed,
  phantoms 1 -> 0, misses 0 -> 0, "Slow Down" 3 -> 3.
- **The full SP planner over `ba`, `bc` and `a8`** (planner numpy speeds): no exception, nothing paused.

**What the town gate gives up.** On a 70 km/h town road into an R 60 m bend, the camera alone is a little late:
2.3-2.4 m/s^2, with "Slow Down" 6 s before (`test_what_the_town_gives_up`).

**Tests:**
- `test_long_controller` `TestMapsNotInTown`, and the profile table.
- `test_scc_long_map`:
  - `TestMapsNotInTown`;
  - tighter early limits: start at most 1.8 x, crawl 8 / 7.5 / 7 s, down from 2.2 x and 8.5 / 8 / 7.5 s;
  - the town corner from 50 is the camera's;
  - phantoms tested out of town.

## A quick ignition cycle, the ACC's answer to SET, and starts behind a car (2026-12-06)

**What the owner reported** after three drives on 5d1f9162c (Relaxed): an error at the first start that needed a
reboot, phantom slowdowns, bends with no slowdown, and the car slow to pick up speed again. Only the last drive's 21
engaged minutes survived the deleter (route `000000cb`); the text logs cover all of them.

**The error at the first start.** The car was switched off and on within 6 s.
- qcomgpsd's stop hung past manager's 5 s wait and was killed; the start right after found the modem's diag port
  (`/dev/ttyUSB0`) gone and crashed. Manager never starts a process that exited again, so "Process Not Running:
  qcomgpsd" refused engaging for the whole drive.
- In the same 6 s the updater began rebuilding its staging overlay (`sudo rm -rf /data/safe_staging`, 7 GB). Killed when
  the car came back on, the deletion it had started ran on into the drive's start, and the panda's car safety was set
  16 s late ("Controls Mismatch" for 12 s).
- Without a connection the updater rebuilt that overlay at every 5 min retry while the car was parked: an unreachable
  server failed `git ls-remote` and dropped the overlay.

**The ACC's answer to a down press.** With its set speed well over the car's speed, this ACC answers SET (or the rocker
down) with the car's speed, not a 1 km/h or 10 km/h step. Fitted on 40 such answers in the owner's logs: it lands at
v + 0.67 + 0.035 v km/h (p90 0.5 km/h), from 4.5 km/h over the car's speed, nearly always from 7.5. ICBM assumed -1:
- SCC-L wanting 57 at 43 km/h got 45; a bend hold wanting 43 at 30 got 32;
- the set speed then sat 11-12 km/h under SCC-L's target, ICBM's raise kept restarting while the target moved, and the
  car stayed at 30 behind a car pulling away at 55 until the driver pressed the accelerator.

**Starts behind a car.** Following a car at 45 with the set speed at 70, both maps showed a junction turn 400 m ahead.
Projected to the set speed (the car was speeding up), the slowdown started there, and the car was at 29 km/h 250 m
before the turn until the driver pressed the accelerator.

**What changed:**
1. **qcomgpsd** waits up to 30 s for its diag port, stops in at most 1.5 s, and is a `RestartingPythonProcess`.
   selfdrived does not refuse engaging for it: the GPS is not used to steer or by the stock ACC.
2. **updated** keeps its overlay when git cannot reach the update server (`UpdateServerUnreachable`, network errors
   only: any other failure still rebuilds it), and does nothing for its first 60 s offroad (`OFFROAD_SETTLE_S`), so a
   quick ignition cycle never starts its heavy work. A check or download asked for from the UI ends that wait at once.
3. **ICBM** (opendbc `down_press_may_undershoot`, Gen 2 only) sends no down press that may land under its target: it
   waits for the car's speed to come up to where the press lands at or over it, or for the target to go under the car's
   speed. A fast step answered with the car's speed no longer turns Fast Steps off. The closed-loop plant answers down
   presses as this car does.
4. **SCC-L** projects the car's speed for a slowdown's start no higher than a close car ahead's (`projected(...,
   follow_lead=True)`). The warnings ("Slow Down", the curve-ahead notice) and stops still project to the set speed
   (`alert_start`), so a car ahead that turns off never hides one: frame for frame they are what they were before.

**Results, closed loop:**

| | Before | After |
|---|---|---|
| Speeding up from 37, bend 60 m ahead taken at ~50 (Relaxed) | entered at 41.8, 1.65 m/s^2 | 48.8, 1.58 m/s^2 |
| Following a car pulling away to 45, turn 450 m ahead (Relaxed) | first lowering 430 m before, crawl 8.2 s | 170 m, 6.8 s |
| The same, Standard | 386 m, 7.3 s | 155 m, 6.1 s |
| Lead lost in a bend (bend hold) | 51.7 km/h at most | 51.1 km/h at most |

The turn itself is entered and warned as before in every case, also when the car ahead turns off first. On the
`000000cb` replay the 400 m start is gone; nothing else changed.

**Checked after the install:** on the comma, the GPS daemon stopped and started again three times in a row (each stop
0.18 s, each start set up); the device suites pass. Over all 16 saved drives the real SP planner, ICBM and the VW
interface ran frame by frame with no exception, and the down-press wait never held a press over 1.5 s
(`~/Documents/tiguan-drives/analysis/harness/replay_all.py`).

**Review follow-ups (same day):** the warnings had followed the lead-capped start too (behind a close car speeding into a
sharp bend, the curve-ahead notice or "Slow Down" could differ; 170 of 504 test cases did): fixed with `alert_start`. A
fast step answered late, after ICBM's own 1 km/h presses had also been answered with the car's speed, turned Fast Steps
off: accepted now. A broken overlay git is rebuilt again, as before. The updater runs as soon as the car is off again
(a UI request in the first minute was lost); its own first wait is what keeps a quick ignition cycle light.

**Tests:** `test_qcomgpsd_start_stop`, `test_updated_offline`, `TestIcbmSetPressSnap` (ICBM and opendbc),
`TestSetPressSnap`, `TestFollowingIntoATurn`, `TestProjectedBehindALead` (the warnings, frame by frame).

## The car's own Lane Assist overrides openpilot (2026-11-23)

**What happened.** Night, light rain, wet road with streetlight streaks along the lane, left-hand curve at 64 km/h
(route `00000081--778c559776`, ~199 s, built-in model). openpilot requested the curve throughout, and increased the
request as the car drifted. Every HCA_03 frame reached the bus (none blocked), and the EPS reported HCA **active**.
Yet the wheel unwound from +8° to −2° in ~0.45 s, toward the outside of the curve, while the driver's torque was
negligible and opposed the motion. "Turn Exceeds Steering Limit" followed 0.55 s later, and the driver steered back
and braked.

**Why.** The car's own Lane Assist was switched on, as it was in every logged drive (it appears to re-enable at each
ignition). It turns active above ~60 km/h. Its camera's `LDW_02` showed it active from 184.9 s, then reacting
(yellow) from 195.9 s, with its distance to a line at 0.00–0.03 m for 3 s. The unwind moved the car away from that
line. On Gen 2 its steering request reaches the EPS over Ethernet: there is no `HCA_01` on CAN. The harness cannot
block it, and the EPS followed it over openpilot's request. Milder cases of the same pattern are in the `tiguan-mk3`
drive of 21 Nov and in the big-model drives. It is not caused by Jetlink, ICBM or the model.

**Alerts** (`CarStateIC.stockLaneAssistActive` / `stockLaneAssistIntervening`, from the stock `LDW_02` lamps):

| Stock lamps | Meaning | While openpilot or MADS steers |
|---|---|---|
| both lit | on, standing by (below ~60 km/h) | nothing |
| green only | active: it may steer | after 1 s: **"Turn Off the Car's Lane Assist"**, single chime |
| yellow only | steering now, reacting to a line | at once: **"TAKE CONTROL / Car's Lane Assist is steering"**, warning chime |

On the 23 Nov drive these signals would have given the reminder 13 s before the unwind and the take-control 2.9 s
before it. **Turn Lane Assist off in the car before every drive.** Then neither alert should appear, which the first
drive with it off should confirm: the lamp states with it off have not been logged yet.

## Vehicle selection

Settings → Vehicle → Volkswagen → **Volkswagen Tiguan 2025-26** (platform `VOLKSWAGEN_TIGUAN_MK3`).
Until the radar firmware below is added to the database the car is not auto-fingerprinted from
its VIN, so select it manually once; the selection persists across reboots (not across reinstalls).

## What changed and why

| Area | Problem on infiniteCable2 master | Fix |
|---|---|---|
| carstate | `SMLS_01` (stalk), `EA_01` (Emergency Assist) and the MADS `SMLS_01.FAS_Taster` read were unconditional. The CAN parser auto-subscribes every message it is asked for and a message that never arrives invalidates the parser → `canError` | reads gated on `MQB_EVO_GEN2` / `STOCK_EA_PRESENT`; `SMLS_01` not subscribed on Gen 2, blinkers from `Blinkmodi_02` |
| DBC (`vw_mqbevo_2024`) | `MEB_Side_Assist_01` carried a 2-bit `Motion_State` at bit 171 of a 16-byte message; `ESC_50` used the Gen 1 1-bit `Standstill` | layout aligned with the validated Gen 2 capture (`Standstill` bit 86; `ESC_50.Motion_State` 171/2) |
| ICBM button frame | `create_acc_buttons_control` named 5 signals and zeroed the other 12 (`GRA_Typ468` button-type coding, `GRA_TravelAssist`, …) | stock frame carried through; only `Setzen`/`Wiederaufnahme`/`Abbrechen` asserted; driver bits `Hoch`/`Runter`/`Zeitluecke` always cleared (never echoed to the ACC) |
| ICBM echo | on a camera harness openpilot reads its own transmitted `GRA_ACC_01` back and treated it as a driver set/resume press | carstate ignores set/resume bits for 5 frames after each own transmission |
| ICBM dispatch | `MQB_EVO` cars fell through to `mqbcan` | `(MEB \| MQB_EVO)` like the rest of the port |
| button timers | module-level `CRUISE_BUTTON_TIMER` dict was aliased by two classes; a timer whose release event is missed synthesised long-press speed changes forever | `.copy()`; timer dropped after 15 s |
| vehicle list | generic "MQBevo Gen 2" entries were hand-edited into `car_list.json` | generated from `platform_list.py` (test passes again) |

Panda safety was not modified. The bits it inspects in `GRA_ACC_01` (13 cancel, 16 set, 19 resume)
are set exactly as before; see `opendbc/car/volkswagen/tests/test_mqbevo_gen2.py::TestGraAccButtonFrame`.

## Findings from the first drive logs (2026-09-06)

* **ICBM walked the set speed down** because the stalk goes to the car, which applies its own step: on this
  Tiguan a `+` tap jumps to the next multiple of 10 km/h (21 → 40 in the log) while openpilot assumed +1 and
  then clipped to its 30 km/h floor. ICBM "corrected" the car back down to 30, one press at a time. openpilot
  now adopts the car's resulting set speed for 1.5 s after any driver button (`cruise_ext.py`,
  `sync_v_cruise_with_car`). Without a driver press openpilot stays authoritative, so limiters still work.
* **"Steering Fault May Be Imminent"** came from the HCA-status watchdog counting a harmless 10–20 ms
  `active → ready → active` blip that the EPS produces once per second (a stock camera 1 Hz message is
  forwarded just before it; steering resumes on the next frame). The watchdog now counts only excursions that
  are sustained (≥ 50 ms) or in rapid succession (< 250 ms apart), which still catches the flapping it was
  written for. Turning **Lane Assist off in the car** is still recommended on Gen 2: the stock request
  reaches the EPS over Ethernet and cannot be blocked by the harness.
* The car's ACC minimum set speed is 20 km/h, which is what `MAX 20` on the HUD shows at a standstill.
* Do not enable sunnypilot Longitudinal Control (alpha) on Gen 2: there are no decoded radar objects.

## Second update (2026-09-07): hold set speed, 20 km/h floor, route data on bus 0

* **ICBM: Hold Set Speed** (new toggle, on by default). ICBM tracks the set speed you selected, lowered only by
  Smart Cruise Control / Speed Limit Assist, and restores it afterwards. The stock radar ACC keeps its own
  acceleration and lead following; the car is never asked for more than you set. Previously ICBM chased the
  planner's MPC speed, which produced a dip after every `+`, a slow ramp, ±1–8 km/h hunting and vision-lead
  following through button presses. ICBM also pauses for 1.5 s after any stalk press and openpilot no longer
  adopts the car's reaction to ICBM's own presses.
* **ICBM minimum set speed 20 km/h on MQB Evo Gen 2** (Tiguan 2025-26, RS3 2026): the ACC accepts 20, so curve
  logic can act in tight city corners. Other cars keep 30.
* **VW route data (PSD_04/05/06) is read from bus 0** on camera-integrated cars. The car's own map delivers
  speed limits (50/30/20 zones in the drive logs) to the "Car" speed-limit source; camera sign recognition is
  not on CAN on Gen 2 and stays unavailable. Use **Car First** with OSM as fallback.

## Third update (2026-09-07): Speed Limit Assist as a cap under your set speed

On a stock-ACC car SLA used the "confirmation" flow: every new limit gave you 5 s to press `-`/`+`, otherwise it
went inactive, and any set-speed change also cancelled it (below 80 km/h a confirmation was always required).
When it did activate it replaced your set speed with the limit. Now, with ICBM, SLA works like the car's own
speed-limit response: your set speed is the ceiling, `limit + offset` is applied underneath it automatically, and
the target goes back up to your set speed (never above) when the limit rises. Curves from SCC Vision / Map are
applied on top (lowest wins). If no limit is known, the last known one keeps applying ("Auto adjusting to last speed limit").

### Verified against the 2026-09-07 drive logs (routes 9, a, b)

* Hold mode works as designed: openpilot's set speed stays where you put it, the car's set speed only moves when
  SCC Vision / Map lowers it (e.g. 70 -> 28 in a bend, then back to 70). The "Car" speed-limit source delivers
  50 / 30 / 20 zones from the car's map on bus 0.
* SLA confirmed broken as described: 70 set in a 50 zone for minutes with SLA `inactive`; a 30 zone at 70 km/h
  (route 9, 817 s) only produced a `preActive` prompt. Fixed by the cap mode above.
* Found and fixed from the same logs: ICBM kept pressing `+` (= RESUME on VW) while braking from 34 to 1 km/h
  (route a, 175-181 s). ICBM now never presses below 7 km/h or while the car reports standstill. Raising the set
  speed back up now waits 2 s after a limiter clears (no more 70 -> 54 -> 70 bursts when Vision flickers), lowering
  is immediate. Map "limits" of 5 km/h on parking areas are ignored by the cap (anything under 20 km/h).
* Note: the car reports `ESC_50.Motion_State` = 1 at standstill and 0 when moving; the code expects 3, so
  `cruiseState.standstill` is never set on this car. Left unchanged on purpose: a correct flag would also enable
  openpilot's automatic RESUME after a lead pulls away (controlsd), which is a behaviour change to decide on separately.

## Driver monitoring timings (2026-09-08)

Alert timers doubled by owner choice (`selfdrive/monitoring/policy.py`), balancing comfort against the upstream
EU-regulation margin. No alerts below 10 km/h as before.

| Policy | Alert 1 | Alert 2 (orange, chime) | Alert 3 (red, continuous) |
|---|---|---|---|
| Vision (face seen, looking away / eyes closed / phone) | 10 s (was 5) | 16 s (was 8) | 26 s (was 13) |
| Wheel-touch (no face, or model uncertain 10 s) | 10 s (was 5) | 30 s (was 15) | 50 s (was 25) |

Unchanged: recovery when you look back (proportionally the same), wheel touch resets in wheel-touch policy, red
escalation (5 s of ignored red -> force decel, ICBM walks the set speed to 20 km/h, steering assist suspended),
lockout after two reds or one ignored red (1 / 5 / 15 / 30 min). Side effect of the scaling: after an orange
"no face" alert, being visible refills the wheel-touch budget in ~16 s instead of ~8 s.

## Recommended settings for stock ACC + ICBM

* Cruise: ICBM **on**, Hold Set Speed **on**, Smart Cruise Control Vision on / Map off until Romania OSM is
  downloaded, Speed Limit **Warning** first; Customize Source → **Car First**; then Assist with Fixed +10.
* infiniteCable: "VW: Lateral Correction (Recommended)" on; the four "VW: Speed Limit …" toggles off
  until the car's reported limits have been checked in Info mode.
* sunnypilot Longitudinal Control (alpha) **off** — Gen 2 has no decoded radar objects.
* The car's own **Lane Assist off** before every drive: it can override openpilot's steering (see 2026-11-23 above).

## Verify on the car

1. Engage at 50 km/h with ICBM on and every limiter off: the set speed must hold.
2. Blinkers, blind-spot (side assist), cluster set-speed display, traffic-sign display in Info mode.
3. `Motor_54.Engine_On` is decoded from the Gen 1 Evo layout and is not yet confirmed on Gen 2. It only
   masks transient TSK faults while the engine is off; if ACC faults are ever hidden, report it.

## Enable VIN auto-fingerprinting

Capture the radar firmware once (device SSH):

```bash
cd /data/openpilot && python3 -c "
from openpilot.common.params import Params; from openpilot.cereal import messaging, car
cp = messaging.log_from_bytes(Params().get('CarParamsPersistent'), car.CarParams)
[print(fw.ecu, hex(fw.address), fw.fwVersion) for fw in cp.carFw]"
```

Add the `fwdRadar` (0x757) string to `CAR.VOLKSWAGEN_TIGUAN_MK3` in
`opendbc/car/volkswagen/fingerprints.py`. VIN `WVGZZZCT…` (WMI `WVG`, chassis `CT`) then matches without
manual selection; `test_vin_matching_selects_the_right_gen2_platform` already covers the VIN side.
