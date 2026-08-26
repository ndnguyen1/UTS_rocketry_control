# mpc_v1.c — Update Log

## 1. Diagnosis: not yet a real MPC

`airbrake_update_mpc` / `MPC()` were flagged as not actually implementing MPC:

- No proper cost function — `apogee_error` originally returned a raw signed
  `target - predicted` value, not something being minimized.
- No real optimizer — `MPC()` grid-searches 5 fixed candidates
  (`current_u ± 0.1, ± 0.2`) instead of solving for an optimum.
- Riccati/LQR is **not** the right next step: LQR solves a linear-dynamics +
  quadratic-cost problem via closed-form gain (Riccati recursion), but this
  system is a single saturating scalar actuator with nonlinear drag dynamics
  (`calcCd` polynomial, exponential atmosphere). Getting to LQR would mean
  linearizing the model (iterative LQR) and then bolting constraint handling
  on top — more machinery than the problem needs. A direct nonlinear
  (shooting-method) optimizer over the single scalar `u` is the right fit.

## 2. Compile fixes (mpc_v1.c)

The file did not compile. Fixed:

- Added missing `#include <math.h>` (for `exp`) and `#include <stdio.h>`
  (for `printf`) — both were implicit-declaration errors under C11.
- `generate_u_candidates()` return/variable type was written as `u_candidates`
  in two places (lines ~112, ~153 pre-edit) but the typedef is
  `u_candidates_struct` — fixed both.
- `airbrake_update_mpc` called `generate_u_candidates()` with zero arguments
  against a signature requiring `float current_u` — this call was dead code
  anyway (`MPC()` already generates its own candidates internally), so it was
  removed rather than fixed.
- Verified clean compile (`gcc -std=c11 -Wall -Wextra`) against stub headers
  standing in for the project's real headers (`airbrake.h`,
  `airbrake_config.h`, `flight_sensors.h`, `servo.h`, `flight_state.h`), which
  aren't present in this directory.

## 3. Cost function design (discussed, not fully wired in yet)

Agreed design for the MPC cost, driven by one constraint: **airbrakes can
only add drag, never energy** — so once undershooting, the only lever is
retracting toward `u = 0` as fast as the actuator allows.

Two-branch control law, using `e = h_pred(u_prev) - target`:

- **Undershoot (`e < 0`):** no optimization — go straight to the rate limit:
  `u_cmd = clamp(u_prev - max_step, 0, 1)`.
  (Servo deploy/retract rate is confirmed symmetric, so this uses the same
  `max_step` as deployment — it's not a hardware asymmetry, just a "no soft
  penalty on retraction, always take the full allowed step" rule.)
- **Overshoot (`e >= 0`):** minimize a weighted quadratic cost
  ```
  J(u) = w_over   * (h_pred(u) - target)^2   // tracking term
       + w_deploy * (u - u_prev)^2           // rate/smoothing term
  ```
  subject to `u ∈ [u_prev, u_prev + max_step] ∩ [0, 1]`.

Rationale for the two branches: the rate-limit *constraint* is symmetric
(hardware fact), but the cost *weighting* doesn't have to be — deploying
should be smoothed to avoid servo wear/jerk, retracting should always use
the full allowed rate since it's the only recovery lever. Deadband/hysteresis
around `e = 0` (to avoid chatter from sensor noise flipping branches) was
raised and explicitly deferred — not a current concern.

Not yet decided/implemented: the branch-selection logic itself (undershoot
bang-bang vs. overshoot optimization) is not yet wired into `MPC()` or
`airbrake_update_mpc` — see open items below.

## 4. Code changes: `apogee_error` → real cost function

`apogee_error` was rewritten from a raw signed error into the tracking +
rate cost `J(u)` (the overshoot-branch formula above):

```c
#define AIRBRAKE_MPC_W_OVER    1.0f   // placeholder, needs tuning
#define AIRBRAKE_MPC_W_DEPLOY  1.0f   // placeholder, needs tuning

static float apogee_error(float target, float altitude, float velocity, float A, float u, float u_prev){
    float track_error = predict_apogee_numberical_integration(altitude, velocity, A) - target;
    float rate_error = u - u_prev;
    return (AIRBRAKE_MPC_W_OVER * track_error * track_error)
         + (AIRBRAKE_MPC_W_DEPLOY * rate_error * rate_error);
}
```

Consequences of this change:

- Signature grew from `(target, altitude, velocity, A)` to
  `(target, altitude, velocity, A, u, u_prev)` — both call sites in `MPC()`
  updated to pass the relevant `u` and `current_u`.
- The old `candidate_error > 0` guard in `MPC()`'s loop was removed — it made
  sense for the old signed-error semantics but is vacuous now that cost is
  always `>= 0`; the loop is now a plain `candidate_error < current_error`
  minimization.
- `AIRBRAKE_MPC_W_OVER` / `AIRBRAKE_MPC_W_DEPLOY` are placeholder weights
  (`1.0f`) added locally in `mpc_v1.c` (since `airbrake_config.h` isn't in
  this directory) — move into the real config header and tune once flight/
  CFD data is available.

## 5. Contract that `airbrake_update_mpc` must match

Reviewed what the working `airbrake_update` (non-MPC) function does, since
`airbrake_update_mpc` needs to match the same contract:

- `airbrake_init`: no calls, just resets `s_last_fraction` and
  `s_predicted_apogee` to 0.
- `airbrake_update`: gate (`airbrakes_allowed`) → predict
  (`predict_apogee_energy`) → P-control law → saturate (`clampf`) → slew-limit
  against `s_last_fraction` → `servo_set_fraction(SERVO_AIRBRAKE,
  s_last_fraction)` → `return s_last_fraction`.

## 6. Horizon decision: stay at control-horizon-1

Discussed whether the MPC should optimize a *sequence* of future `u` values
(control horizon > 1) instead of one value held constant across the whole
simulated trajectory to apogee. Decided **not** to extend it:

- Extending would require: (a) `predict_apogee_numberical_integration`
  reworked to take a schedule of `u` values instead of one fixed `A`, (b) the
  slew constraint applied between every consecutive pair in that schedule,
  and (c) golden-section search (1-D only) replaced with an N-dimensional
  optimizer (e.g. coordinate descent with warm-starting).
- Not worth it here: each single cost evaluation is already a full forward
  integration to apogee (hundreds of `dt=0.1` steps), the actuator's effect
  on the trajectory is monotonic (more `u` → strictly more drag → strictly
  lower apogee, no complex tradeoffs to plan around), and receding-horizon
  control re-solves every cycle anyway — so "planning ahead" mostly
  re-decides something that gets redone next cycle regardless.
- Staying at horizon-1 keeps the optimizer 1-D, which is what makes
  golden-section search (below) a good fit.

## 7. Real optimizer: golden-section search replaces the 5-candidate grid

The old grid search (`generate_u_candidates`, `u_candidates_struct`, the
hardcoded `±0.1 / ±0.2` offsets) has been **removed entirely** and replaced
with golden-section search — a derivative-free 1-D minimizer, needed because
`h_pred(u)` only exists as a forward-integration loop (no closed-form
gradient) and the old grid didn't even respect the actuator's real slew
bound.

```c
static float mpc_cost(float u, float altitude, float velocity, float A_rocket, float A_airbrake, float u_prev){
    float area = calculate_Area(A_rocket, A_airbrake, u);
    return apogee_error(AIRBRAKE_TARGET_APOGEE_M, altitude, velocity, area, u, u_prev);
}

static float golden_section_search(float a, float b, float altitude, float velocity, float A_rocket, float A_airbrake, float u_prev){
    const float invphi = 0.6180339887f;   /* 1/phi */
    float c = b - invphi * (b - a);
    float d = a + invphi * (b - a);
    float f_c = mpc_cost(c, altitude, velocity, A_rocket, A_airbrake, u_prev);
    float f_d = mpc_cost(d, altitude, velocity, A_rocket, A_airbrake, u_prev);

    for (int i = 0; i < AIRBRAKE_MPC_GSS_ITERS; i++) {
        if (f_c < f_d) {
            b = d; d = c; f_d = f_c;
            c = b - invphi * (b - a);
            f_c = mpc_cost(c, altitude, velocity, A_rocket, A_airbrake, u_prev);
        } else {
            a = c; c = d; f_c = f_d;
            d = a + invphi * (b - a);
            f_d = mpc_cost(d, altitude, velocity, A_rocket, A_airbrake, u_prev);
        }
    }
    return (a + b) * 0.5f;
}

static float MPC(float current_u, float altitude, float velocity, float A_rocket, float A_airbrake, float max_step){
    float a = clampf(current_u - max_step, 0.0f, 1.0f);
    float b = clampf(current_u + max_step, 0.0f, 1.0f);
    return golden_section_search(a, b, altitude, velocity, A_rocket, A_airbrake, current_u);
}
```

Key points:

- **Bracket is the real slew interval now**: `[current_u - max_step,
  current_u + max_step] ∩ [0, 1]`, where `max_step = AIRBRAKE_SLEW_RATE_PER_SEC
  * dt` — computed in `airbrake_update_mpc` and passed into `MPC()` (which
  needed a new parameter for it, replacing the arbitrary hardcoded offsets).
- **Fixed iteration count** (`AIRBRAKE_MPC_GSS_ITERS = 15`, a `#define`)
  instead of a tolerance-based `while` loop. This matters for real-time
  flight code: a tolerance loop's runtime depends on the input (how the
  numbers happen to land), so you can't prove in advance how long it takes.
  A fixed count means a provable, constant number of forward-integration
  calls every single cycle — you can bench "15 iterations = X ms" once and
  know that's the cost forever, which is what's needed to guarantee the
  control loop meets its deadline.
- Each iteration after the first needs only **1** new cost evaluation, not 2
  — one of the two interior points (`c`, `d`) carries over from the previous
  iteration, which is the reason golden-ratio spacing is used instead of
  plain bisection.
- This still only implements the **overshoot-branch optimization** — the
  undershoot bang-bang branch from section 3 is not yet wired in; right now
  `MPC()`/`golden_section_search` will search across the full `±max_step`
  bracket regardless of over/undershoot.

## 8. Call chain walkthrough + golden-section mechanics (understanding check)

Confirmed the full call chain from `MPC()` down to the physics model:

```
MPC(current_u, ..., max_step)
  -> clampf() x2 builds the search bracket [a, b] = [current_u-max_step, current_u+max_step] ∩ [0,1]
  -> golden_section_search(a, b, ...)
       -> mpc_cost(u, ...)          // per candidate u
            -> calculate_Area(A_rocket, A_airbrake, u)
            -> apogee_error(target, altitude, velocity, area, u, u_prev)
                 -> predict_apogee_numberical_integration(altitude, velocity, area)   // forward sim
                 -> returns J(u) = w_over*(predicted-target)^2 + w_deploy*(u-u_prev)^2
```

One clarification worth keeping: `clampf` here is **not** a post-search output
clamp. It's used to build valid bracket endpoints *before* the search runs.
`golden_section_search` always returns a value that's a weighted average of
its `a`/`b` inputs, so the result is automatically within `[a, b]` — no
clamping is needed on the way out.

**Golden-section search mechanics, walked through with numbers** (`a=0.0,
b=0.4`, `invphi≈0.618`):

- Interior points: `c = b - invphi*(b-a) = 0.153`, `d = a + invphi*(b-a) = 0.247`.
- Evaluate `J(c)` and `J(d)` (2 forward simulations).
- Since `J` is assumed unimodal (one dip, no other local minima): if
  `J(c) < J(d)`, the minimum can't be past `d`, so discard `[d,b]` and keep
  `[a,d] = [0.0, 0.247]`. Otherwise discard `[a,c]` and keep `[c,b]`.
- **Reuse trick**: when the bracket narrows to `[a,d]`, recomputing the
  interior points for that *new* bracket puts one of them exactly on the old
  `c` — a value already evaluated. This is a structural property of the
  golden-ratio split (not a coincidence), and it's why the code does:
  ```c
  b = d; d = c; f_d = f_c;         // old c slides into the d slot, reusing its cost
  c = b - invphi * (b - a);        // only this one is genuinely new
  f_c = mpc_cost(c, ...);          // 1 new evaluation per iteration, not 2
  ```
  Plain bisection (splitting at the midpoint) doesn't have this property and
  would cost 2 new evaluations every round instead of 1.
- Repeated for the fixed `AIRBRAKE_MPC_GSS_ITERS = 15` rounds, the bracket
  shrinks by `~0.618x` each round → ~0.058% of its original width after 15
  rounds. Return `(a+b)/2` as the answer.

## 9. `airbrake_update_mpc` reaches parity with `airbrake_update`

Confirmed `airbrake_update_mpc`'s contract should match `airbrake_update`
(section 5) — same signature, same gate/predict/saturate/slew/actuate/return
shape — and wired in the missing back half:

- Removed the stale "STEP 3 - PROPORTIONAL CONTROL LAW" comment block left
  over from copy-pasting `airbrake_update` as a template — it doesn't apply
  since `MPC()` already produces `output_u` directly via optimization, there
  is no separate P-law step in the MPC path.
- **STEP 3 (saturate):** `clampf(output_u, AIRBRAKE_DEPLOY_MIN,
  AIRBRAKE_DEPLOY_MAX)`. Technically redundant since `MPC()`'s search
  bracket is already built from `[0,1] ∩ [current_u ± max_step]`, but kept as
  defense-in-depth, same philosophy as the STEP 0 gating checks.
- **STEP 4 (slew limit):** identical pattern to `airbrake_update` — clamp the
  step to `±max_step`, update `s_last_fraction`.
- Added the previously-missing `servo_set_fraction(SERVO_AIRBRAKE,
  s_last_fraction)` call and `return s_last_fraction`.

Recompiled clean against the stub headers — only remaining warning is the
pre-existing unrelated dead `A_total` static (see open items).

`airbrake_update_mpc` is now a genuine drop-in replacement candidate for
`airbrake_update` at the call-site level (matching signature *and*
behavior), modulo the still-open branch-logic/tuning items below.

## 10. Undershoot/overshoot branch wired in

Implemented the branch from section 3, placed right after STEP 1 in
`airbrake_update_mpc` since `s_predicted_apogee` computed there (using the
*current committed* fraction `s_last_fraction`) already is `h_pred(u_prev)` —
no extra computation needed to decide the branch:

```c
float max_step = AIRBRAKE_SLEW_RATE_PER_SEC * dt;
float output_u;

if (s_predicted_apogee < AIRBRAKE_TARGET_APOGEE_M) {
    // Undershoot: brakes can't add energy back, so retract at the full
    // slew rate. No optimization needed - the answer is the edge of the
    // feasible step, by construction.
    output_u = clampf(s_last_fraction - max_step, 0.0f, 1.0f);
} else {
    // Overshoot: run the golden-section optimizer as before.
    output_u = MPC(s_last_fraction, altitude_m, velocity_ms, A_rocket, A_airbrake_max, max_step);
}
```

Both branches feed into the same STEP 3/4 saturate → slew → actuate → return
pipeline unchanged (section 9). Used `<` rather than `<=` at the exact-target
boundary: routing the exact-hit case into "retract by one step" is harmless
(gets corrected next cycle either way), and it avoids running the optimizer
just to confirm `u_prev` is already near-optimal.

Side benefit: the undershoot path is also cheaper — it skips the ~30
forward-integration calls golden-section search would otherwise make, since
no search is needed.

Recompiled clean against the stub headers (only the pre-existing `A_total`
warning remains).

## 11. Adaptive retargeting when the configured target is unreachable

Added a fallback for the case where the rocket undershoots persistently even
fully retracted — i.e. the configured `AIRBRAKE_TARGET_APOGEE_M` is
physically unreachable. Rather than have the controller chase an impossible
target for the rest of the flight, it retargets downward after enough
consecutive undershoot cycles:

```c
#define AIRBRAKE_MPC_RETARGET_STREAK    30    // consecutive undershoot cycles before retargeting
#define AIRBRAKE_MPC_RETARGET_FRACTION  0.95f // retarget to 95% of best predicted apogee

static float s_target_apogee;      // working target; may be readjusted downward if unreachable
static int   s_undershoot_streak;  // consecutive undershoot cycles, for retargeting
```

In `airbrake_update_mpc`'s STEP 2 branch:

```c
if (s_predicted_apogee < s_target_apogee) {
    s_undershoot_streak++;
    if (s_undershoot_streak >= AIRBRAKE_MPC_RETARGET_STREAK) {
        s_target_apogee = AIRBRAKE_MPC_RETARGET_FRACTION * s_predicted_apogee;
        s_undershoot_streak = 0;
    }
    output_u = clampf(s_last_fraction - max_step, 0.0f, 1.0f);
} else {
    s_undershoot_streak = 0;
    output_u = MPC(s_last_fraction, altitude_m, velocity_ms, A_rocket, A_airbrake_max, max_step, s_target_apogee);
}
```

Notes:

- `target` had to be threaded through as a real parameter into `mpc_cost`,
  `golden_section_search`, and `MPC` (previously they read the
  `AIRBRAKE_TARGET_APOGEE_M` macro directly) since the target can now change
  mid-flight.
- The streak resets to 0 on any overshoot cycle (no longer stuck) and again
  immediately after a retarget, so it takes another full streak at the *new*
  target before retargeting again — it won't ratchet down every single
  cycle.
- `s_target_apogee` is (re)initialized to `AIRBRAKE_TARGET_APOGEE_M` in
  `airbrake_mpc_init`.
- `AIRBRAKE_MPC_RETARGET_STREAK` was initially set to 10, then raised to 30
  — flagged that at whatever the real control-loop rate turns out to be, a
  short streak risked mistaking brief Kalman noise for a genuinely
  unreachable target; not independently re-verified against real loop
  timing yet.

## 12. Integration-loop safety cap

Fixed the unbounded-loop risk flagged in section 9's open items, before
starting testing (physical constants left for the user to fill in
separately):

```c
#define AIRBRAKE_MPC_MAX_INTEGRATION_STEPS 2000  // ~200s of coast at dt=0.1s

static float predict_apogee_numberical_integration(float altitude, float velocity, float A){
    ...
    int steps = 0;
    while (v_pred > 0 && steps < AIRBRAKE_MPC_MAX_INTEGRATION_STEPS) {
        ...
        steps++;
    }
    return(h_pred);
}
```

2000 steps (~200s of simulated coast at `dt=0.1s`) is far beyond any real
flight, so normal-case behavior is unaffected — this only kicks in if
`calcCd`'s regression (or bad physical constants) ever makes `acc`
non-negative and `v_pred` stop decreasing, which would otherwise spin this
loop forever. Matters more now than it used to, since this function runs
~30x per control cycle via golden-section search.

Recompiled clean against the stub headers (only the pre-existing `A_total`
warning remains).

## 13. Open items / next steps

- [ ] Move `AIRBRAKE_MPC_W_OVER` / `AIRBRAKE_MPC_W_DEPLOY` into
      `airbrake_config.h` and tune against real data.
- [ ] `A_rocket`, `A_airbrake_max`, `m` in `airbrake_mpc_init` are still
      placeholder values ("UPDATE VALUE PLS") — user is filling these in
      separately.
- [ ] Sanity-check `J(u)` is actually unimodal over `[0,1]` once real CFD/Cd
      data is available — golden-section search assumes this and it hasn't
      been verified against real numbers yet.
- [ ] Double-check `AIRBRAKE_MPC_RETARGET_STREAK = 30` against the real
      control-loop rate once known, to confirm it's long enough in wall-clock
      time to rule out sensor noise rather than genuine unreachability.
- [ ] No guard against calling `airbrake_update_mpc` before
      `airbrake_mpc_init` — if skipped, `A_rocket`/`A_airbrake_max`/`m`/`g`
      are all zero, and `acc = -D/m - g` divides by zero on the first call.
      Confirm the test harness always calls init first.
- [ ] `A_total` static is declared but never used — dead, can be removed.
