#include "airbrake.h"
#include "airbrake_config.h"
#include "flight_sensors.h"
#include "servo.h"
#include "flight_state.h"
#include <math.h>
#include <stdio.h>

static float s_last_fraction;       /* previous deploy command, for slew limiting */
static float s_predicted_apogee;    /* last predicted apogee, for telemetry */


//------ Nathan's Additions -----------------------------------------------//
    // adding in some features of the physical plant
static float A_rocket;          //area of the rocket on it own
static float g;                 //gravity = 10 obv
static float A_airbrake_max;    //maximum area of the airbrake
static float m;                 //mass of our rocket
static float rho;
static float A_total;
static float acc;               //acceleration
static float Cd;                //drag coefficient
static float D;                 //drag force
static float dt;                //numerical integration time step

/* MPC cost weights (tunable). w_over penalizes predicted-apogee tracking
 * error, w_deploy penalizes fast changes in u. Move into airbrake_config.h
 * once you have real values to tune against flight/CFD data. */
#define AIRBRAKE_MPC_W_OVER    1.0f
#define AIRBRAKE_MPC_W_DEPLOY  1.0f

/* Fixed iteration count for golden-section search: deterministic runtime
 * (bounded number of forward-integration calls) rather than a tolerance-based
 * while loop, which matters for a real-time flight computer. 15 iterations
 * shrinks the bracket to ~0.058% of its original width - far finer than the
 * per-cycle slew interval it's searching. */
#define AIRBRAKE_MPC_GSS_ITERS 15

/* If we undershoot this many consecutive cycles, the configured target is
 * treated as unreachable (even fully retracted) and we retarget to a
 * fraction of the best apogee we can actually predict, rather than chasing
 * an impossible target for the rest of the flight. */
#define AIRBRAKE_MPC_RETARGET_STREAK    30
#define AIRBRAKE_MPC_RETARGET_FRACTION  0.95f

/* Safety cap on the forward-integration loop: ~200s of coast at dt=0.1s is
 * far beyond any real flight, but without a cap a pathological input (e.g.
 * calcCd's regression producing a negative Cd outside its fitted range)
 * could make v_pred never decrease and spin this loop forever - and this
 * function is called ~30x per control cycle via golden-section search. */
#define AIRBRAKE_MPC_MAX_INTEGRATION_STEPS 2000

static float s_target_apogee;      /* working target; may be readjusted downward if unreachable */
static int   s_undershoot_streak;  /* consecutive undershoot cycles, for retargeting */

//------ end Nathan's Additions ------------------------------------------//



/* Force x into [lo, hi]. Saturation is fundamental to real actuators: a servo
 * cannot deploy to 1.3 or -0.2, so every controller MUST clamp its output. */
static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/*
 * Predict apogee from current state using the ENERGY METHOD.
 *
 *   Conservation of mechanical energy during coast, ignoring drag:
 *       KE_now + PE_now = PE_apogee     (KE at apogee = 0, since v = 0 there)
 *       (1/2) m v^2 + m g h = m g h_apogee
 *   Mass cancels:
 *       h_apogee = h + v^2 / (2 g)
 *
 *  The term v^2/(2g) is "how much more height this velocity buys us if gravity
 *  were the only force." Because we ignore drag, this OVERESTIMATES apogee (real
 *  drag will steal some of that energy). Overestimating is the SAFE direction
 *  for airbrakes: it makes the controller deploy slightly early/eager, biasing
 *  toward undershoot rather than blowing past the target.
 *
 *  Limitation: the overestimate is worst when fast (drag ~ v^2 is largest), and
 *  shrinks as we slow near apogee. Once you have flight data you'll either add a
 *  drag term (-> forward integration) or fold the bias into Kp.
 */
static float predict_apogee_energy(float altitude_m, float velocity_ms) {
    return altitude_m + (velocity_ms * velocity_ms) / (2.0f * AIRBRAKE_G);
}

static bool airbrakes_allowed(const FlightSensorData *d) {
    if (FSM_get_state() != STATE_COAST)                    return false;
    if (d->kalman_velocity <= 0.0f)                        return false;
    if (d->kalman_velocity > AIRBRAKE_V_BRAKE_MAX_MS)      return false;
    if (d->kalman_altitude < AIRBRAKE_ALT_BRAKE_MIN_M)     return false; 
    return true;
}

//------ Nathan's Additions -----------------------------------------------//

/*
    This is Mason's Cd calculation. It's a polynomial regression of the CFD data. 
    It is tuned to the old rocket shape and once we get new CFD data, we should 
    replace this function with the new regression equation.
*/
static float calcCd(float A, float rho, float v) {
    return  1.2713593f
        + (-89.295723f)  * A
        + (-0.13991502f) * rho
        + (-0.0006423065f) * v
        + 2402.8217f     * A   * A
        + 5.0624507f     * A   * rho
        + 0.011055673f   * A   * v
        + 0.0020892442f  * rho * rho
        + 6.7298901e-7f  * v   * v;
} 

/*
    There are 3 ways we can design the controller: 
    1.  Use the energy method to predict apogee and control that (Method used in v0)
        This doesnt 
    2.  Use Mason's velocity planner and control the velocity (Controls a proxy rather 
        than the actual apogee)
    3.  Numerically integrates acceleration twice to get the predicted apogee and control
        that. This is the most accurate method, but it is also the most computationally expensive.
    Number 1 is already implemented and we will now implement number 3. 
*/

// calulating the total area of the rocket
static float calculate_Area(float A_rocket, float A_airbrake, float u){
    return(A_rocket + A_airbrake*u);
}

// find acceleration and take the numeric double integral
static float predict_apogee_numberical_integration(float altitude, float velocity, float A){
    float v_pred = velocity;
    float h_pred = altitude;
    dt = 0.1;

    int steps = 0;
    while (v_pred > 0 && steps < AIRBRAKE_MPC_MAX_INTEGRATION_STEPS) {
        rho = 1.225 * exp(-h_pred / 8500);
        Cd = calcCd(A, rho, v_pred);
        D = 0.5 * rho * v_pred * v_pred * Cd * A;
        acc = -D / m - g;
        v_pred = v_pred + acc * dt;
        h_pred = h_pred + v_pred * dt;
        steps++;
    }
    return(h_pred);
}


float airbrake_get_predicted_apogee(void) { 
    return s_predicted_apogee; 
}
float airbrake_get_last_fraction(void) { 
    return s_last_fraction; 
}

/*
 * Cost function J(u) for a candidate control u, given the previous
 * committed fraction u_prev:
 *
 *     J(u) = w_over   * (h_pred(u) - target)^2      tracking term
 *          + w_deploy * (u - u_prev)^2              rate/smoothing term
 *
 * Squaring the tracking term (rather than the old signed target-predicted
 * error) makes "closer to target" the thing being minimized regardless of
 * over/under direction, and the rate term discourages jumpy deploys.
 */
static float apogee_error(float target, float altitude, float velocity, float A, float u, float u_prev){
    float track_error = predict_apogee_numberical_integration(altitude, velocity, A) - target;
    float rate_error = u - u_prev;
    return (AIRBRAKE_MPC_W_OVER * track_error * track_error)
         + (AIRBRAKE_MPC_W_DEPLOY * rate_error * rate_error);
}


/* J(u) at a single candidate u, wrapping apogee_error with the area calc. */
static float mpc_cost(float u, float altitude, float velocity, float A_rocket, float A_airbrake, float u_prev, float target){
    float area = calculate_Area(A_rocket, A_airbrake, u);
    return apogee_error(target, altitude, velocity, area, u, u_prev);
}

/*
 * Golden-section search: derivative-free minimization of a unimodal
 * function over [a, b]. Each iteration needs only 1 new cost evaluation
 * (not 2), because one of the two interior points carries over from the
 * previous iteration - that's the whole point of using the golden ratio
 * split rather than e.g. bisecting at the midpoint.
 */
static float golden_section_search(float a, float b, float altitude, float velocity, float A_rocket, float A_airbrake, float u_prev, float target){
    const float invphi = 0.6180339887f;   /* 1/phi */

    float c = b - invphi * (b - a);
    float d = a + invphi * (b - a);
    float f_c = mpc_cost(c, altitude, velocity, A_rocket, A_airbrake, u_prev, target);
    float f_d = mpc_cost(d, altitude, velocity, A_rocket, A_airbrake, u_prev, target);

    for (int i = 0; i < AIRBRAKE_MPC_GSS_ITERS; i++) {
        if (f_c < f_d) {
            b = d;
            d = c;
            f_d = f_c;
            c = b - invphi * (b - a);
            f_c = mpc_cost(c, altitude, velocity, A_rocket, A_airbrake, u_prev, target);
        } else {
            a = c;
            c = d;
            f_c = f_d;
            d = a + invphi * (b - a);
            f_d = mpc_cost(d, altitude, velocity, A_rocket, A_airbrake, u_prev, target);
        }
    }

    return (a + b) * 0.5f;
}

/*
 * Optimize u over the physically reachable interval this control cycle:
 * bounded both by the actuator's slew rate (current_u +/- max_step) and by
 * the [0, 1] deploy-fraction range.
 */
static float MPC(float current_u, float altitude, float velocity, float A_rocket, float A_airbrake, float max_step, float target){
    float a = clampf(current_u - max_step, 0.0f, 1.0f);
    float b = clampf(current_u + max_step, 0.0f, 1.0f);
    return golden_section_search(a, b, altitude, velocity, A_rocket, A_airbrake, current_u, target);
}
//------ end Nathan's Additions ------------------------------------------//

/* ---- public API ----------------------------------------------------------- */

void airbrake_init(void) {
    s_last_fraction   = 0.0f;   /* assume brakes start stowed */
    s_predicted_apogee = 0.0f;
}

float airbrake_update(const FlightSensorData *data, float dt) {

    float altitude_m = data->kalman_altitude;
    float velocity_ms = data->kalman_velocity;
    /*
     * STEP 0 - GATING / SAFETY INTERLOCKS
     * -----------------------------------
     * The controller must do nothing unless we are genuinely coasting upward
     * fast enough to matter. Two guards:
     *
     *   (a) velocity must be UP (positive). The energy prediction is only
     *       meaningful while ascending. If velocity is negative we're past
     *       apogee (descending) - brakes must be stowed.
     *   (b) speed must exceed MIN_COAST_SPEED. Near the top the rocket is
     *       barely moving; actuating there just twitches the servo for no
     *       benefit and risks leaving brakes out into descent.
     *
     * Note: this is defence-in-depth. The CALLER should also only invoke the
     * controller during the FSM's COAST state. Gating in both places means a
     * single bug (wrong FSM state, or a caller mistake) cannot deploy brakes at
     * the wrong time. Layered safety is standard practice for actuators that
     * can affect a vehicle's trajectory.
     */

    if (!airbrakes_allowed(data)) {
        servo_set_us(SERVO_AIRBRAKE, SERVO_US_MIN);   // stow
        s_last_fraction = 0.0f;
        return s_last_fraction;
    }

    /*
     * STEP 1 - PREDICT
     * ----------------
     * Where are we heading right now?
     */
    s_predicted_apogee = predict_apogee_energy(altitude_m, velocity_ms);
    printf("Predicted Apogee: %.2f \n\r", s_predicted_apogee);

    /*
     * STEP 2 - ERROR
     * --------------
     * error = predicted - target.
     *   error > 0 : predicted to OVERSHOOT -> we need MORE drag -> deploy.
     *   error <= 0 : predicted to undershoot or hit target -> NO brakes
     *               (brakes can only ADD drag; they cannot add energy, so
     *                there is nothing to do if we're already low).
     */
    float overshoot_m = s_predicted_apogee - AIRBRAKE_TARGET_APOGEE_M;

    /*
     * STEP 3 - PROPORTIONAL CONTROL LAW
     * ---------------------------------
     * The simplest feedback law: command is proportional to error.
     *
     *     raw_command = Kp * overshoot
     *
     * This is the "P" in PID. It says: the more we're predicted to overshoot,
     * the harder we brake. If we're only slightly high, deploy a little; if
     * we're way high, deploy a lot. Kp sets the aggressiveness (see config).
     *
     * Why start with P only (no I, no D)?
     *   - I (integral) accumulates past error to kill steady-state offset, but
     *     it suffers "windup" when the actuator saturates (brakes maxed out) -
     *     a real hazard here. Adding I safely needs anti-windup logic. Skip
     *     until needed.
     *   - D (derivative) reacts to the RATE of error change for damping, but it
     *     amplifies sensor noise. Your altitude/velocity come from a Kalman
     *     filter that already smooths things; add D later if you see oscillation.
     *   P alone is robust, predictable, and easy to tune. It is the correct
     *   first controller. Earn complexity only when the simple thing proves
     *   insufficient.
     */
    float raw_command = AIRBRAKE_KP * overshoot_m;

    /*
     * STEP 4 - SATURATE
     * -----------------
     * Clamp into the physically achievable range. If overshoot is huge,
     * raw_command might be 3.0 - but the brakes max out at 1.0. The clamp is
     * not optional; it reflects reality.
     */
    float commanded = clampf(raw_command, AIRBRAKE_DEPLOY_MIN, AIRBRAKE_DEPLOY_MAX);

    /*
     * STEP 5 - SLEW LIMIT (rate limit)
     * --------------------------------
     * Don't allow the command to jump further than MAX_SLEW per update. This
     * smooths motion, respects how fast the servo can actually move, and avoids
     * jerking the airframe with instantaneous full-throw commands. We move the
     * previous command toward the new target by at most one slew step.
     *
     * (dt is available if you want slew expressed per-second instead of
     * per-update; here we keep it per-update for simplicity. To make it
     * time-based: max_step = SLEW_RATE_PER_SEC * dt_s.)
     */
    float max_step = AIRBRAKE_SLEW_RATE_PER_SEC * dt;   // <-- dt used here
    
    float step = clampf(commanded - s_last_fraction, -max_step, max_step);
    s_last_fraction = clampf(s_last_fraction + step,
                             AIRBRAKE_DEPLOY_MIN, AIRBRAKE_DEPLOY_MAX);

    servo_set_fraction(SERVO_AIRBRAKE, s_last_fraction);

    return s_last_fraction;
}

void airbrake_mpc_init(void){
    s_last_fraction   = 0.0f;   /* assume brakes start stowed */
    s_predicted_apogee = 0.0f;

    //------  Nathan's Additions ------------------------------------------//
    A_rocket = 0.019;           // UPDATE VALUE PLS
    g = 9.81;
    A_airbrake_max = 0.00617;   // UPDATE VALUE PLS
    m = 50.0;                   // UPDATE VALUE PLS
    s_target_apogee = AIRBRAKE_TARGET_APOGEE_M;
    s_undershoot_streak = 0;
    //------ end Nathan's Additions ------------------------------------------//
}

float airbrake_update_mpc(const FlightSensorData *data, float dt) {

    float altitude_m = data->kalman_altitude;
    float velocity_ms = data->kalman_velocity;
    /*
     * STEP 0 - GATING / SAFETY INTERLOCKS
     * -----------------------------------
     * The controller must do nothing unless we are genuinely coasting upward
     * fast enough to matter. Two guards:
     *
     *   (a) velocity must be UP (positive). The energy prediction is only
     *       meaningful while ascending. If velocity is negative we're past
     *       apogee (descending) - brakes must be stowed.
     *   (b) speed must exceed MIN_COAST_SPEED. Near the top the rocket is
     *       barely moving; actuating there just twitches the servo for no
     *       benefit and risks leaving brakes out into descent.
     *
     * Note: this is defence-in-depth. The CALLER should also only invoke the
     * controller during the FSM's COAST state. Gating in both places means a
     * single bug (wrong FSM state, or a caller mistake) cannot deploy brakes at
     * the wrong time. Layered safety is standard practice for actuators that
     * can affect a vehicle's trajectory.
     */

    if (!airbrakes_allowed(data)) {
        servo_set_us(SERVO_AIRBRAKE, SERVO_US_MIN);   // stow
        s_last_fraction = 0.0f;
        return s_last_fraction;
    }

    /*
     * STEP 1 - PREDICT
     * ----------------
     * Where are we heading right now?
     */
    s_predicted_apogee = predict_apogee_numberical_integration(altitude_m, velocity_ms, calculate_Area(A_rocket, A_airbrake_max, s_last_fraction));
    printf("Predicted Apogee: %.2f \n\r", s_predicted_apogee);

    /*
     * STEP 2 - UNDERSHOOT / OVERSHOOT BRANCH
     * ---------------------------------------
     * Airbrakes can only add drag, never energy, so once undershooting the
     * only recovery lever is retracting as fast as the actuator allows -
     * there is nothing to optimize, the answer is the edge of the feasible
     * step. Only run the golden-section optimizer (MPC()) when overshooting.
     *
     * If we undershoot AIRBRAKE_MPC_RETARGET_STREAK cycles in a row, even
     * fully retracted, the configured target is unreachable - retarget to
     * AIRBRAKE_MPC_RETARGET_FRACTION of the best apogee we can currently
     * predict, so the controller has something achievable to aim for
     * instead of chasing an impossible target for the rest of the flight.
     */
    float max_step = AIRBRAKE_SLEW_RATE_PER_SEC * dt;
    float output_u;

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

    /*
     * STEP 3 - SATURATE
     * -----------------
     * MPC()'s search bracket is already built from [0,1] and current_u +/-
     * max_step, so output_u should already be in range - but every
     * controller output gets clamped anyway, same defense-in-depth argument
     * as the STEP 0 gating: a bug in the optimizer's bracket math shouldn't
     * be able to command an out-of-range fraction.
     */
    float commanded = clampf(output_u, AIRBRAKE_DEPLOY_MIN, AIRBRAKE_DEPLOY_MAX);

    /*
     * STEP 4 - SLEW LIMIT (rate limit)
     * --------------------------------
     * Same reasoning as airbrake_update: move s_last_fraction toward the
     * commanded value by at most max_step per update.
     */
    float step = clampf(commanded - s_last_fraction, -max_step, max_step);
    s_last_fraction = clampf(s_last_fraction + step,
                             AIRBRAKE_DEPLOY_MIN, AIRBRAKE_DEPLOY_MAX);

    servo_set_fraction(SERVO_AIRBRAKE, s_last_fraction);

    return s_last_fraction;
}

