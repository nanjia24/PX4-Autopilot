/**
 * Arm control mode.
 *
 * Mode 2 uses Takeoff/Land mode selections and NAV_TAKEOFF/NAV_LAND commands
 * for automatic morph sequences, including authorized mode-executor requests.
 * Dedicated morph commands remain available. Other flight modes use manual arm
 * control; grounded non-morph takeoff still requires verified open arms.
 * Ground modes without a position controller takeoff gate (including Offboard)
 * require verified open arms. Normal Takeoff-to-Hold may finish opening.
 *
 * @value 0 Disabled
 * @value 1 Disarmed ground fixture
 * @value 2 Manual arms with automatic Takeoff/Land morphing
 *
 * @min 0
 * @max 2
 * @group Morph Control
 */
PARAM_DEFINE_INT32(MORPH_MODE, 0);

/**
 * Ground fixture target angle in radians.
 *
 * @min 0
 * @max 1.05
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_BENCH, 1.05f);

/**
 * Largest calibrated takeoff angle in radians (-1 uncalibrated).
 *
 * Set to 1.05 for folded liftoff with opening after confirmed climb.
 *
 * @min -1
 * @max 1.05
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_LIFT, -1);

/**
 * Prelanding angle in radians (-1 keeps arms open).
 *
 * Zero holds the entry pose until the downward range triggers folding.
 *
 * @min -1
 * @max 1.05
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_PRE, -1);

/**
 * Fixed-rate fold trigger in metres (-1 disables the fixed trigger).
 *
 * @min -1
 * @max 2
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_HF, -1);

/**
 * Reference slew rate in radians per second.
 *
 * @min 0.01
 * @max 0.8
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_RATE, 0.35f);

/**
 * Maximum final fold reference slew rate in radians per second.
 *
 * @min 0.01
 * @max 0.8
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_FRATE, 0.25f);

/**
 * Final fold maximum normalized thrust.
 *
 * @min 0.1
 * @max 1
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_THR, 1.0f);

/**
 * Downward sensor range at planned fold completion.
 *
 * A positive value schedules the fold from measured descent speed, remaining
 * joint travel and range to this endpoint. This supersedes MORPH_HF.
 * Use the folded sensor clearance plus the desired wheel clearance.
 * A negative value retains the fixed-rate sequence.
 *
 * @unit m
 * @min -1
 * @max 1
 * @group Morph Control
 */
PARAM_DEFINE_FLOAT(MORPH_END_RNG, -1.f);

/**
 * Manual arm knob (0 disabled, 1 to 6 selects AUX1 to AUX6).
 *
 * Match the measured angle to take control after an automatic action.
 * @min 0
 * @max 6
 * @group Morph Control
 */
PARAM_DEFINE_INT32(MORPH_AUX, 0);
