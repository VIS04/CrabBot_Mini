/*
 * CrabBot Mini - Standalone 8-DOF Quadruped Robot Extension for BBC micro:bit
 *
 * Hardware Layout (Servo Headers S1..S8 on PCA9685 @ 0x40):
 * - FRONT RIGHT (FR): Base = S1, Lift = S2
 * - REAR RIGHT  (RR): Base = S3, Lift = S4
 * - FRONT LEFT  (FL): Base = S5, Lift = S6
 * - REAR LEFT   (RL): Base = S7, Lift = S8
 */

enum CrabBotMode {
    //% block="stand"
    Stand = 0,
    //% block="run"
    Run = 1,
    //% block="self balance"
    SelfBalance = 2,
    //% block="stop"
    Stop = 3
}

enum CrabBotWalk {
    //% block="forward"
    Forward = 1,
    //% block="backward"
    Backward = -1
}

enum CrabBotTurn {
    //% block="left"
    Left = 1,
    //% block="right"
    Right = -1
}

//% color="#00A4A6" weight=28 icon="\uf188"
namespace CrabBotMini {
    // --- 0. Built-in PCA9685 I2C Servo Driver (0x40) ---
    const PCA9685_ADD = 0x40;
    const MODE1 = 0x00;
    const LED0_ON_L = 0x06;
    const PRESCALE = 0xFE;

    const S1 = 0;
    const S2 = 1;
    const S3 = 2;
    const S4 = 3;
    const S5 = 4;
    const S6 = 5;
    const S7 = 6;
    const S8 = 7;

    let pcaInitialized = false;

    function i2cWrite(addr: number, reg: number, value: number): void {
        const buf = pins.createBuffer(2);
        buf[0] = reg;
        buf[1] = value;
        pins.i2cWriteBuffer(addr, buf);
    }

    function i2cRead(addr: number, reg: number): number {
        pins.i2cWriteNumber(addr, reg, NumberFormat.UInt8BE);
        return pins.i2cReadNumber(addr, NumberFormat.UInt8BE);
    }

    function setFreq(freq: number): void {
        let prescaleval = 25000000;
        prescaleval /= 4096;
        prescaleval /= freq;
        prescaleval -= 1;
        const prescale = prescaleval;
        const oldmode = i2cRead(PCA9685_ADD, MODE1);
        const newmode = (oldmode & 0x7F) | 0x10;
        i2cWrite(PCA9685_ADD, MODE1, newmode);
        i2cWrite(PCA9685_ADD, PRESCALE, prescale);
        i2cWrite(PCA9685_ADD, MODE1, oldmode);
        control.waitMicros(5000);
        i2cWrite(PCA9685_ADD, MODE1, oldmode | 0xa1);
    }

    function initPCA9685(): void {
        i2cWrite(PCA9685_ADD, MODE1, 0x00);
        setFreq(50);
        pcaInitialized = true;
    }

    function setPwm(channel: number, on: number, off: number): void {
        if (channel < 0 || channel > 15) return;
        if (!pcaInitialized) {
            initPCA9685();
        }
        const buf = pins.createBuffer(5);
        buf[0] = LED0_ON_L + 4 * channel;
        buf[1] = on & 0xff;
        buf[2] = (on >> 8) & 0xff;
        buf[3] = off & 0xff;
        buf[4] = (off >> 8) & 0xff;
        pins.i2cWriteBuffer(PCA9685_ADD, buf);
    }

    function writeServo180(channel: number, value: number): void {
        const us = value * 1800 / 180 + 600;
        const pwm = us * 4096 / 20000;
        setPwm(channel, 0, pwm);
    }

    // --- 1. Leg Identifiers ---
    const LEG_FL = 0;
    const LEG_FR = 1;
    const LEG_RL = 2;
    const LEG_RR = 3;

    // --- 2. Calibration & Neutral X-Stance (0..180 deg scale) ---
    const BASE_FR_NEUTRAL = 75;
    const BASE_RR_NEUTRAL = 90;
    const BASE_FL_NEUTRAL = 90;
    const BASE_RL_NEUTRAL = 75;

    const DIR_FR = 1;
    const DIR_RR = 1;
    const DIR_FL = -1;
    const DIR_RL = -1;

    const LIFT_FR_REST = 45;
    const LIFT_RR_REST = 45;
    const LIFT_FL_REST = 170;
    const LIFT_RL_REST = 170;

    const LIFT_FR_DOWN = 45;
    const LIFT_RR_DOWN = 45;
    const LIFT_FL_DOWN = 170;
    const LIFT_RL_DOWN = 170;

    const LIFT_H_FR = 24;
    const LIFT_H_RR = 24;
    const LIFT_H_FL = -24;
    const LIFT_H_RL = -22;

    const SERVO_MIN: number[] = [38, 0, 50, 0, 52, 0, 33, 0];
    const SERVO_MAX: number[] = [110, 180, 132, 180, 130, 180, 115, 180];

    // --- 3. Stride & Differential Turning Parameters ---
    const SWING_AMP = 18;
    const MAX_SAFE_AMP = 26;
    const MAX_TURN_PCT = 70;
    const DEFAULT_TURN_PCT = 40;

    let ampFl = 18;
    let ampFr = 18;
    let ampRl = 18;
    let ampRr = 18;
    let gaitStepDelay = 30;
    let currentSpeed = 10;
    let currentTurnPct = DEFAULT_TURN_PCT;

    // --- 4. Happy Dance Calibration Parameters ---
    const DANCE_H_AMP = 24;
    const DANCE_V_AMP = 37;

    // --- 5. Self-Leveling Mode Parameters ---
    const LEVEL_DEADBAND_DEG = 2;
    const LEVEL_KP_100 = 27;
    const LEVEL_FILTER_ALPHA_100 = 60;
    const MAX_LEVEL_STEP = 3;
    const MAX_LEVEL_CROUCH = 45;
    const LEVEL_SETTLE_MS = 30;
    const LEVEL_PITCH_SIGN = 1;
    const LEVEL_ROLL_SIGN = 1;

    // --- 6. Precomputed Smooth Trajectory Tables (Index 0..6 and 0..12) ---
    const SWING_CUBIC_1000: number[] = [0, 74, 259, 500, 741, 926, 1000];
    const SWING_SIN_1000: number[] = [0, 250, 750, 1000, 750, 250, 0];
    const SWING_CUBIC_12: number[] = [0, 20, 74, 156, 259, 377, 500, 623, 741, 844, 926, 980, 1000];
    const SWING_SIN_12: number[] = [0, 67, 250, 500, 750, 933, 1000, 933, 750, 500, 250, 67, 0];

    // --- 7. Runtime & FSM State ---
    let isWalking = false;
    let isDancing = false;
    let isLeveling = false;
    let inGaitStance = false;

    const ACTION_NONE = 0;
    const ACTION_WALK_FWD = 1;
    const ACTION_WALK_BWD = 2;
    const ACTION_TURN_LEFT = 3;
    const ACTION_TURN_RIGHT = 4;
    const ACTION_SPIN_LEFT = 5;
    const ACTION_SPIN_RIGHT = 6;
    const ACTION_WAVE = 7;
    const ACTION_DANCE = 8;
    const ACTION_JOYSTICK = 9;

    let activeMode: CrabBotMode = CrabBotMode.Stand;
    let pendingMode: CrabBotMode = CrabBotMode.Stand;
    let hasPendingMode = false;
    let pendingAction = ACTION_NONE;
    let hasPendingAction = false;
    let modeEndTimeMs = 0;

    let actionToken = 0;
    let activeToken = 0;
    let dispatcherStarted = false;

    // Self-Leveling runtime state
    let levelCalibrated = false;
    let levelPitchZero = 0;
    let levelRollZero = 0;
    let levelPitchFilt10 = 0;
    let levelRollFilt10 = 0;
    let levelPitchCmd = 0;
    let levelRollCmd = 0;
    let crouchFr = 0;
    let crouchRr = 0;
    let crouchFl = 0;
    let crouchRl = 0;

    // Last-Angle Cache (indices 0..7 for S1..S8)
    const lastServo: number[] = [
        BASE_FR_NEUTRAL, LIFT_FR_REST,
        BASE_RR_NEUTRAL, LIFT_RR_REST,
        BASE_FL_NEUTRAL, LIFT_FL_REST,
        BASE_RL_NEUTRAL, LIFT_RL_REST
    ];
    let servoInitialized = false;

    // --------------------------------------------------------------
    // Low-Level Validation, Anti-Jitter Servo & Trajectory Helpers
    // --------------------------------------------------------------

    function absVal(val: number): number {
        return val < 0 ? -val : val;
    }

    function clampVal(val: number, lo: number, hi: number): number {
        if (val < lo) return lo;
        if (val > hi) return hi;
        return val;
    }

    function clampServoAngle(idx: number, angle: number): number {
        return clampVal(angle, SERVO_MIN[idx], SERVO_MAX[idx]);
    }

    function isCancelled(): boolean {
        return actionToken != activeToken;
    }

    function driveServo(idx: number, port: number, angle: number, pauseMs: number): void {
        if (servoInitialized && isCancelled()) return;
        const clamped = clampServoAngle(idx, angle);
        const diff = absVal(clamped - lastServo[idx]);
        if (!servoInitialized || diff >= 1) {
            lastServo[idx] = clamped;
            writeServo180(port, clamped);
        }
        if (pauseMs > 0 && !(servoInitialized && isCancelled())) {
            basic.pause(pauseMs);
        }
    }

    function setServoExact(idx: number, port: number, angle: number, pauseMs: number): void {
        if (servoInitialized && isCancelled()) return;
        const clamped = clampServoAngle(idx, angle);
        if (!servoInitialized || lastServo[idx] != clamped) {
            lastServo[idx] = clamped;
            writeServo180(port, clamped);
        }
        if (pauseMs > 0 && !(servoInitialized && isCancelled())) {
            basic.pause(pauseMs);
        }
    }

    function calcSwingOffset(sIdx: number, amp: number): number {
        const c = SWING_CUBIC_1000[sIdx];
        return -amp + Math.idiv(2 * amp * c, 1000);
    }

    function calcStanceOffset(stanceStage: number, sIdx: number, amp: number): number {
        const step18 = stanceStage * 6 + sIdx;
        return amp - Math.idiv(2 * amp * step18, 18);
    }

    function calcSwingLift(z0: number, liftH: number, sIdx: number): number {
        return z0 + Math.idiv(liftH * SWING_SIN_1000[sIdx], 1000);
    }

    function interpCubic(startVal: number, endVal: number, sIdx: number): number {
        const c = SWING_CUBIC_1000[sIdx];
        return startVal + Math.idiv((endVal - startVal) * c, 1000);
    }

    function interpLinear(startVal: number, endVal: number, sIdx: number): number {
        return startVal + Math.idiv((endVal - startVal) * sIdx, 6);
    }

    function calcSwingLift12(z0: number, liftH: number, sIdx: number): number {
        return z0 + Math.idiv(liftH * SWING_SIN_12[sIdx], 1000);
    }

    function interpCubic12(startVal: number, endVal: number, sIdx: number): number {
        const c = SWING_CUBIC_12[sIdx];
        return startVal + Math.idiv((endVal - startVal) * c, 1000);
    }

    function interpLinear12(startVal: number, endVal: number, sIdx: number): number {
        return startVal + Math.idiv((endVal - startVal) * sIdx, 12);
    }

    function pauseInterruptible(totalMs: number): boolean {
        let rem = totalMs;
        while (rem > 0) {
            if (isCancelled()) return true;
            const step = rem < 20 ? rem : 20;
            basic.pause(step);
            rem -= step;
        }
        return isCancelled();
    }

    // --------------------------------------------------------------
    // Interruption-Safe Pose Recovery
    // --------------------------------------------------------------

    function recoverSingleLeg(
        hIdx: number,
        hPort: number,
        vIdx: number,
        vPort: number,
        baseNeutral: number,
        vDown: number,
        liftDir: number,
        recoveryToken: number
    ): boolean {
        const hStart = lastServo[hIdx];
        if (absVal(hStart - baseNeutral) < 4) {
            setServoExact(hIdx, hPort, baseNeutral, 2);
            return true;
        }
        for (let s = 1; s <= 6; s++) {
            if (actionToken != recoveryToken || isCancelled()) return false;
            const vAng = calcSwingLift(vDown, liftDir * 35, s);
            const hAng = interpCubic(hStart, baseNeutral, s);
            driveServo(vIdx, vPort, vAng, 4);
            driveServo(hIdx, hPort, hAng, 6);
        }
        setServoExact(vIdx, vPort, vDown, 2);
        setServoExact(hIdx, hPort, baseNeutral, 2);
        return actionToken == recoveryToken && !isCancelled();
    }

    function recoverToStance(): boolean {
        inGaitStance = false;
        const recoveryToken = activeToken;
        if (actionToken != recoveryToken) return false;

        if (
            absVal(lastServo[0] - BASE_FR_NEUTRAL) < 2 &&
            absVal(lastServo[1] - LIFT_FR_DOWN) < 2 &&
            absVal(lastServo[2] - BASE_RR_NEUTRAL) < 2 &&
            absVal(lastServo[3] - LIFT_RR_DOWN) < 2 &&
            absVal(lastServo[4] - BASE_FL_NEUTRAL) < 2 &&
            absVal(lastServo[5] - LIFT_FL_DOWN) < 2 &&
            absVal(lastServo[6] - BASE_RL_NEUTRAL) < 2 &&
            absVal(lastServo[7] - LIFT_RL_DOWN) < 2
        ) {
            return actionToken == recoveryToken;
        }

        if (
            absVal(lastServo[1] - LIFT_FR_DOWN) >= 2 ||
            absVal(lastServo[3] - LIFT_RR_DOWN) >= 2 ||
            absVal(lastServo[5] - LIFT_FL_DOWN) >= 2 ||
            absVal(lastServo[7] - LIFT_RL_DOWN) >= 2
        ) {
            const s0Start = lastServo[0];
            const s1Start = lastServo[1];
            const s3Start = lastServo[3];
            const s4Start = lastServo[4];
            const s5Start = lastServo[5];
            const s7Start = lastServo[7];
            const frInAir = absVal(s1Start - LIFT_FR_DOWN) > 12;
            const flInAir = absVal(s5Start - LIFT_FL_DOWN) > 12;
            for (let s = 1; s <= 6; s++) {
                if (actionToken != recoveryToken || isCancelled()) return false;
                if (frInAir) {
                    driveServo(0, S1, interpCubic(s0Start, BASE_FR_NEUTRAL, s), 3);
                }
                if (flInAir) {
                    driveServo(4, S5, interpCubic(s4Start, BASE_FL_NEUTRAL, s), 3);
                }
                driveServo(1, S2, interpCubic(s1Start, LIFT_FR_DOWN, s), 4);
                driveServo(5, S6, interpCubic(s5Start, LIFT_FL_DOWN, s), 4);
                driveServo(7, S8, interpCubic(s7Start, LIFT_RL_DOWN, s), 4);
                driveServo(3, S4, interpCubic(s3Start, LIFT_RR_DOWN, s), 4);
            }
        }

        if (actionToken != recoveryToken || isCancelled()) return false;

        setServoExact(1, S2, LIFT_FR_DOWN, 2);
        setServoExact(3, S4, LIFT_RR_DOWN, 2);
        setServoExact(5, S6, LIFT_FL_DOWN, 2);
        setServoExact(7, S8, LIFT_RL_DOWN, 2);

        if (!recoverSingleLeg(4, S5, 5, S6, BASE_FL_NEUTRAL, LIFT_FL_DOWN, -1, recoveryToken)) return false;
        if (!recoverSingleLeg(2, S3, 3, S4, BASE_RR_NEUTRAL, LIFT_RR_DOWN, 1, recoveryToken)) return false;
        if (!recoverSingleLeg(0, S1, 1, S2, BASE_FR_NEUTRAL, LIFT_FR_DOWN, 1, recoveryToken)) return false;
        if (!recoverSingleLeg(6, S7, 7, S8, BASE_RL_NEUTRAL, LIFT_RL_DOWN, -1, recoveryToken)) return false;

        return actionToken == recoveryToken && !isCancelled();
    }

    // --------------------------------------------------------------
    // Gait & Stance Implementation
    // --------------------------------------------------------------

    function setLegAmplitude(leg: number, amplitude: number): void {
        const clamped = clampVal(amplitude, -MAX_SAFE_AMP, MAX_SAFE_AMP);
        if (leg == LEG_FL) ampFl = clamped;
        else if (leg == LEG_FR) ampFr = clamped;
        else if (leg == LEG_RL) ampRl = clamped;
        else if (leg == LEG_RR) ampRr = clamped;
    }

    function applySpeed(speed: number): void {
        const s = clampVal(speed, 1, 10);
        currentSpeed = s;
        gaitStepDelay = Math.max(30, 40 - s);
    }

    function runCrawlGaitCycle(): void {
        const halfDelay = Math.max(15, Math.idiv(gaitStepDelay, 2));
        const staggerMs = Math.idiv(halfDelay, 5);
        const remMs = halfDelay - staggerMs * 4;

        if (!isWalking || isCancelled()) {
            inGaitStance = false;
            return;
        }

        if (
            lastServo[1] != LIFT_FR_DOWN ||
            lastServo[3] != LIFT_RR_DOWN ||
            lastServo[5] != LIFT_FL_DOWN ||
            lastServo[7] != LIFT_RL_DOWN
        ) {
            const s1V = lastServo[1];
            const s3V = lastServo[3];
            const s5V = lastServo[5];
            const s7V = lastServo[7];
            for (let s = 1; s <= 6; s++) {
                if (!isWalking || isCancelled()) {
                    inGaitStance = false;
                    return;
                }
                driveServo(1, S2, interpCubic(s1V, LIFT_FR_DOWN, s), staggerMs);
                driveServo(3, S4, interpCubic(s3V, LIFT_RR_DOWN, s), staggerMs);
                driveServo(5, S6, interpCubic(s5V, LIFT_FL_DOWN, s), staggerMs);
                driveServo(7, S8, interpCubic(s7V, LIFT_RL_DOWN, s), staggerMs);
            }
            setServoExact(1, S2, LIFT_FR_DOWN, 3);
            setServoExact(3, S4, LIFT_RR_DOWN, 3);
            setServoExact(5, S6, LIFT_FL_DOWN, 3);
            setServoExact(7, S8, LIFT_RL_DOWN, 3);
        }

        const p1RlStart = BASE_RL_NEUTRAL + DIR_RL * ampRl;
        if (!inGaitStance && absVal(lastServo[6] - p1RlStart) >= 4) {
            const rlS0 = lastServo[6];
            for (let s = 1; s <= 6; s++) {
                if (!isWalking || isCancelled()) {
                    inGaitStance = false;
                    return;
                }
                driveServo(7, S8, calcSwingLift(LIFT_RL_DOWN, Math.idiv(LIFT_H_RL, 2), s), staggerMs);
                driveServo(6, S7, interpCubic(rlS0, p1RlStart, s), staggerMs * 2);
            }
            setServoExact(7, S8, LIFT_RL_DOWN, 3);
        }
        inGaitStance = true;

        // PHASE 1: FL Moves
        let sFl = lastServo[4];
        let sRl = lastServo[6];
        let sFr = lastServo[0];
        let sRr = lastServo[2];
        let eFl = BASE_FL_NEUTRAL + DIR_FL * ampFl;
        let eRl = BASE_RL_NEUTRAL + DIR_RL * calcStanceOffset(0, 6, ampRl);
        let eFr = BASE_FR_NEUTRAL + DIR_FR * calcStanceOffset(1, 6, ampFr);
        let eRr = BASE_RR_NEUTRAL + DIR_RR * calcStanceOffset(2, 6, ampRr);

        for (let s = 1; s <= 12; s++) {
            if (!isWalking || isCancelled()) { inGaitStance = false; return; }
            driveServo(5, S6, calcSwingLift12(LIFT_FL_DOWN, LIFT_H_FL, s), staggerMs);
            driveServo(4, S5, interpCubic12(sFl, eFl, s), staggerMs);
            driveServo(6, S7, interpLinear12(sRl, eRl, s), staggerMs);
            driveServo(0, S1, interpLinear12(sFr, eFr, s), staggerMs);
            driveServo(2, S3, interpLinear12(sRr, eRr, s), remMs);
        }
        setServoExact(5, S6, LIFT_FL_DOWN, 3);

        // PHASE 2: RR Moves
        sRr = lastServo[2];
        sFl = lastServo[4];
        sRl = lastServo[6];
        sFr = lastServo[0];
        eRr = BASE_RR_NEUTRAL + DIR_RR * ampRr;
        eFl = BASE_FL_NEUTRAL + DIR_FL * calcStanceOffset(0, 6, ampFl);
        eRl = BASE_RL_NEUTRAL + DIR_RL * calcStanceOffset(1, 6, ampRl);
        eFr = BASE_FR_NEUTRAL + DIR_FR * calcStanceOffset(2, 6, ampFr);

        for (let s = 1; s <= 12; s++) {
            if (!isWalking || isCancelled()) { inGaitStance = false; return; }
            driveServo(3, S4, calcSwingLift12(LIFT_RR_DOWN, LIFT_H_RR, s), staggerMs);
            driveServo(2, S3, interpCubic12(sRr, eRr, s), staggerMs);
            driveServo(4, S5, interpLinear12(sFl, eFl, s), staggerMs);
            driveServo(6, S7, interpLinear12(sRl, eRl, s), staggerMs);
            driveServo(0, S1, interpLinear12(sFr, eFr, s), remMs);
        }
        setServoExact(3, S4, LIFT_RR_DOWN, 3);

        // PHASE 3: FR Moves
        sFr = lastServo[0];
        sRr = lastServo[2];
        sFl = lastServo[4];
        sRl = lastServo[6];
        eFr = BASE_FR_NEUTRAL + DIR_FR * ampFr;
        eRr = BASE_RR_NEUTRAL + DIR_RR * calcStanceOffset(0, 6, ampRr);
        eFl = BASE_FL_NEUTRAL + DIR_FL * calcStanceOffset(1, 6, ampFl);
        eRl = BASE_RL_NEUTRAL + DIR_RL * calcStanceOffset(2, 6, ampRl);

        for (let s = 1; s <= 12; s++) {
            if (!isWalking || isCancelled()) { inGaitStance = false; return; }
            driveServo(1, S2, calcSwingLift12(LIFT_FR_DOWN, LIFT_H_FR, s), staggerMs);
            driveServo(0, S1, interpCubic12(sFr, eFr, s), staggerMs);
            driveServo(2, S3, interpLinear12(sRr, eRr, s), staggerMs);
            driveServo(4, S5, interpLinear12(sFl, eFl, s), staggerMs);
            driveServo(6, S7, interpLinear12(sRl, eRl, s), remMs);
        }
        setServoExact(1, S2, LIFT_FR_DOWN, 3);

        // PHASE 4: RL Moves
        sRl = lastServo[6];
        sFr = lastServo[0];
        sRr = lastServo[2];
        sFl = lastServo[4];
        eRl = BASE_RL_NEUTRAL + DIR_RL * ampRl;
        eFr = BASE_FR_NEUTRAL + DIR_FR * calcStanceOffset(0, 6, ampFr);
        eRr = BASE_RR_NEUTRAL + DIR_RR * calcStanceOffset(1, 6, ampRr);
        eFl = BASE_FL_NEUTRAL + DIR_FL * calcStanceOffset(2, 6, ampFl);

        for (let s = 1; s <= 12; s++) {
            if (!isWalking || isCancelled()) { inGaitStance = false; return; }
            driveServo(7, S8, calcSwingLift12(LIFT_RL_DOWN, LIFT_H_RL, s), staggerMs);
            driveServo(6, S7, interpCubic12(sRl, eRl, s), staggerMs);
            driveServo(0, S1, interpLinear12(sFr, eFr, s), staggerMs);
            driveServo(2, S3, interpLinear12(sRr, eRr, s), staggerMs);
            driveServo(4, S5, interpLinear12(sFl, eFl, s), remMs);
        }
        setServoExact(7, S8, LIFT_RL_DOWN, 3);
    }

    function enterStand(): boolean {
        inGaitStance = false;
        const standToken = activeToken;
        if (servoInitialized) {
            if (actionToken != standToken || isCancelled()) return false;
            if (!recoverToStance()) return false;
        }

        setServoExact(1, S2, LIFT_FR_REST, 20);
        setServoExact(3, S4, LIFT_RR_REST, 20);
        setServoExact(5, S6, LIFT_FL_REST, 20);
        setServoExact(7, S8, LIFT_RL_REST, 40);
        if (servoInitialized && (actionToken != standToken || isCancelled())) return false;

        setServoExact(0, S1, BASE_FR_NEUTRAL, 20);
        setServoExact(2, S3, BASE_RR_NEUTRAL, 20);
        setServoExact(4, S5, BASE_FL_NEUTRAL, 20);
        setServoExact(6, S7, BASE_RL_NEUTRAL, 40);
        if (servoInitialized && (actionToken != standToken || isCancelled())) return false;

        // 1 deg torque-relief nudge
        writeServo180(S2, clampServoAngle(1, LIFT_FR_REST + 1));
        basic.pause(10);
        if (servoInitialized && (actionToken != standToken || isCancelled())) return false;
        writeServo180(S4, clampServoAngle(3, LIFT_RR_REST + 1));
        basic.pause(10);
        if (servoInitialized && (actionToken != standToken || isCancelled())) return false;
        writeServo180(S6, clampServoAngle(5, LIFT_FL_REST - 1));
        basic.pause(10);
        if (servoInitialized && (actionToken != standToken || isCancelled())) return false;
        writeServo180(S8, clampServoAngle(7, LIFT_RL_REST - 1));
        basic.pause(25);
        if (servoInitialized && (actionToken != standToken || isCancelled())) return false;

        setServoExact(1, S2, LIFT_FR_REST, 8);
        setServoExact(3, S4, LIFT_RR_REST, 8);
        setServoExact(5, S6, LIFT_FL_REST, 8);
        setServoExact(7, S8, LIFT_RL_REST, 8);
        if (servoInitialized && (actionToken != standToken || isCancelled())) return false;

        lastServo[0] = BASE_FR_NEUTRAL;
        lastServo[1] = LIFT_FR_REST;
        lastServo[2] = BASE_RR_NEUTRAL;
        lastServo[3] = LIFT_RR_REST;
        lastServo[4] = BASE_FL_NEUTRAL;
        lastServo[5] = LIFT_FL_REST;
        lastServo[6] = BASE_RL_NEUTRAL;
        lastServo[7] = LIFT_RL_REST;
        levelPitchCmd = 0;
        levelRollCmd = 0;
        crouchFr = 0;
        crouchRr = 0;
        crouchFl = 0;
        crouchRl = 0;
        servoInitialized = true;
        return true;
    }

    // --------------------------------------------------------------
    // Wave, Dance & Self-Leveling Implementations
    // --------------------------------------------------------------

    function runWave(): void {
        inGaitStance = false;
        if (isCancelled()) return;

        // 1. Step Rear Right forward (+27°) under middle-front of right side
        const s3Start = lastServo[2];
        const rrMid = BASE_RR_NEUTRAL + 27;
        const rrPlant = LIFT_RR_DOWN - 7;
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(3, S4, calcSwingLift(LIFT_RR_DOWN, 37, s), 8);
            driveServo(2, S3, interpCubic(s3Start, rrMid, s), 12);
        }
        setServoExact(3, S4, rrPlant, 15);
        setServoExact(2, S3, rrMid, 15);

        // 2a. Step Front Left forward (-35°) so FL-RR diagonal is well ahead of CoG
        const s5Start = lastServo[4];
        const flSupport = BASE_FL_NEUTRAL - 35;
        const flTilt = LIFT_FL_REST + 3;
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(5, S6, calcSwingLift(LIFT_FL_REST, -37, s), 8);
            driveServo(4, S5, interpCubic(s5Start, flSupport, s), 12);
        }
        setServoExact(5, S6, flTilt, 15);
        setServoExact(4, S5, flSupport, 15);

        // 2b. Gently crouch Rear Left (-15°) to help tilt weight back-left
        const s8Start = lastServo[7];
        const rlTilt = LIFT_RL_REST - 15;
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(7, S8, interpCubic(s8Start, rlTilt, s), 12);
        }

        // 3. Lift Front Right out in front and wave 3 times (100°..170°)
        const s1Start = lastServo[0];
        const s2Start = lastServo[1];
        const frWaveHi = LIFT_FR_REST + 125;
        const frWaveLo = LIFT_FR_REST + 55;
        const frWaveOut = BASE_FR_NEUTRAL + 20;
        const frWaveIn = BASE_FR_NEUTRAL + 7;
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(1, S2, interpCubic(s2Start, frWaveHi - 7, s), 10);
            driveServo(0, S1, interpCubic(s1Start, frWaveOut, s), 14);
        }

        for (let i = 0; i < 3; i++) {
            if (isCancelled()) return;
            const s1A = lastServo[0];
            const s2A = lastServo[1];
            for (let s = 1; s <= 6; s++) {
                if (isCancelled()) return;
                driveServo(0, S1, interpCubic(s1A, frWaveIn, s), 8);
                driveServo(1, S2, interpCubic(s2A, frWaveLo, s), 14);
            }
            const s1B = lastServo[0];
            const s2B = lastServo[1];
            for (let s = 1; s <= 6; s++) {
                if (isCancelled()) return;
                driveServo(0, S1, interpCubic(s1B, frWaveOut, s), 8);
                driveServo(1, S2, interpCubic(s2B, frWaveHi, s), 14);
            }
        }

        // 4. Plant Front Right firmly
        const s1End = lastServo[0];
        const s2End = lastServo[1];
        const frPlant = LIFT_FR_DOWN - 3;
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(0, S1, interpCubic(s1End, BASE_FR_NEUTRAL, s), 10);
            driveServo(1, S2, interpCubic(s2End, frPlant, s), 18);
        }
        setServoExact(0, S1, BASE_FR_NEUTRAL, 10);
        setServoExact(1, S2, frPlant, 30);

        // 5a. Level left side
        const s6Cur = lastServo[5];
        const s8Cur = lastServo[7];
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(5, S6, interpCubic(s6Cur, LIFT_FL_REST, s), 8);
            driveServo(7, S8, interpCubic(s8Cur, LIFT_RL_REST, s), 14);
        }
        setServoExact(5, S6, LIFT_FL_REST, 10);
        setServoExact(7, S8, LIFT_RL_REST, 20);

        // 5b. Step Front Left back to neutral
        const s5Cur = lastServo[4];
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(5, S6, calcSwingLift(LIFT_FL_REST, -37, s), 8);
            driveServo(4, S5, interpCubic(s5Cur, BASE_FL_NEUTRAL, s), 12);
        }
        setServoExact(5, S6, LIFT_FL_REST, 10);
        setServoExact(4, S5, BASE_FL_NEUTRAL, 10);

        // 6. Return Rear Right
        const s3Cur = lastServo[2];
        for (let s = 1; s <= 6; s++) {
            if (isCancelled()) return;
            driveServo(3, S4, calcSwingLift(LIFT_RR_REST, 37, s), 8);
            driveServo(2, S3, interpCubic(s3Cur, BASE_RR_NEUTRAL, s), 12);
        }
        setServoExact(3, S4, LIFT_RR_REST, 10);
        setServoExact(2, S3, BASE_RR_NEUTRAL, 10);

        if (!isCancelled()) {
            enterStand();
        }
    }

    function danceSingleLeg(
        hIdx: number,
        hPort: number,
        vIdx: number,
        vPort: number,
        baseNeutral: number,
        dirH: number,
        vDown: number,
        liftH: number
    ): void {
        const staggerMs = 8;
        const stepWait = 20;
        const halfLift = Math.idiv(liftH, 2);

        for (let s = 1; s <= 6; s++) {
            if (!isDancing || isCancelled()) return;
            driveServo(vIdx, vPort, calcSwingLift(vDown, halfLift, s), staggerMs);
            driveServo(hIdx, hPort, baseNeutral + dirH * interpCubic(0, -DANCE_H_AMP, s), stepWait);
        }
        for (let s = 1; s <= 6; s++) {
            if (!isDancing || isCancelled()) return;
            driveServo(vIdx, vPort, calcSwingLift(vDown, liftH, s), staggerMs);
            driveServo(hIdx, hPort, baseNeutral + dirH * calcSwingOffset(s, DANCE_H_AMP), stepWait);
        }
        for (let s = 1; s <= 6; s++) {
            if (!isDancing || isCancelled()) return;
            driveServo(vIdx, vPort, calcSwingLift(vDown, liftH, s), staggerMs);
            driveServo(hIdx, hPort, baseNeutral + dirH * calcSwingOffset(s, -DANCE_H_AMP), stepWait);
        }
        for (let s = 1; s <= 6; s++) {
            if (!isDancing || isCancelled()) return;
            driveServo(vIdx, vPort, calcSwingLift(vDown, halfLift, s), staggerMs);
            driveServo(hIdx, hPort, baseNeutral + dirH * interpCubic(-DANCE_H_AMP, 0, s), stepWait);
        }

        setServoExact(vIdx, vPort, vDown, 10);
        setServoExact(hIdx, hPort, baseNeutral, 15);
    }

    function runDance(): void {
        inGaitStance = false;
        isDancing = true;

        if (!enterStand() || pauseInterruptible(250)) {
            isDancing = false;
            return;
        }

        if (isDancing && !isCancelled()) {
            danceSingleLeg(4, S5, 5, S6, BASE_FL_NEUTRAL, DIR_FL, LIFT_FL_DOWN, LIFT_H_FL);
        }
        if (isDancing && !isCancelled()) {
            danceSingleLeg(0, S1, 1, S2, BASE_FR_NEUTRAL, DIR_FR, LIFT_FR_DOWN, LIFT_H_FR);
        }
        if (isDancing && !isCancelled()) {
            danceSingleLeg(6, S7, 7, S8, BASE_RL_NEUTRAL, DIR_RL, LIFT_RL_DOWN, LIFT_H_RL);
        }
        if (isDancing && !isCancelled()) {
            danceSingleLeg(2, S3, 3, S4, BASE_RR_NEUTRAL, DIR_RR, LIFT_RR_DOWN, LIFT_H_RR);
        }

        if (isDancing && !isCancelled()) {
            const lDip = LIFT_FL_DOWN - DANCE_V_AMP;
            const rDip = LIFT_FR_DOWN + DANCE_V_AMP;

            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                const lV = interpCubic(LIFT_FL_DOWN, lDip, s);
                driveServo(5, S6, lV, 6);
                driveServo(7, S8, lV, 10);
            }

            for (let sway = 0; sway < 2; sway++) {
                if (!isDancing || isCancelled()) break;
                for (let s = 1; s <= 6; s++) {
                    if (!isDancing || isCancelled()) break;
                    const lV = interpCubic(lDip, LIFT_FL_DOWN, s);
                    const rV = interpCubic(LIFT_FR_DOWN, rDip, s);
                    driveServo(1, S2, rV, 5);
                    driveServo(3, S4, rV, 5);
                    driveServo(5, S6, lV, 5);
                    driveServo(7, S8, lV, 9);
                }
                if (!isDancing || isCancelled()) break;
                for (let s = 1; s <= 6; s++) {
                    if (!isDancing || isCancelled()) break;
                    const lV = interpCubic(LIFT_FL_DOWN, lDip, s);
                    const rV = interpCubic(rDip, LIFT_FR_DOWN, s);
                    driveServo(5, S6, lV, 5);
                    driveServo(7, S8, lV, 5);
                    driveServo(1, S2, rV, 5);
                    driveServo(3, S4, rV, 9);
                }
            }

            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                const lV = interpCubic(lDip, LIFT_FL_DOWN, s);
                driveServo(5, S6, lV, 6);
                driveServo(7, S8, lV, 10);
            }
        }

        if (isDancing && !isCancelled()) {
            // Celebration pose & waves
            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(3, S4, interpCubic(LIFT_RR_DOWN, LIFT_RR_DOWN + DANCE_V_AMP, s), 6);
                driveServo(7, S8, interpCubic(LIFT_RL_DOWN, LIFT_RL_DOWN - DANCE_V_AMP, s), 10);
            }

            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(1, S2, interpCubic(LIFT_FR_DOWN, LIFT_FR_DOWN + LIFT_H_FR, s), 6);
                driveServo(0, S1, BASE_FR_NEUTRAL + DIR_FR * interpCubic(0, -DANCE_H_AMP, s), 10);
            }
            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(0, S1, BASE_FR_NEUTRAL + DIR_FR * calcSwingOffset(s, DANCE_H_AMP), 12);
            }
            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(0, S1, BASE_FR_NEUTRAL + DIR_FR * interpCubic(DANCE_H_AMP, 0, s), 6);
                driveServo(1, S2, interpCubic(LIFT_FR_DOWN + LIFT_H_FR, LIFT_FR_DOWN, s), 10);
            }
            setServoExact(1, S2, LIFT_FR_DOWN, 5);
            setServoExact(0, S1, BASE_FR_NEUTRAL, 5);

            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(5, S6, interpCubic(LIFT_FL_DOWN, LIFT_FL_DOWN + LIFT_H_FL, s), 6);
                driveServo(4, S5, BASE_FL_NEUTRAL + DIR_FL * interpCubic(0, -DANCE_H_AMP, s), 10);
            }
            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(4, S5, BASE_FL_NEUTRAL + DIR_FL * calcSwingOffset(s, DANCE_H_AMP), 12);
            }
            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(4, S5, BASE_FL_NEUTRAL + DIR_FL * interpCubic(DANCE_H_AMP, 0, s), 6);
                driveServo(5, S6, interpCubic(LIFT_FL_DOWN + LIFT_H_FL, LIFT_FL_DOWN, s), 10);
            }
            setServoExact(5, S6, LIFT_FL_DOWN, 5);
            setServoExact(4, S5, BASE_FL_NEUTRAL, 5);

            for (let s = 1; s <= 6; s++) {
                if (!isDancing || isCancelled()) break;
                driveServo(3, S4, interpCubic(LIFT_RR_DOWN + DANCE_V_AMP, LIFT_RR_DOWN, s), 6);
                driveServo(7, S8, interpCubic(LIFT_RL_DOWN - DANCE_V_AMP, LIFT_RL_DOWN, s), 10);
            }
        }

        if (isDancing && !isCancelled()) {
            isDancing = false;
            enterStand();
        } else {
            isDancing = false;
        }
    }

    function calibrateLevelRefInternal(): boolean {
        let zSum = 0;
        let xSum = 0;
        for (let i = 0; i < 8; i++) {
            if (isCancelled()) return false;
            zSum += input.acceleration(Dimension.Z);
            xSum += input.acceleration(Dimension.X);
            if (pauseInterruptible(15)) return false;
        }
        levelPitchZero = Math.idiv(zSum, 8);
        levelRollZero = Math.idiv(xSum, 8);
        levelPitchFilt10 = 0;
        levelRollFilt10 = 0;
        levelPitchCmd = 0;
        levelRollCmd = 0;
        crouchFr = 0;
        crouchRr = 0;
        crouchFl = 0;
        crouchRl = 0;
        levelCalibrated = true;
        return true;
    }

    function stepSelfLevel(): boolean {
        if (!isLeveling || isCancelled()) return false;

        let dzSum = 0;
        let dxSum = 0;
        for (let i = 0; i < 3; i++) {
            dzSum += levelPitchZero - input.acceleration(Dimension.Z);
            dxSum += levelRollZero - input.acceleration(Dimension.X);
            basic.pause(4);
            if (!isLeveling || isCancelled()) return false;
        }

        const pSample10 = Math.idiv(dzSum * 191, 1024) * LEVEL_PITCH_SIGN;
        const rSample10 = Math.idiv(dxSum * 191, 1024) * LEVEL_ROLL_SIGN;

        levelPitchFilt10 = Math.idiv(LEVEL_FILTER_ALPHA_100 * pSample10 + (100 - LEVEL_FILTER_ALPHA_100) * levelPitchFilt10, 100);
        levelRollFilt10 = Math.idiv(LEVEL_FILTER_ALPHA_100 * rSample10 + (100 - LEVEL_FILTER_ALPHA_100) * levelRollFilt10, 100);

        let pitchErr = Math.idiv(levelPitchFilt10, 10);
        let rollErr = Math.idiv(levelRollFilt10, 10);

        if (absVal(pitchErr) <= LEVEL_DEADBAND_DEG) pitchErr = 0;
        if (absVal(rollErr) <= LEVEL_DEADBAND_DEG) rollErr = 0;

        if (pitchErr == 0 && rollErr == 0) {
            return !pauseInterruptible(LEVEL_SETTLE_MS);
        }

        let dp = Math.idiv(pitchErr * LEVEL_KP_100, 100);
        if (dp == 0 && pitchErr != 0) dp = pitchErr > 0 ? 1 : -1;
        dp = clampVal(dp, -3, 3);

        let dr = Math.idiv(rollErr * LEVEL_KP_100, 100);
        if (dr == 0 && rollErr != 0) dr = rollErr > 0 ? 1 : -1;
        dr = clampVal(dr, -3, 3);

        const maxPlanar = Math.idiv(MAX_LEVEL_CROUCH, 2);
        levelPitchCmd = clampVal(levelPitchCmd + dp, -maxPlanar, maxPlanar);
        levelRollCmd = clampVal(levelRollCmd + dr, -maxPlanar, maxPlanar);

        let nf = levelPitchCmd - levelRollCmd;
        let nr = -levelPitchCmd - levelRollCmd;
        let nlf = levelPitchCmd + levelRollCmd;
        let nlr = -levelPitchCmd + levelRollCmd;

        let minC = nf;
        if (nr < minC) minC = nr;
        if (nlf < minC) minC = nlf;
        if (nlr < minC) minC = nlr;

        nf = clampVal(nf - minC, 0, MAX_LEVEL_CROUCH);
        nr = clampVal(nr - minC, 0, MAX_LEVEL_CROUCH);
        nlf = clampVal(nlf - minC, 0, MAX_LEVEL_CROUCH);
        nlr = clampVal(nlr - minC, 0, MAX_LEVEL_CROUCH);

        crouchFr = clampVal(nf, crouchFr - MAX_LEVEL_STEP, crouchFr + MAX_LEVEL_STEP);
        crouchRr = clampVal(nr, crouchRr - MAX_LEVEL_STEP, crouchRr + MAX_LEVEL_STEP);
        crouchFl = clampVal(nlf, crouchFl - MAX_LEVEL_STEP, crouchFl + MAX_LEVEL_STEP);
        crouchRl = clampVal(nlr, crouchRl - MAX_LEVEL_STEP, crouchRl + MAX_LEVEL_STEP);

        const targetFr = clampServoAngle(1, LIFT_FR_REST + crouchFr);
        const targetRr = clampServoAngle(3, LIFT_RR_REST + crouchRr);
        const targetFl = clampServoAngle(5, LIFT_FL_REST - crouchFl);
        const targetRl = clampServoAngle(7, LIFT_RL_REST - crouchRl);

        setServoExact(1, S2, targetFr, 6);
        setServoExact(3, S4, targetRr, 6);
        setServoExact(5, S6, targetFl, 6);
        setServoExact(7, S8, targetRl, 6);

        return !pauseInterruptible(LEVEL_SETTLE_MS);
    }

    function runSelfLevelMode(): void {
        if (!enterStand()) {
            isLeveling = false;
            return;
        }
        if (pauseInterruptible(400)) {
            isLeveling = false;
            return;
        }
        if (!levelCalibrated) {
            if (!calibrateLevelRefInternal()) {
                isLeveling = false;
                return;
            }
        } else {
            levelPitchFilt10 = 0;
            levelRollFilt10 = 0;
            levelPitchCmd = 0;
            levelRollCmd = 0;
        }

        while (isLeveling && !isCancelled() && !modeIsTimedOut()) {
            if (!stepSelfLevel()) break;
        }
        if (modeIsTimedOut()) {
            modeEndTimeMs = 0;
        }
        isLeveling = false;
    }

    // --------------------------------------------------------------
    // Single-Fiber Mode & Action Dispatcher
    // --------------------------------------------------------------

    function configureGaitForAction(action: number): void {
        applySpeed(currentSpeed);
        if (action == ACTION_WALK_FWD) {
            setLegAmplitude(LEG_FL, SWING_AMP);
            setLegAmplitude(LEG_RL, SWING_AMP);
            setLegAmplitude(LEG_FR, SWING_AMP);
            setLegAmplitude(LEG_RR, SWING_AMP);
        } else if (action == ACTION_WALK_BWD) {
            setLegAmplitude(LEG_FL, -SWING_AMP);
            setLegAmplitude(LEG_RL, -SWING_AMP);
            setLegAmplitude(LEG_FR, -SWING_AMP);
            setLegAmplitude(LEG_RR, -SWING_AMP);
        } else if (action == ACTION_TURN_LEFT) {
            const k = clampVal(absVal(currentTurnPct), 0, MAX_TURN_PCT);
            const aLeft = Math.idiv(SWING_AMP * (100 - k), 100);
            const aRight = Math.idiv(SWING_AMP * (100 + k), 100);
            setLegAmplitude(LEG_FL, aLeft);
            setLegAmplitude(LEG_RL, aLeft);
            setLegAmplitude(LEG_FR, aRight);
            setLegAmplitude(LEG_RR, aRight);
        } else if (action == ACTION_TURN_RIGHT) {
            const k = -clampVal(absVal(currentTurnPct), 0, MAX_TURN_PCT);
            const aLeft = Math.idiv(SWING_AMP * (100 - k), 100);
            const aRight = Math.idiv(SWING_AMP * (100 + k), 100);
            setLegAmplitude(LEG_FL, aLeft);
            setLegAmplitude(LEG_RL, aLeft);
            setLegAmplitude(LEG_FR, aRight);
            setLegAmplitude(LEG_RR, aRight);
        } else if (action == ACTION_SPIN_LEFT) {
            setLegAmplitude(LEG_FL, -SWING_AMP);
            setLegAmplitude(LEG_RL, -SWING_AMP);
            setLegAmplitude(LEG_FR, SWING_AMP);
            setLegAmplitude(LEG_RR, SWING_AMP);
        } else if (action == ACTION_SPIN_RIGHT) {
            setLegAmplitude(LEG_FL, SWING_AMP);
            setLegAmplitude(LEG_RL, SWING_AMP);
            setLegAmplitude(LEG_FR, -SWING_AMP);
            setLegAmplitude(LEG_RR, -SWING_AMP);
        }
    }

    function modeIsTimedOut(): boolean {
        return modeEndTimeMs > 0 && input.runningTime() >= modeEndTimeMs;
    }

    function ensureDispatcher(): void {
        if (dispatcherStarted) return;
        dispatcherStarted = true;
        control.inBackground(() => {
            while (true) {
                if (hasPendingMode) {
                    hasPendingMode = false;
                    const mode = pendingMode;
                    activeToken = actionToken;

                    if (mode == CrabBotMode.Stand || mode == CrabBotMode.Stop || mode == CrabBotMode.Run) {
                        if (recoverToStance() && !isCancelled()) {
                            enterStand();
                        }
                    } else if (mode == CrabBotMode.SelfBalance) {
                        if (recoverToStance() && !isCancelled()) {
                            isLeveling = true;
                            runSelfLevelMode();
                        }
                        if (!isCancelled()) {
                            enterStand();
                            activeMode = CrabBotMode.Stand;
                        }
                    }
                } else if (hasPendingAction) {
                    hasPendingAction = false;
                    const action = pendingAction;
                    activeToken = actionToken;

                    if (activeMode != CrabBotMode.Run) {
                        continue;
                    }

                    if (
                        action == ACTION_WALK_FWD ||
                        action == ACTION_WALK_BWD ||
                        action == ACTION_TURN_LEFT ||
                        action == ACTION_TURN_RIGHT ||
                        action == ACTION_SPIN_LEFT ||
                        action == ACTION_SPIN_RIGHT ||
                        action == ACTION_JOYSTICK
                    ) {
                        if (recoverToStance() && !isCancelled()) {
                            isWalking = true;
                            if (action != ACTION_JOYSTICK) {
                                configureGaitForAction(action);
                            }
                            while (isWalking && !isCancelled() && !modeIsTimedOut()) {
                                runCrawlGaitCycle();
                            }
                            isWalking = false;
                            if (!isCancelled()) {
                                modeEndTimeMs = 0;
                                if (recoverToStance() && !isCancelled()) {
                                    enterStand();
                                }
                            }
                        }
                    } else if (action == ACTION_WAVE) {
                        if (recoverToStance() && !isCancelled()) {
                            runWave();
                        }
                    } else if (action == ACTION_DANCE) {
                        if (recoverToStance() && !isCancelled()) {
                            runDance();
                        }
                    }
                } else {
                    basic.pause(20);
                }
            }
        });
    }

    function queueMode(mode: CrabBotMode): void {
        ensureDispatcher();
        actionToken += 1;
        isWalking = false;
        isDancing = false;
        isLeveling = false;
        hasPendingAction = false;
        pendingAction = ACTION_NONE;
        modeEndTimeMs = 0;
        activeMode = mode;
        pendingMode = mode;
        hasPendingMode = true;
    }

    function queueRunAction(action: number, durationMs: number): void {
        if (activeMode != CrabBotMode.Run) return;
        ensureDispatcher();
        actionToken += 1;
        isWalking = false;
        isDancing = false;
        isLeveling = false;
        hasPendingMode = false;
        modeEndTimeMs = durationMs > 0 ? input.runningTime() + durationMs : 0;
        pendingAction = action;
        hasPendingAction = true;
    }

    // --------------------------------------------------------------
    // Public MakeCode Blocks
    // --------------------------------------------------------------

    /**
     * Switch CrabBot Mini operating mode (Stand, Run, Self Balance, or Stop).
     */
    //% blockId=CrabBotMini_setMode block="CrabBot set mode %mode"
    //% weight=100
    //% blockGap=10
    export function setMode(mode: CrabBotMode): void {
        queueMode(mode);
    }

    /**
     * Walk forward or backward for the specified duration in milliseconds (requires Run mode).
     */
    //% blockId=CrabBotMini_walk block="CrabBot walk %direction|for %durationMs ms"
    //% weight=95
    //% durationMs.defl=3000 durationMs.min=200 durationMs.max=60000
    //% blockGap=10
    export function walk(direction: CrabBotWalk, durationMs: number): void {
        if (durationMs <= 0) return;
        queueRunAction(direction == CrabBotWalk.Forward ? ACTION_WALK_FWD : ACTION_WALK_BWD, durationMs);
    }

    /**
     * Set walking/turning speed (1 = slow, 5 = normal, 10 = fast).
     */
    //% blockId=CrabBotMini_setSpeed block="CrabBot set speed %speed"
    //% weight=90
    //% speed.min=1 speed.max=10 speed.defl=5
    //% blockGap=10
    export function setSpeed(speed: number): void {
        applySpeed(speed);
    }

    /**
     * Turn while walking forward for the specified duration in milliseconds (requires Run mode).
     */
    //% blockId=CrabBotMini_turn block="CrabBot turn %direction|strength %strengthPct \\%|for %durationMs ms"
    //% weight=85
    //% strengthPct.min=0 strengthPct.max=70 strengthPct.defl=40
    //% durationMs.defl=3000 durationMs.min=200 durationMs.max=60000
    //% blockGap=10
    export function turn(direction: CrabBotTurn, strengthPct: number, durationMs: number): void {
        if (durationMs <= 0) return;
        currentTurnPct = clampVal(absVal(strengthPct), 0, MAX_TURN_PCT);
        queueRunAction(direction == CrabBotTurn.Left ? ACTION_TURN_LEFT : ACTION_TURN_RIGHT, durationMs);
    }

    /**
     * Spin in place left or right for the specified duration in milliseconds (requires Run mode).
     */
    //% blockId=CrabBotMini_spin block="CrabBot spin %direction|speed %speed|for %durationMs ms"
    //% weight=80
    //% speed.min=1 speed.max=10 speed.defl=5
    //% durationMs.defl=3000 durationMs.min=200 durationMs.max=60000
    //% blockGap=10
    export function spin(direction: CrabBotTurn, speed: number, durationMs: number): void {
        if (durationMs <= 0) return;
        applySpeed(speed);
        queueRunAction(direction == CrabBotTurn.Left ? ACTION_SPIN_LEFT : ACTION_SPIN_RIGHT, durationMs);
    }

    /**
     * Perform a friendly front-right leg wave (requires Run mode).
     */
    //% blockId=CrabBotMini_wave block="CrabBot wave"
    //% weight=75
    //% blockGap=10
    export function wave(): void {
        queueRunAction(ACTION_WAVE, 0);
    }

    /**
     * Perform the 4-leg happy dance routine (requires Run mode).
     */
    //% blockId=CrabBotMini_dance block="CrabBot dance"
    //% weight=70
    //% blockGap=10
    export function dance(): void {
        queueRunAction(ACTION_DANCE, 0);
    }

    /**
     * Calibrate the flat-surface accelerometer reference for Self Balance mode.
     */
    //% blockId=CrabBotMini_calibrateBalance block="CrabBot calibrate self balance"
    //% weight=65
    //% blockGap=10
    export function calibrateBalance(): void {
        levelCalibrated = false;
        calibrateLevelRefInternal();
    }

    /**
     * Returns the currently active CrabBot Mini mode.
     */
    //% blockId=CrabBotMini_currentMode block="CrabBot current mode"
    //% weight=60
    export function currentMode(): CrabBotMode {
        return activeMode;
    }

    /**
     * Set a single servo channel (0..7) within safe mechanical limits (for BLE control).
     */
    //% blockHidden=true
    export function setServoChannel(channel: number, angle: number): void {
        if (channel < 0 || channel > 7) return;
        setServoExact(channel, channel, angle, 0);
    }

    /**
     * Live 2D differential drive for BLE joystick (xPct: -100..100 left/right, yPct: -100..100 rev/fwd).
     */
    //% blockHidden=true
    export function driveJoystick(xPct: number, yPct: number): void {
        const x = clampVal(xPct, -100, 100);
        const y = clampVal(yPct, -100, 100);
        const mag = Math.max(absVal(x), absVal(y));
        applySpeed(clampVal(Math.idiv(mag + 9, 10), 1, 10));

        if (absVal(y) < 20) {
            // Pure spin left/right
            const spinDir = x >= 0 ? -1 : 1;
            setLegAmplitude(LEG_FL, -spinDir * SWING_AMP);
            setLegAmplitude(LEG_RL, -spinDir * SWING_AMP);
            setLegAmplitude(LEG_FR, spinDir * SWING_AMP);
            setLegAmplitude(LEG_RR, spinDir * SWING_AMP);
        } else {
            // Combined forward/reverse + differential steering
            const dirY = y >= 0 ? 1 : -1;
            const steerK = Math.idiv(x * MAX_TURN_PCT, 100);
            const aLeft = dirY * Math.idiv(SWING_AMP * (100 + steerK), 100);
            const aRight = dirY * Math.idiv(SWING_AMP * (100 - steerK), 100);
            setLegAmplitude(LEG_FL, aLeft);
            setLegAmplitude(LEG_RL, aLeft);
            setLegAmplitude(LEG_FR, aRight);
            setLegAmplitude(LEG_RR, aRight);
        }

        if (!isWalking) {
            if (activeMode != CrabBotMode.Run) {
                queueMode(CrabBotMode.Run);
            }
            queueRunAction(ACTION_JOYSTICK, 60000);
        }
    }
}
