#![no_std]
#![no_main]
#![forbid(unsafe_code)]

mod dm_mc02;

use core::sync::atomic::{AtomicU32, Ordering};
use dm_mc02::Can1;
use embassy_executor::Spawner;
use embassy_stm32::can::Frame;
use embassy_time::{Duration, Instant, Ticker};
use embedded_can::{Frame as _, Id};

// -----------------------------------------------------------------------------
// Hardware configuration. Verify every item against the actual teaching rig
// before setting CALIBRATION_VALID to true.
// -----------------------------------------------------------------------------
const MOTOR_COMMAND_ID: u16 = 0x1FF;
const YAW_MOTOR_ID: u8 = 1;
const PITCH_MOTOR_ID: u8 = 2;
const _: () = assert!(
    YAW_MOTOR_ID >= 1
        && YAW_MOTOR_ID <= 4
        && PITCH_MOTOR_ID >= 1
        && PITCH_MOTOR_ID <= 4
        && YAW_MOTOR_ID != PITCH_MOTOR_ID
);

// These are encoder readings (motor-shaft radians) when the corresponding axis
// is physically at its agreed reference pose. Replace with measured values.
const YAW_ZERO_MOTOR_RAD: f32 = 2.750;
const PITCH_ZERO_MOTOR_RAD: f32 = 1.097;

// Axis radians / motor-shaft radian. For a reduction gearbox this is normally
// 1 / reduction_ratio. The sign also accounts for the mechanical installation.
const YAW_MOTOR_TO_AXIS_RATIO: f32 = 0.51333;
const PITCH_MOTOR_TO_AXIS_RATIO: f32 = 0.64642;
const YAW_MOTOR_TO_AXIS_SIGN: f32 = 1.0;
const PITCH_MOTOR_TO_AXIS_SIGN: f32 = 1.0;

// Stick sign: flip to -1.0 if the physical direction is reversed.
const YAW_STICK_SIGN: f32 = 1.0;
const PITCH_STICK_SIGN: f32 = 1.0;

// Conservative starter travel bounds; measure the real mechanical stops and
// cable limits, then change these values before enabling the controller.
// Safe software travel limits with mechanical margins.
const YAW_MIN_RAD: f32 = -1.5935;
const YAW_MAX_RAD: f32 = 2.1895;

const PITCH_MIN_RAD: f32 = -0.180;
const PITCH_MAX_RAD: f32 = 0.180;

// Leave false until IDs, zero offsets, signs, ratios and travel limits above
// have all been checked against the actual rig.
const CALIBRATION_VALID: bool = false;

// Control and safety limits.
const TICK: Duration = Duration::from_millis(1);
const DT_S: f32 = 0.001;
const REMOTE_SILENT_TICKS: u16 = 100;
const FEEDBACK_TIMEOUT_TICKS: u16 = 30;
const PREPARE_TIMEOUT_TICKS: u16 = 5_000;
const PREPARE_SETTLE_TICKS: u16 = 300;
const PREPARE_ANGLE_TOLERANCE_RAD: f32 = 0.04;
const PREPARE_SPEED_TOLERANCE_RPM: f32 = 2.0;
const PREPARE_MAX_RPM: f32 = 5.0;
const POSITION_MAX_RPM: f32 = 20.0;
const PREPARE_MAX_VOLTAGE_RAW: f32 = 1000000.0;
const MAX_VOLTAGE_RAW: f32 = 10000000.0;
const MAX_TARGET_RATE_RAD_S: f32 = 0.5;
const STICK_DEADZONE: f32 = 0.05;
// Right-stick emergency stop
const RIGHT_STICK_ESTOP_THRESHOLD: i16 = 180;

// Temporary, low-speed bench mode. Keep disabled during the initial build.
// its measured lower stop is blocked by the travel guard.
// When enabled, the sticks command a bounded speed directly, bypassing the
// position loop. The voltage cap is deliberately much lower than normal mode.
const SPEED_TEST_MODE: bool = true;
const SPEED_TEST_YAW_ENABLED: bool = true;
const SPEED_TEST_PITCH_ENABLED: bool = true;
const SPEED_TEST_MAX_RPM: f32 = 10.0;
const SPEED_TEST_MAX_VOLTAGE_RAW: f32 = 100000000.0;
const SPEED_TEST_LIMIT_MARGIN_RAD: f32 = 0.02;

// PID gains intentionally start at zero. Tune each axis at the bench, first
// speed loop with position_pid.maxout = 0, then position loop.
const YAW_POSITION_KP: f32 = 0.0;
const YAW_POSITION_KI: f32 = 0.0;
const YAW_POSITION_KD: f32 = 0.0;
const YAW_SPEED_KP: f32 = 300.0;
const YAW_SPEED_KI: f32 = 0.0;
const YAW_SPEED_KD: f32 = 0.0;
const PITCH_POSITION_KP: f32 = 0.0;
const PITCH_POSITION_KI: f32 = 0.0;
const PITCH_POSITION_KD: f32 = 0.0;
const PITCH_SPEED_KP: f32 = 100.0;
const PITCH_SPEED_KI: f32 = 0.0;
const PITCH_SPEED_KD: f32 = 0.0;
const POSITION_INTEGRAL_LIMIT: f32 = 100000000.0;
const SPEED_INTEGRAL_LIMIT: f32 = 200000000.0;

// Fault detection. Detection runs in Prepare and Running only.
const STALL_DEMAND_RPM: f32 = 4.0;
const STALL_POSITION_ERROR_RAD: f32 = 0.12;
const STALL_OUTPUT_RAW: f32 = 500.0;
const STALL_SPEED_RPM: f32 = 1.5;
const STALL_DURATION_TICKS: u16 = 1_000;
const OSCILLATION_ERROR_THRESHOLD_RAD: f32 = 0.025;
const OSCILLATION_MIN_HALF_CYCLE_TICKS: u32 = 10;
const OSCILLATION_MAX_HALF_CYCLE_TICKS: u32 = 500;
const OSCILLATION_LIMIT_HZ: f32 = 8.0;
const OSCILLATION_DURATION_TICKS: u16 = 500;

/// Command frames dropped because the CAN transmit queue was full.
pub static TX_FAILED: AtomicU32 = AtomicU32::new(0);
pub static CAN_RX_FRAMES: AtomicU32 = AtomicU32::new(0);

/// Feedback and voltage command for one GM6020.
#[derive(Default)]
pub struct Motor {
    /// Unwrapped motor-shaft angle in rad. The first sample starts at its
    /// single-turn encoder angle; subsequent samples accumulate wrapped deltas.
    pub angle_rad: f32,
    pub speed_rpm: f32,
    /// Feedback current in protocol raw units. The manual does not specify an A scale.
    pub current_raw: i16,
    pub temperature_c: u8,
    /// Voltage command counts, not volts; the protocol range is +/-25000.
    pub command_voltage_raw: f32,
    previous_angle_count: u16,
    angle_initialized: bool,
}

impl Motor {
    /// Clear the voltage command in RAM. It is transmitted at the end of this tick.
    pub fn disable(&mut self) {
        self.command_voltage_raw = 0.0;
    }

    /// Decode the GM6020 8-byte feedback frame (big-endian fields).
    /// Angle is an 8192-count single-turn value; delta accumulation prevents a
    /// discontinuity when the raw count rolls over 8191 -> 0 (or 0 -> 8191).
    pub fn read(&mut self, data: &[u8; 8]) {
        let angle_count = u16::from_be_bytes([data[0], data[1]]) & 0x1FFF;
        let speed = i16::from_be_bytes([data[2], data[3]]);
        let current = i16::from_be_bytes([data[4], data[5]]);

        if !self.angle_initialized {
            self.angle_rad = angle_count as f32 * (core::f32::consts::TAU / 8192.0);
            self.previous_angle_count = angle_count;
            self.angle_initialized = true;
        } else {
            let mut delta = angle_count as i32 - self.previous_angle_count as i32;
            if delta > 4096 {
                delta -= 8192;
            } else if delta < -4096 {
                delta += 8192;
            }
            self.angle_rad += delta as f32 * (core::f32::consts::TAU / 8192.0);
            self.previous_angle_count = angle_count;
        }

        self.speed_rpm = speed as f32;
        self.current_raw = current;
        self.temperature_c = data[6];
    }
}

/// PID gains and state. `maxout` is a symmetric output limit; setting it to
/// zero guarantees a zero output, which is used to isolate the speed loop.
#[derive(Default)]
pub struct Pid {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub integral_limit: f32,
    pub maxout: f32,
    pub integral: f32,
    pub previous_error: f32,
    pub has_previous: bool,
}

impl Pid {
    pub const fn new(kp: f32, ki: f32, kd: f32, integral_limit: f32, maxout: f32) -> Self {
        Self {
            kp,
            ki,
            kd,
            integral_limit,
            maxout,
            integral: 0.0,
            previous_error: 0.0,
            has_previous: false,
        }
    }

    /// Clear the integral and derivative history.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.previous_error = 0.0;
        self.has_previous = false;
    }

    /// `target` and `measured` must use the same unit. `dt_s` is seconds.
    /// Conditional integration prevents the integral from winding farther into saturation.
    pub fn calculate(&mut self, target: f32, measured: f32, dt_s: f32) -> f32 {
        let maxout = self.maxout;
        self.calculate_with_limit(target, measured, dt_s, maxout)
    }

    /// Calculate using an additional state-dependent limit without overwriting
    /// the configurable `maxout` field (which remains available for loop tuning).
    pub fn calculate_with_limit(
        &mut self,
        target: f32,
        measured: f32,
        dt_s: f32,
        output_limit: f32,
    ) -> f32 {
        let limit = self.maxout.abs().min(output_limit.abs());
        if !dt_s.is_finite() || dt_s <= 0.0 || !limit.is_finite() || limit <= 0.0 {
            self.integral = 0.0;
            self.previous_error = target - measured;
            self.has_previous = true;
            return 0.0;
        }

        let error = target - measured;
        let derivative = if self.has_previous {
            (error - self.previous_error) / dt_s
        } else {
            0.0
        };
        let next_integral = (self.integral + error * dt_s)
            .clamp(-self.integral_limit.abs(), self.integral_limit.abs());
        let unconstrained = self.kp * error + self.ki * next_integral + self.kd * derivative;
        let output = unconstrained.clamp(-limit, limit);

        // Integrate when unsaturated, or when the error would pull the output
        // back out of saturation. This avoids worsening saturation.
        let saturated_high = unconstrained > limit;
        let saturated_low = unconstrained < -limit;
        if (!saturated_high && !saturated_low)
            || (saturated_high && error < 0.0)
            || (saturated_low && error > 0.0)
        {
            self.integral = next_integral;
        }

        self.previous_error = error;
        self.has_previous = true;
        output
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Waiting,
    Prepare,
    Running,
    Error,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    PrepareTimeout,
    YawStall,
    PitchStall,
    YawHighFrequencyOscillation,
    PitchHighFrequencyOscillation,
}

/// One gimbal axis: motor feedback, joint-space measurements, targets and PIDs.
#[derive(Default)]
pub struct Axis {
    pub motor: Motor,
    /// Measured joint angle in rad, after zero offset and transmission conversion.
    pub angle_rad: f32,
    /// Measured joint speed in rpm, after transmission conversion.
    pub speed_rpm: f32,
    pub target_angle_rad: f32,
    /// Position loop output / speed loop target in joint rpm.
    pub target_rpm: f32,
    pub position_pid: Pid,
    pub speed_pid: Pid,
    /// Diagnostic fields exposed for Tuning Studio.
    pub stall_ticks: u16,
    pub oscillation_high_ticks: u16,
    pub oscillation_frequency_hz: f32,
    oscillation_last_sign: i8,
    oscillation_last_cross_tick: u32,
    oscillation_last_positive_tick: u32,
    oscillation_last_negative_tick: u32,
}

fn make_axis(
    position_kp: f32,
    position_ki: f32,
    position_kd: f32,
    speed_kp: f32,
    speed_ki: f32,
    speed_kd: f32,
) -> Axis {
    Axis {
        position_pid: Pid::new(
            position_kp,
            position_ki,
            position_kd,
            POSITION_INTEGRAL_LIMIT,
            POSITION_MAX_RPM,
        ),
        speed_pid: Pid::new(
            speed_kp,
            speed_ki,
            speed_kd,
            SPEED_INTEGRAL_LIMIT,
            MAX_VOLTAGE_RAW,
        ),
        ..Axis::default()
    }
}

/// Shared control state for the 1 kHz control task.
pub struct Control {
    pub state: State,
    pub fault: Option<Fault>,
    pub yaw: Axis,
    pub pitch: Axis,
    pub remote: Option<dm_mc02::Dr16>,
    pub remote_silent_ticks: u16,
    pub yaw_feedback_age_ticks: u16,
    pub pitch_feedback_age_ticks: u16,
    pub prepare_elapsed_ticks: u16,
    pub prepare_settled_ticks: u16,
    pub tick_count: u32,
    enable_armed: bool,
    enable_request_pending: bool,
    recovery_armed: bool,
    recovery_request: bool,
    previous_left_switch: u8,
}

impl Default for Control {
    fn default() -> Self {
        Self {
            state: State::Waiting,
            fault: None,
            yaw: make_axis(
                YAW_POSITION_KP,
                YAW_POSITION_KI,
                YAW_POSITION_KD,
                YAW_SPEED_KP,
                YAW_SPEED_KI,
                YAW_SPEED_KD,
            ),
            pitch: make_axis(
                PITCH_POSITION_KP,
                PITCH_POSITION_KI,
                PITCH_POSITION_KD,
                PITCH_SPEED_KP,
                PITCH_SPEED_KI,
                PITCH_SPEED_KD,
            ),
            remote: None,
            remote_silent_ticks: REMOTE_SILENT_TICKS,
            yaw_feedback_age_ticks: FEEDBACK_TIMEOUT_TICKS + 1,
            pitch_feedback_age_ticks: FEEDBACK_TIMEOUT_TICKS + 1,
            prepare_elapsed_ticks: 0,
            prepare_settled_ticks: 0,
            tick_count: 0,
            enable_armed: false,
            enable_request_pending: false,
            recovery_armed: false,
            recovery_request: false,
            previous_left_switch: 0,
        }
    }
}

impl Control {
    pub fn disable_all(&mut self) {
        self.yaw.motor.disable();
        self.pitch.motor.disable();
        self.yaw.target_rpm = 0.0;
        self.pitch.target_rpm = 0.0;
    }

    /// One 1 ms cycle: remote, feedback, mode, control update, CAN transmit.
    pub fn tick(&mut self, can: &mut Can1) {
        self.tick_count = self.tick_count.wrapping_add(1);
        self.read_remote();
        self.read_feedback(can);
        self.update_mode();
        self.update();
        self.transmit(can);
    }

    pub fn read_remote(&mut self) {
        self.remote_silent_ticks = self.remote_silent_ticks.saturating_add(1);
        if let Some(remote) = dm_mc02::REMOTE.try_take() {
            self.remote = remote;
            if self.remote.is_some() {
                self.remote_silent_ticks = 0;
            }
        }
        if self.remote_silent_ticks >= REMOTE_SILENT_TICKS {
            self.remote = None;
        }
        if self.remote.is_none() {
            self.disable_all();
            self.enable_armed = false;
            self.enable_request_pending = false;
            self.recovery_armed = false;
            self.recovery_request = false;
            self.previous_left_switch = 0;
            if self.state != State::Error {
                self.state = State::Waiting;
            }
        }
    }

    /// Drain all queued CAN frames. GM6020 feedback ID is 0x204 + motor ID.
    pub fn read_feedback(&mut self, can: &mut Can1) {
        self.yaw_feedback_age_ticks = self.yaw_feedback_age_ticks.saturating_add(1);
        self.pitch_feedback_age_ticks = self.pitch_feedback_age_ticks.saturating_add(1);

        let receiver = can.reader();
        while let Ok(received) = receiver.try_receive() {
            match received {
                Ok(envelope) => {
                    let frame = envelope.frame;
                    let rx_count = CAN_RX_FRAMES.fetch_add(1, Ordering::Relaxed) + 1;

                    if rx_count == 1 || rx_count % 200 == 0 {
                        rtt_target::rprintln!(
                            "CAN RX RAW #{} id={:?} dlc={} remote={} data={:?}",
                            rx_count,
                            frame.id(),
                            frame.dlc(),
                            frame.is_remote_frame(),
                            frame.data()
                        );
                    }
                    if frame.is_remote_frame() || frame.dlc() != 8 {
                        continue;
                    }
                    let id = match frame.id() {
                        Id::Standard(id) => id.as_raw(),
                        Id::Extended(_) => continue,
                    };
                    let rx_count = CAN_RX_FRAMES.fetch_add(1, Ordering::Relaxed) + 1;

                    if rx_count % 200 == 1 {
                        rtt_target::rprintln!(
                            "CAN RX id={:#05x} dlc={} data={:?}",
                            id,
                            frame.dlc(),
                            frame.data()
                        );
                    }
                    let Ok(data) = <&[u8; 8]>::try_from(frame.data()) else {
                        continue;
                    };
                    if id == 0x204 + YAW_MOTOR_ID as u16 {
                        self.yaw.motor.read(data);
                        self.yaw_feedback_age_ticks = 0;
                    } else if id == 0x204 + PITCH_MOTOR_ID as u16 {
                        self.pitch.motor.read(data);
                        self.pitch_feedback_age_ticks = 0;
                    }
                }
                Err(error) => dm_mc02::log_can_error(error),
            }
        }

        self.yaw.angle_rad = (self.yaw.motor.angle_rad - YAW_ZERO_MOTOR_RAD)
            * YAW_MOTOR_TO_AXIS_RATIO
            * YAW_MOTOR_TO_AXIS_SIGN;
        self.yaw.speed_rpm =
            self.yaw.motor.speed_rpm * YAW_MOTOR_TO_AXIS_RATIO * YAW_MOTOR_TO_AXIS_SIGN;
        self.pitch.angle_rad = (self.pitch.motor.angle_rad - PITCH_ZERO_MOTOR_RAD)
            * PITCH_MOTOR_TO_AXIS_RATIO
            * PITCH_MOTOR_TO_AXIS_SIGN;
        self.pitch.speed_rpm =
            self.pitch.motor.speed_rpm * PITCH_MOTOR_TO_AXIS_RATIO * PITCH_MOTOR_TO_AXIS_SIGN;
    }

    fn feedback_is_fresh(&self) -> bool {
        self.yaw_feedback_age_ticks <= FEEDBACK_TIMEOUT_TICKS
            && self.pitch_feedback_age_ticks <= FEEDBACK_TIMEOUT_TICKS
    }

    /// Recognise edge-triggered switch gestures, not a switch held at startup.
    /// Enable: right switch down (2), then middle (3). Error recovery: keep right
    /// switch middle, move left switch down (2), then up (1).
    fn update_switch_gestures(&mut self) {
        self.recovery_request = false;
        let Some(remote) = self.remote else {
            self.enable_armed = false;
            self.enable_request_pending = false;
            self.recovery_armed = false;
            self.previous_left_switch = 0;
            return;
        };

        if self.state != State::Error {
            match remote.right_switch {
                2 => {
                    self.enable_armed = true;
                    self.enable_request_pending = false;
                }
                1 => {
                    self.enable_armed = false;
                    self.enable_request_pending = false;
                }
                3 if self.enable_armed => {
                    self.enable_request_pending = true;
                    self.enable_armed = false;
                }
                _ => {}
            }
            self.recovery_armed = false;
        } else if remote.right_switch == 3 {
            if remote.left_switch == 2 {
                self.recovery_armed = true;
            } else if remote.left_switch == 1
                && self.recovery_armed
                && self.previous_left_switch == 2
            {
                self.recovery_request = true;
                self.recovery_armed = false;
            } else if remote.left_switch == 3 {
                self.recovery_armed = false;
            }
        } else {
            self.recovery_armed = false;
        }

        self.previous_left_switch = remote.left_switch;
    }

    fn reset_pids(&mut self) {
        self.yaw.position_pid.reset();
        self.yaw.speed_pid.reset();
        self.pitch.position_pid.reset();
        self.pitch.speed_pid.reset();
    }

    fn reset_axis_control(&mut self) {
        self.reset_pids();
        self.yaw.stall_ticks = 0;
        self.pitch.stall_ticks = 0;
        Self::reset_oscillation(&mut self.yaw);
        Self::reset_oscillation(&mut self.pitch);
    }

    fn reset_oscillation(axis: &mut Axis) {
        axis.oscillation_high_ticks = 0;
        axis.oscillation_frequency_hz = 0.0;
        axis.oscillation_last_sign = 0;
        axis.oscillation_last_cross_tick = 0;
        axis.oscillation_last_positive_tick = 0;
        axis.oscillation_last_negative_tick = 0;
    }

    fn enter_waiting(&mut self) {
        self.state = State::Waiting;
        self.disable_all();
        self.prepare_elapsed_ticks = 0;
        self.prepare_settled_ticks = 0;
        self.enable_request_pending = false;
        self.reset_axis_control();
    }

    fn enter_prepare(&mut self) {
        self.state = State::Prepare;
        self.fault = None;
        self.prepare_elapsed_ticks = 0;
        self.prepare_settled_ticks = 0;
        if SPEED_TEST_MODE {
            // In speed-test mode, hold the current pose during the arming delay.
            self.yaw.target_angle_rad = self.yaw.angle_rad;
            self.pitch.target_angle_rad = self.pitch.angle_rad;
        } else {
            self.yaw.target_angle_rad = 0.0;
            self.pitch.target_angle_rad = 0.0;
        }
        self.reset_axis_control();
        self.enable_request_pending = false;
        if SPEED_TEST_MODE {
            rtt_target::rprintln!("State -> Prepare: speed-test arming; outputs remain zero");
        } else {
            rtt_target::rprintln!("State -> Prepare: recenter to calibrated reference pose");
        }
    }

    fn enter_error(&mut self, fault: Fault) {
        self.state = State::Error;
        self.fault = Some(fault);
        self.disable_all();
        self.recovery_armed = false;
        self.recovery_request = false;
        // Keep the detection counters visible in Tuning Studio after the latch.
        self.reset_pids();
        rtt_target::rprintln!("State -> Error: {:?}", fault);
    }

    fn recover_to_running(&mut self) {
        self.yaw.target_angle_rad = self.yaw.angle_rad;
        self.pitch.target_angle_rad = self.pitch.angle_rad;
        self.yaw.target_rpm = 0.0;
        self.pitch.target_rpm = 0.0;
        self.fault = None;
        self.reset_axis_control();
        self.state = State::Running;
        rtt_target::rprintln!(
            "Manual recovery -> Running at current pose: yaw={:.3} pitch={:.3}",
            self.yaw.angle_rad,
            self.pitch.angle_rad,
        );
    }

    pub fn update_mode(&mut self) {
        self.update_switch_gestures();

        if self.state == State::Error {
            self.disable_all();
            let remote_ready = self.remote.map(|r| r.right_switch == 3).unwrap_or(false);
            if self.recovery_request && remote_ready && self.feedback_is_fresh() {
                self.recover_to_running();
            }
            return;
        }

        if self.remote.is_none() {
            if self.state != State::Waiting {
                self.enter_waiting();
            }
            return;
        }

        if !self.feedback_is_fresh() {
            if self.state != State::Waiting {
                rtt_target::rprintln!("Feedback stale: returning to Waiting");
                self.enter_waiting();
            }
            return;
        }

        let right_switch = self.remote.map(|r| r.right_switch).unwrap_or(1);
        if self.state != State::Waiting && right_switch != 3 {
            self.enter_waiting();
            return;
        }

        match self.state {
            State::Waiting => {
                if self.enable_request_pending && right_switch == 3 {
                    if CALIBRATION_VALID || SPEED_TEST_MODE {
                        self.enter_prepare();
                    } else {
                        rtt_target::rprintln!(
                            "Enable ignored: calibrate motor IDs, zero offsets, ratios, signs and travel limits; then set CALIBRATION_VALID=true"
                        );
                        self.enable_request_pending = false;
                    }
                }
            }
            State::Prepare => {
                self.prepare_elapsed_ticks = self.prepare_elapsed_ticks.saturating_add(1);
                if let Some(fault) = self.update_fault_detection() {
                    self.enter_error(fault);
                    return;
                }
                if self.prepare_elapsed_ticks >= PREPARE_TIMEOUT_TICKS {
                    self.enter_error(Fault::PrepareTimeout);
                    return;
                }
                let settled = (self.yaw.target_angle_rad - self.yaw.angle_rad).abs()
                    <= PREPARE_ANGLE_TOLERANCE_RAD
                    && (self.pitch.target_angle_rad - self.pitch.angle_rad).abs()
                        <= PREPARE_ANGLE_TOLERANCE_RAD
                    && self.yaw.speed_rpm.abs() <= PREPARE_SPEED_TOLERANCE_RPM
                    && self.pitch.speed_rpm.abs() <= PREPARE_SPEED_TOLERANCE_RPM;
                if settled {
                    self.prepare_settled_ticks = self.prepare_settled_ticks.saturating_add(1);
                } else {
                    self.prepare_settled_ticks = 0;
                }
                if self.prepare_settled_ticks >= PREPARE_SETTLE_TICKS {
                    self.state = State::Running;
                    self.reset_axis_control();
                    rtt_target::rprintln!("State -> Running: both axes settled");
                }
            }
            State::Running => {
                if let Some(fault) = self.update_fault_detection() {
                    self.enter_error(fault);
                }
            }
            State::Error => {}
        }
    }

    fn update_fault_detection(&mut self) -> Option<Fault> {
        let yaw_angle = self.yaw.angle_rad;
        if let Some(fault) = Self::update_axis_fault(&mut self.yaw, yaw_angle, self.tick_count) {
            return Some(match fault {
                AxisFault::Stall => Fault::YawStall,
                AxisFault::Oscillation => Fault::YawHighFrequencyOscillation,
            });
        }
        let pitch_angle = self.pitch.angle_rad;
        if let Some(fault) = Self::update_axis_fault(&mut self.pitch, pitch_angle, self.tick_count)
        {
            return Some(match fault {
                AxisFault::Stall => Fault::PitchStall,
                AxisFault::Oscillation => Fault::PitchHighFrequencyOscillation,
            });
        }
        None
    }

    fn update_axis_fault(
        axis: &mut Axis,
        measured_angle_rad: f32,
        tick_count: u32,
    ) -> Option<AxisFault> {
        let position_error = axis.target_angle_rad - measured_angle_rad;
        let stall_demand = axis.target_rpm.abs() >= STALL_DEMAND_RPM
            || position_error.abs() >= STALL_POSITION_ERROR_RAD;
        let stall_output = axis.motor.command_voltage_raw.abs() >= STALL_OUTPUT_RAW;
        if stall_demand && stall_output && axis.speed_rpm.abs() <= STALL_SPEED_RPM {
            axis.stall_ticks = axis.stall_ticks.saturating_add(1);
        } else {
            axis.stall_ticks = 0;
        }
        if axis.stall_ticks >= STALL_DURATION_TICKS {
            return Some(AxisFault::Stall);
        }

        // Hysteresis requires the error to cross +/- threshold, filtering small noise.
        let sign = if position_error >= OSCILLATION_ERROR_THRESHOLD_RAD {
            1
        } else if position_error <= -OSCILLATION_ERROR_THRESHOLD_RAD {
            -1
        } else {
            0
        };
        if sign != 0 {
            if axis.oscillation_last_sign == 0 {
                axis.oscillation_last_sign = sign;
                axis.oscillation_last_cross_tick = tick_count;
                if sign > 0 {
                    axis.oscillation_last_positive_tick = tick_count;
                } else {
                    axis.oscillation_last_negative_tick = tick_count;
                }
            } else if sign != axis.oscillation_last_sign {
                let half_cycle = tick_count.wrapping_sub(axis.oscillation_last_cross_tick);
                if (OSCILLATION_MIN_HALF_CYCLE_TICKS..=OSCILLATION_MAX_HALF_CYCLE_TICKS)
                    .contains(&half_cycle)
                {
                    let same_direction_tick = if sign > 0 {
                        axis.oscillation_last_positive_tick
                    } else {
                        axis.oscillation_last_negative_tick
                    };
                    if same_direction_tick != 0 {
                        let period = tick_count.wrapping_sub(same_direction_tick);
                        if period > 0 {
                            axis.oscillation_frequency_hz = 1_000.0 / period as f32;
                            if axis.oscillation_frequency_hz > OSCILLATION_LIMIT_HZ {
                                axis.oscillation_high_ticks = axis
                                    .oscillation_high_ticks
                                    .saturating_add(half_cycle.min(u16::MAX as u32) as u16);
                            } else {
                                axis.oscillation_high_ticks = 0;
                            }
                        }
                    }
                    if sign > 0 {
                        axis.oscillation_last_positive_tick = tick_count;
                    } else {
                        axis.oscillation_last_negative_tick = tick_count;
                    }
                } else {
                    axis.oscillation_high_ticks = 0;
                    axis.oscillation_frequency_hz = 0.0;
                    if sign > 0 {
                        axis.oscillation_last_positive_tick = tick_count;
                    } else {
                        axis.oscillation_last_negative_tick = tick_count;
                    }
                }
                axis.oscillation_last_cross_tick = tick_count;
                axis.oscillation_last_sign = sign;
            }
        }

        if axis.oscillation_high_ticks >= OSCILLATION_DURATION_TICKS {
            Some(AxisFault::Oscillation)
        } else {
            None
        }
    }

    /// Run the cascade only in Prepare/Running. Waiting and Error always send zero.
    pub fn update(&mut self) {
        match self.state {
            State::Waiting | State::Error => {
                self.disable_all();
                return;
            }
            State::Prepare => {
                if SPEED_TEST_MODE {
                    // Keep the mechanism unpowered while waiting for stable feedback.
                    self.yaw.target_angle_rad = self.yaw.angle_rad;
                    self.pitch.target_angle_rad = self.pitch.angle_rad;
                    self.disable_all();
                    return;
                } else {
                    self.yaw.target_angle_rad = 0.0;
                    self.pitch.target_angle_rad = 0.0;
                }
            }
            State::Running => {
                let Some(remote) = self.remote else {
                    self.disable_all();
                    return;
                };
                let yaw_input = normalize_stick(remote.channels[2]) * YAW_STICK_SIGN;
                let pitch_input = normalize_stick(remote.channels[3]) * PITCH_STICK_SIGN;
                if SPEED_TEST_MODE {
                    // The stick commands speed directly. Stop commanding toward
                    // either software travel limit; the normal mode is unchanged.
                    let yaw_blocked =
                        (self.yaw.angle_rad <= YAW_MIN_RAD + SPEED_TEST_LIMIT_MARGIN_RAD
                            && yaw_input < 0.0)
                        || (self.yaw.angle_rad >= YAW_MAX_RAD - SPEED_TEST_LIMIT_MARGIN_RAD
                            && yaw_input > 0.0);
                    let pitch_blocked =
                        (self.pitch.angle_rad <= PITCH_MIN_RAD + SPEED_TEST_LIMIT_MARGIN_RAD
                            && pitch_input < 0.0)
                        || (self.pitch.angle_rad >= PITCH_MAX_RAD - SPEED_TEST_LIMIT_MARGIN_RAD
                            && pitch_input > 0.0);
                    self.yaw.target_rpm = if SPEED_TEST_YAW_ENABLED && !yaw_blocked {
                        yaw_input * SPEED_TEST_MAX_RPM
                    } else {
                        0.0
                    };
                    self.pitch.target_rpm = if SPEED_TEST_PITCH_ENABLED && !pitch_blocked {
                        pitch_input * SPEED_TEST_MAX_RPM
                    } else {
                        0.0
                    };
                } else {
                    self.yaw.target_angle_rad = (self.yaw.target_angle_rad
                        + yaw_input * MAX_TARGET_RATE_RAD_S * DT_S)
                        .clamp(YAW_MIN_RAD, YAW_MAX_RAD);
                    self.pitch.target_angle_rad = (self.pitch.target_angle_rad
                        + pitch_input * MAX_TARGET_RATE_RAD_S * DT_S)
                        .clamp(PITCH_MIN_RAD, PITCH_MAX_RAD);
                }
            }
        }

        let preparing = self.state == State::Prepare;
        let position_limit = if preparing {
            PREPARE_MAX_RPM
        } else {
            POSITION_MAX_RPM
        };
        let voltage_limit = if SPEED_TEST_MODE {
            SPEED_TEST_MAX_VOLTAGE_RAW
        } else if preparing {
            PREPARE_MAX_VOLTAGE_RAW
        } else {
            MAX_VOLTAGE_RAW
        };

        if !SPEED_TEST_MODE {
            self.yaw.target_rpm = self.yaw.position_pid.calculate_with_limit(
                self.yaw.target_angle_rad,
                self.yaw.angle_rad,
                DT_S,
                position_limit,
            );
            self.pitch.target_rpm = self.pitch.position_pid.calculate_with_limit(
                self.pitch.target_angle_rad,
                self.pitch.angle_rad,
                DT_S,
                position_limit,
            );
        }

        if !SPEED_TEST_MODE || SPEED_TEST_YAW_ENABLED {
            self.yaw.motor.command_voltage_raw = self.yaw.speed_pid.calculate_with_limit(
                self.yaw.target_rpm,
                self.yaw.speed_rpm,
                DT_S,
                voltage_limit,
            );
        } else {
            self.yaw.speed_pid.reset();
            self.yaw.motor.disable();
        }

        if !SPEED_TEST_MODE || SPEED_TEST_PITCH_ENABLED {
            self.pitch.motor.command_voltage_raw = self.pitch.speed_pid.calculate_with_limit(
                self.pitch.target_rpm,
                self.pitch.speed_rpm,
                DT_S,
                voltage_limit,
            );
        } else {
            self.pitch.speed_pid.reset();
            self.pitch.motor.disable();
        }
    }

    /// Send 0x1FF voltage commands. Motor IDs 1..4 occupy consecutive big-endian
    /// i16 slots; unused motor slots remain zero.
    pub fn transmit(&mut self, can: &mut Can1) {
        let mut data = [0u8; 8];
        if self.state == State::Prepare || self.state == State::Running {
            write_voltage_slot(&mut data, YAW_MOTOR_ID, self.yaw.motor.command_voltage_raw);
            write_voltage_slot(
                &mut data,
                PITCH_MOTOR_ID,
                self.pitch.motor.command_voltage_raw,
            );
        } else {
            self.disable_all();
        }
        let frame = Frame::new_standard(MOTOR_COMMAND_ID, &data).unwrap();
        if can.writer().try_write(frame).is_err() {
            TX_FAILED.fetch_add(1, Ordering::Relaxed);
        }
    }
}

#[derive(Clone, Copy)]
enum AxisFault {
    Stall,
    Oscillation,
}

fn normalize_stick(raw: i16) -> f32 {
    let value = (raw as f32 / 660.0).clamp(-1.0, 1.0);
    let magnitude = value.abs();
    if magnitude <= STICK_DEADZONE {
        0.0
    } else {
        value.signum() * ((magnitude - STICK_DEADZONE) / (1.0 - STICK_DEADZONE))
    }
}

fn write_voltage_slot(data: &mut [u8; 8], motor_id: u8, command_raw: f32) {
    if !(1..=4).contains(&motor_id) || !command_raw.is_finite() {
        return;
    }
    let limit = MAX_VOLTAGE_RAW as i32;
    // `round()` is supplied by std / FloatCore, not core::f32 in this no_std target.
    // Round half away from zero explicitly after clamping to the safe range.
    let limited = command_raw.clamp(-(limit as f32), limit as f32);
    let rounded = if limited >= 0.0 {
        (limited + 0.5) as i32
    } else {
        (limited - 0.5) as i32
    };
    let command = rounded.clamp(-limit, limit) as i16;
    let offset = (motor_id as usize - 1) * 2;
    data[offset..offset + 2].copy_from_slice(&command.to_be_bytes());
}

// Set up RTT and the board, then start the remote and control tasks.
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    rtt_target::rtt_init_print!(rtt_target::ChannelMode::NoBlockTrim, 1024);
    rtt_target::rprintln!("Gimbal control started");
    let (can, watchdog, remote) = dm_mc02::init();
    rtt_target::rprintln!("Gimbal control started; outputs locked until calibration is enabled");
    rtt_target::rprintln!(
        "Limits: yaw [{:.4}, {:.4}], pitch [{:.4}, {:.4}]",
        YAW_MIN_RAD,
        YAW_MAX_RAD,
        PITCH_MIN_RAD,
        PITCH_MAX_RAD
    );

    spawner.spawn(dm_mc02::remote_task(remote).unwrap());
    spawner.spawn(control_task(can, watchdog).unwrap());
}

// Run at 1 kHz and feed watchdog only after a completed tick.
#[embassy_executor::task]
async fn control_task(mut can: Can1, mut watchdog: dm_mc02::Watchdog) {
    let mut control = Control::default();
    let mut ticker = Ticker::every(TICK);
    let mut last = Instant::now();
    let mut log_ticks = 0u16;
    loop {
        ticker.next().await;
        let now = Instant::now();
        if now - last > TICK * 2 {
            ticker.reset();
        }
        last = now;
        control.tick(&mut can);
        // Read raw motor feedback
        let yaw_angle = control.yaw.motor.angle_rad;
        let yaw_speed = control.yaw.motor.speed_rpm;

        let pitch_angle = control.pitch.motor.angle_rad;
        let pitch_speed = control.pitch.motor.speed_rpm;
        // Diagnostic input snapshot: confirms the receiver and switch gesture.
        let (right_switch, left_switch, yaw_channel, pitch_channel) =
            match control.remote {
                Some(remote) => (
                    remote.right_switch,
                    remote.left_switch,
                    remote.channels[2],
                    remote.channels[3],
                ),
                None => (0, 0, 0, 0),
            };

        log_ticks = log_ticks.saturating_add(1);
        if log_ticks >= 200 {
            log_ticks = 0;
            rtt_target::rprintln!(
                "state={:?} fault={:?} remote_silent={} rsw={} lsw={} yaw_ch={} pitch_ch={} armed={} pending={} yaw angle={:.3}/{:.3} motor={:.3} rpm={:.1}/{:.1} out={:.0} current_raw={} age={} stall={} osc={:.1}Hz pitch angle={:.3}/{:.3} motor={:.3} rpm={:.1}/{:.1} out={:.0} current_raw={} age={} stall={} osc={:.1}Hz tx_failed={} can_errors={} can_rx_raw={}",
                control.state,
                control.fault,
                control.remote_silent_ticks,
                right_switch,
                left_switch,
                yaw_channel,
                pitch_channel,
                control.enable_armed,
                control.enable_request_pending,
                control.yaw.angle_rad,
                control.yaw.target_angle_rad,
                control.yaw.motor.angle_rad,
                control.yaw.speed_rpm,
                control.yaw.target_rpm,
                control.yaw.motor.command_voltage_raw,
                control.yaw.motor.current_raw,
                control.yaw_feedback_age_ticks,
                control.yaw.stall_ticks,
                control.yaw.oscillation_frequency_hz,
                control.pitch.angle_rad,
                control.pitch.target_angle_rad,
                control.pitch.motor.angle_rad,
                control.pitch.speed_rpm,
                control.pitch.target_rpm,
                control.pitch.motor.command_voltage_raw,
                control.pitch.motor.current_raw,
                control.pitch_feedback_age_ticks,
                control.pitch.stall_ticks,
                control.pitch.oscillation_frequency_hz,
                TX_FAILED.load(Ordering::Relaxed),
                dm_mc02::CAN_ERRORS.load(Ordering::Relaxed),
                CAN_RX_FRAMES.load(Ordering::Relaxed),
            );
        }
        watchdog.pet();
    }
}
