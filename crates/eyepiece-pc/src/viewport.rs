//! Deterministic mapping from timestamped head pose samples to a bounded viewport.
//!
//! Positive yaw moves the viewport right; positive pitch moves it up (toward
//! smaller canvas Y coordinates). Yaw differences use the shortest path across
//! the ±180° wrap. The neutral viewport is centered in the available travel.
//! Samples use caller-provided monotonic millisecond timestamps, so this module
//! does not depend on a clock or a capture backend.

/// Pixel dimensions of the virtual canvas or visible viewport.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Size {
    pub width: u32,
    pub height: u32,
}

/// Top-left origin of the viewport, in canvas pixels.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Origin {
    pub x: u32,
    pub y: u32,
}

/// A yaw/pitch observation and the monotonic time at which it was sampled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseSample {
    pub timestamp_ms: u64,
    pub yaw_degrees: f64,
    pub pitch_degrees: f64,
}

/// Mapping and tracking policy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    /// Horizontal travel in pixels per degree of yaw.
    pub gain_x: f64,
    /// Vertical travel in pixels per degree of pitch. Set to zero to disable it.
    pub gain_y: f64,
    /// A sample is fresh while its age is at most this many milliseconds.
    pub stale_timeout_ms: u64,
    /// Optional per-sample smoothing fraction in `0.0..=1.0`.
    ///
    /// `1.0` applies the target immediately; smaller values ease toward it.
    pub smoothing: Option<f64>,
}

/// Largest supported pixel-per-degree mapping gain.
///
/// Keeping this below the canvas coordinate range bounds every gain product
/// after yaw and pitch have been normalized to their supported ranges.
const MAX_GAIN: f64 = u32::MAX as f64;
/// Pitch is a physical tilt angle, unlike yaw which wraps continuously.
const MAX_PITCH_DEGREES: f64 = 90.0;

impl Default for Config {
    fn default() -> Self {
        Self {
            gain_x: 20.0,
            gain_y: 0.0,
            stale_timeout_ms: 500,
            smoothing: None,
        }
    }
}

/// Invalid canvas, viewport, or controller configuration.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ControllerError {
    ZeroCanvasSize,
    ZeroViewportSize,
    ViewportExceedsCanvas,
    InvalidGain,
    InvalidSmoothing,
}

/// Pure pose-to-viewport controller. Call [`Controller::update`] with the
/// current monotonic time and newest available sample.
pub struct Controller {
    canvas: Size,
    viewport: Size,
    config: Config,
    origin: [f64; 2],
    anchor: Option<[f64; 2]>,
    anchor_origin: [f64; 2],
    last_sample_ms: Option<u64>,
    stale: bool,
}

impl Controller {
    /// Creates a controller, initially centered in its available canvas travel.
    pub fn new(canvas: Size, viewport: Size, config: Config) -> Result<Self, ControllerError> {
        if canvas.width == 0 || canvas.height == 0 {
            return Err(ControllerError::ZeroCanvasSize);
        }
        if viewport.width == 0 || viewport.height == 0 {
            return Err(ControllerError::ZeroViewportSize);
        }
        if viewport.width > canvas.width || viewport.height > canvas.height {
            return Err(ControllerError::ViewportExceedsCanvas);
        }
        if !config.gain_x.is_finite()
            || config.gain_x < 0.0
            || config.gain_x > MAX_GAIN
            || !config.gain_y.is_finite()
            || config.gain_y < 0.0
            || config.gain_y > MAX_GAIN
        {
            return Err(ControllerError::InvalidGain);
        }
        if config
            .smoothing
            .is_some_and(|smoothing| !smoothing.is_finite() || !(0.0..=1.0).contains(&smoothing))
        {
            return Err(ControllerError::InvalidSmoothing);
        }

        let neutral = [
            f64::from(canvas.width - viewport.width) / 2.0,
            f64::from(canvas.height - viewport.height) / 2.0,
        ];
        Ok(Self {
            canvas,
            viewport,
            config,
            origin: neutral,
            anchor: None,
            anchor_origin: neutral,
            last_sample_ms: None,
            stale: true,
        })
    }

    /// Updates the controller and returns its bounded viewport origin.
    ///
    /// Non-finite, future-dated, and out-of-order samples are ignored. If no
    /// fresh sample arrives, the current origin is held. The first valid sample
    /// after startup or a stale interval becomes the new pose anchor and keeps
    /// the held origin, preventing a recovery jump.
    pub fn update(&mut self, now_ms: u64, sample: Option<PoseSample>) -> Origin {
        let was_stale = self.stale
            || self.last_sample_ms.map_or(true, |last| {
                now_ms.saturating_sub(last) > self.config.stale_timeout_ms
            });
        if was_stale {
            self.stale = true;
        }

        let fresh_sample = sample.filter(|sample| {
            sample.yaw_degrees.is_finite()
                && valid_pitch(sample.pitch_degrees)
                && sample.timestamp_ms <= now_ms
                && now_ms.saturating_sub(sample.timestamp_ms) <= self.config.stale_timeout_ms
                && self
                    .last_sample_ms
                    .map_or(true, |last| sample.timestamp_ms >= last)
        });

        if let Some(sample) = fresh_sample {
            let pose = [normalize_yaw(sample.yaw_degrees), sample.pitch_degrees];
            if was_stale || self.anchor.is_none() {
                self.anchor = Some(pose);
                self.anchor_origin = self.origin;
                self.last_sample_ms = Some(sample.timestamp_ms);
                self.stale = false;
            } else {
                let anchor = self.anchor.expect("active tracking has an anchor");
                let yaw_delta = shortest_angle_delta(pose[0], anchor[0]);
                let pitch_delta = pose[1] - anchor[1];
                let target = [
                    self.anchor_origin[0] + yaw_delta * self.config.gain_x,
                    self.anchor_origin[1] - pitch_delta * self.config.gain_y,
                ];
                let target = self.clamp(target);
                let smoothing = self.config.smoothing.unwrap_or(1.0);
                self.origin[0] += (target[0] - self.origin[0]) * smoothing;
                self.origin[1] += (target[1] - self.origin[1]) * smoothing;
                self.origin = self.clamp(self.origin);
                self.last_sample_ms = Some(sample.timestamp_ms);
                self.stale = false;
            }
        } else if self.last_sample_ms.map_or(true, |last| {
            now_ms.saturating_sub(last) > self.config.stale_timeout_ms
        }) {
            self.stale = true;
        }

        self.rounded_origin()
    }

    /// Marks tracking unavailable so the next valid sample re-anchors at the
    /// current origin, regardless of how long the inactive interval lasts.
    pub fn invalidate(&mut self) {
        self.anchor = None;
        self.stale = true;
    }

    /// Re-anchors to a fresh pose without moving the viewport.
    ///
    /// This is used after a bridge-side recenter: the next pose is relative to
    /// the new goggles neutral, so preserve the current viewport as its origin.
    pub fn reanchor(&mut self, now_ms: u64, sample: PoseSample) -> bool {
        if !sample.yaw_degrees.is_finite()
            || !valid_pitch(sample.pitch_degrees)
            || sample.timestamp_ms > now_ms
            || now_ms.saturating_sub(sample.timestamp_ms) > self.config.stale_timeout_ms
            || self
                .last_sample_ms
                .is_some_and(|last| sample.timestamp_ms < last)
        {
            return false;
        }
        self.anchor = Some([normalize_yaw(sample.yaw_degrees), sample.pitch_degrees]);
        self.anchor_origin = self.origin;
        self.last_sample_ms = Some(sample.timestamp_ms);
        self.stale = false;
        true
    }

    /// Explicitly anchors the supplied pose as neutral and recenters the view.
    ///
    /// Returns `false` and leaves state unchanged unless the sample is finite,
    /// within the supported pitch range, fresh at `now_ms`, and not older than
    /// the last accepted sample.
    pub fn recenter(&mut self, now_ms: u64, sample: PoseSample) -> bool {
        if !sample.yaw_degrees.is_finite()
            || !valid_pitch(sample.pitch_degrees)
            || sample.timestamp_ms > now_ms
            || now_ms.saturating_sub(sample.timestamp_ms) > self.config.stale_timeout_ms
            || self
                .last_sample_ms
                .is_some_and(|last| sample.timestamp_ms < last)
        {
            return false;
        }
        let neutral = [
            f64::from(self.canvas.width - self.viewport.width) / 2.0,
            f64::from(self.canvas.height - self.viewport.height) / 2.0,
        ];
        let pose = [normalize_yaw(sample.yaw_degrees), sample.pitch_degrees];
        self.origin = neutral;
        self.anchor_origin = neutral;
        self.anchor = Some(pose);
        self.last_sample_ms = Some(sample.timestamp_ms);
        self.stale = false;
        true
    }

    /// Moves to the neutral viewport even when tracking is missing or stale.
    ///
    /// A valid fresh sample is used as the new pose anchor. Otherwise the next
    /// fresh sample anchors at neutral, avoiding a recovery jump.
    pub fn recenter_view(&mut self, now_ms: u64, sample: Option<PoseSample>) {
        let neutral = [
            f64::from(self.canvas.width - self.viewport.width) / 2.0,
            f64::from(self.canvas.height - self.viewport.height) / 2.0,
        ];
        self.origin = neutral;
        self.anchor_origin = neutral;
        self.anchor = None;
        self.last_sample_ms = None;
        self.stale = true;
        if let Some(sample) = sample.filter(|sample| {
            sample.yaw_degrees.is_finite()
                && valid_pitch(sample.pitch_degrees)
                && sample.timestamp_ms <= now_ms
                && now_ms.saturating_sub(sample.timestamp_ms) <= self.config.stale_timeout_ms
        }) {
            self.anchor = Some([normalize_yaw(sample.yaw_degrees), sample.pitch_degrees]);
            self.last_sample_ms = Some(sample.timestamp_ms);
            self.stale = false;
        }
    }

    fn clamp(&self, origin: [f64; 2]) -> [f64; 2] {
        [
            origin[0].clamp(0.0, f64::from(self.canvas.width - self.viewport.width)),
            origin[1].clamp(0.0, f64::from(self.canvas.height - self.viewport.height)),
        ]
    }

    fn rounded_origin(&self) -> Origin {
        let bounded = self.clamp(self.origin);
        Origin {
            x: bounded[0].round() as u32,
            y: bounded[1].round() as u32,
        }
    }
}

fn shortest_angle_delta(angle: f64, anchor: f64) -> f64 {
    // Reduce each angle before subtracting: direct subtraction of finite
    // extremes (for example ±f64::MAX) can overflow to infinity.
    (normalize_yaw(angle) - normalize_yaw(anchor) + 180.0).rem_euclid(360.0) - 180.0
}

fn normalize_yaw(angle: f64) -> f64 {
    angle.rem_euclid(360.0)
}

fn valid_pitch(pitch: f64) -> bool {
    pitch.is_finite() && (-MAX_PITCH_DEGREES..=MAX_PITCH_DEGREES).contains(&pitch)
}

#[cfg(test)]
mod tests {
    use super::*;

    const CANVAS: Size = Size {
        width: 1000,
        height: 800,
    };
    const VIEW: Size = Size {
        width: 200,
        height: 100,
    };

    fn controller(config: Config) -> Controller {
        Controller::new(CANVAS, VIEW, config).unwrap()
    }

    fn sample(timestamp_ms: u64, yaw_degrees: f64, pitch_degrees: f64) -> PoseSample {
        PoseSample {
            timestamp_ms,
            yaw_degrees,
            pitch_degrees,
        }
    }

    #[test]
    fn starts_centered_and_clamps_at_canvas_limits() {
        let mut controller = controller(Config {
            gain_x: 20.0,
            gain_y: 20.0,
            ..Config::default()
        });
        assert_eq!(
            controller.update(0, Some(sample(0, 0.0, 0.0))),
            Origin { x: 400, y: 350 }
        );
        assert_eq!(
            controller.update(1, Some(sample(1, 40.0, -40.0))),
            Origin { x: 800, y: 700 }
        );
        assert_eq!(
            controller.update(2, Some(sample(2, -40.0, 40.0))),
            Origin { x: 0, y: 0 }
        );
    }

    #[test]
    fn maps_axes_and_wraps_yaw_by_shortest_path() {
        let mut controller = controller(Config {
            gain_x: 10.0,
            gain_y: 10.0,
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 179.0, 0.0)));
        assert_eq!(
            controller.update(1, Some(sample(1, -179.0, 2.0))),
            Origin { x: 420, y: 330 }
        );
    }

    #[test]
    fn recenter_anchors_pose_and_returns_to_neutral() {
        let mut controller = controller(Config {
            gain_x: 10.0,
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 0.0, 0.0)));
        assert_eq!(controller.update(1, Some(sample(1, 20.0, 0.0))).x, 600);
        assert!(controller.recenter(2, sample(2, 20.0, 0.0)));
        assert_eq!(
            controller.update(2, Some(sample(2, 20.0, 0.0))),
            Origin { x: 400, y: 350 }
        );
        assert_eq!(controller.update(3, Some(sample(3, 21.0, 0.0))).x, 410);
    }

    #[test]
    fn viewport_recenter_works_without_a_fresh_pose_and_reanchors_on_recovery() {
        let mut controller = controller(Config {
            gain_x: 10.0,
            stale_timeout_ms: 10,
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 0.0, 0.0)));
        assert_eq!(controller.update(1, Some(sample(1, 20.0, 0.0))).x, 600);

        controller.recenter_view(20, None);
        assert_eq!(controller.update(20, None), Origin { x: 400, y: 350 });
        assert_eq!(
            controller.update(21, Some(sample(21, 100.0, 0.0))),
            Origin { x: 400, y: 350 }
        );
        assert_eq!(controller.update(22, Some(sample(22, 101.0, 0.0))).x, 410);
    }

    #[test]
    fn stale_holds_origin_and_recovery_reanchors_without_jump() {
        let mut controller = controller(Config {
            gain_x: 10.0,
            stale_timeout_ms: 100,
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 0.0, 0.0)));
        let moved = controller.update(10, Some(sample(10, 10.0, 0.0)));
        assert_eq!(moved.x, 500);
        assert_eq!(controller.update(111, None), moved);
        let recovered = controller.update(120, Some(sample(120, 90.0, 0.0)));
        assert_eq!(recovered, moved);
        assert_eq!(controller.update(121, Some(sample(121, 91.0, 0.0))).x, 510);
    }

    #[test]
    fn inactive_tracking_immediately_reanchors_on_active_recovery() {
        let mut controller = controller(Config {
            gain_x: 10.0,
            stale_timeout_ms: 100,
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 0.0, 0.0)));
        let moved = controller.update(10, Some(sample(10, 10.0, 0.0)));
        assert_eq!(moved.x, 500);

        controller.invalidate();
        assert_eq!(controller.update(11, None), moved);
        assert_eq!(controller.update(12, Some(sample(12, 90.0, 0.0))), moved);
        assert_eq!(controller.update(13, Some(sample(13, 91.0, 0.0))).x, 510);
    }

    #[test]
    fn pose_reanchor_preserves_viewport_until_new_pose_moves() {
        let mut controller = controller(Config {
            gain_x: 10.0,
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 0.0, 0.0)));
        let moved = controller.update(10, Some(sample(10, 10.0, 0.0)));
        assert_eq!(moved.x, 500);

        assert!(controller.reanchor(11, sample(11, 0.0, 0.0)));
        assert_eq!(controller.update(11, Some(sample(11, 0.0, 0.0))), moved);
        assert_eq!(controller.update(12, Some(sample(12, 1.0, 0.0))).x, 510);
    }

    #[test]
    fn ignores_invalid_angles_future_samples_and_out_of_order_samples() {
        let mut controller = controller(Config::default());
        controller.update(10, Some(sample(10, 0.0, 0.0)));
        let initial = controller.update(11, Some(sample(11, f64::NAN, 1.0)));
        assert_eq!(initial, Origin { x: 400, y: 350 });
        assert_eq!(controller.update(12, Some(sample(13, 30.0, 0.0))), initial);
        assert_eq!(controller.update(13, Some(sample(9, 30.0, 0.0))), initial);
        assert!(!controller.recenter(14, sample(14, 0.0, f64::INFINITY)));
    }

    #[test]
    fn extreme_finite_angles_cannot_overflow_controller_state() {
        let mut controller = controller(Config {
            gain_x: f64::from(u32::MAX),
            gain_y: f64::from(u32::MAX),
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 0.0, 0.0)));

        // Opposite-sign extreme yaw values must be reduced before subtraction.
        let positive = controller.update(1, Some(sample(1, f64::MAX, 90.0)));
        assert!(positive.x <= CANVAS.width - VIEW.width);
        assert_eq!(positive.y, 0);
        let negative = controller.update(2, Some(sample(2, -f64::MAX, -90.0)));
        assert!(negative.x <= CANVAS.width - VIEW.width);
        assert_eq!(negative.y, CANVAS.height - VIEW.height);

        // Pitch outside the physical range is rejected without changing origin.
        assert_eq!(
            controller.update(3, Some(sample(3, 0.0, f64::MAX))),
            negative
        );
        let recovered = controller.update(4, Some(sample(4, 1.0, 0.0)));
        assert!(recovered.x <= CANVAS.width - VIEW.width);
        assert!(recovered.y <= CANVAS.height - VIEW.height);
    }

    #[test]
    fn recenter_rejects_stale_and_future_samples() {
        let mut controller = controller(Config {
            stale_timeout_ms: 10,
            ..Config::default()
        });
        controller.update(100, Some(sample(100, 0.0, 0.0)));
        let before = controller.update(101, Some(sample(101, 10.0, 0.0)));

        assert!(!controller.recenter(111, sample(100, 30.0, 0.0)));
        assert!(!controller.recenter(101, sample(102, 30.0, 0.0)));
        assert_eq!(controller.update(102, Some(sample(102, 10.0, 0.0))), before);
    }

    #[test]
    fn recenter_rejects_out_of_order_samples_without_changing_state() {
        let mut controller = controller(Config {
            gain_x: 10.0,
            ..Config::default()
        });
        controller.update(100, Some(sample(100, 0.0, 0.0)));
        let before = controller.update(101, Some(sample(101, 10.0, 0.0)));

        assert_eq!(before.x, 500);
        assert!(!controller.recenter(102, sample(100, 30.0, 0.0)));
        assert_eq!(controller.update(102, Some(sample(102, 10.0, 0.0))), before);
    }

    #[test]
    fn validates_dimensions_gain_and_smoothing() {
        assert_eq!(
            Controller::new(
                Size {
                    width: 0,
                    height: 1
                },
                VIEW,
                Config::default()
            )
            .err(),
            Some(ControllerError::ZeroCanvasSize)
        );
        assert_eq!(
            Controller::new(
                CANVAS,
                Size {
                    width: 1,
                    height: 0
                },
                Config::default()
            )
            .err(),
            Some(ControllerError::ZeroViewportSize)
        );
        assert_eq!(
            Controller::new(
                Size {
                    width: 10,
                    height: 10
                },
                Size {
                    width: 11,
                    height: 1
                },
                Config::default()
            )
            .err(),
            Some(ControllerError::ViewportExceedsCanvas)
        );
        assert_eq!(
            Controller::new(
                CANVAS,
                VIEW,
                Config {
                    gain_x: f64::INFINITY,
                    ..Config::default()
                }
            )
            .err(),
            Some(ControllerError::InvalidGain)
        );
        assert_eq!(
            Controller::new(
                CANVAS,
                VIEW,
                Config {
                    gain_y: f64::MAX,
                    ..Config::default()
                }
            )
            .err(),
            Some(ControllerError::InvalidGain)
        );
        assert_eq!(
            Controller::new(
                CANVAS,
                VIEW,
                Config {
                    smoothing: Some(1.1),
                    ..Config::default()
                }
            )
            .err(),
            Some(ControllerError::InvalidSmoothing)
        );
    }

    #[test]
    fn smoothing_eases_toward_target() {
        let mut controller = controller(Config {
            gain_x: 20.0,
            smoothing: Some(0.5),
            ..Config::default()
        });
        controller.update(0, Some(sample(0, 0.0, 0.0)));
        assert_eq!(controller.update(1, Some(sample(1, 10.0, 0.0))).x, 500);
        assert_eq!(controller.update(2, Some(sample(2, 10.0, 0.0))).x, 550);
        assert_eq!(controller.update(3, Some(sample(3, 10.0, 0.0))).x, 575);
    }
}
