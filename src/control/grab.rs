//! 基于 6cm 网球针孔测距的抓球门控与一步到位抓球状态机（无盲转，直接刹停抓起并抬回高抬持球位）。

use crate::config;
use crate::hw::arm::{Arm, GrabVerdict};
use crate::hw::motor::Motor;
use std::time::{Duration, Instant};

/// “够近且居中”抓球门控：对估算距离 `z_cm` 做 EMA 滤波 + 滞回防跳档 + 墙钟时间窗确认。
#[derive(Clone, Copy, Debug, Default)]
pub struct GrabGate {
    /// 滤波后的网球估算距离（cm）；`0.0` 表示尚未初始化。
    pub ema_z_cm: f32,
    pub engaged: bool,
    pub since: Option<Instant>,
}

impl GrabGate {
    pub fn observe_distance(&mut self, raw_z_cm: f32, cfg: &config::Config) {
        let alpha = cfg.grab.area_filter_alpha.clamp(0.01, 1.0);
        self.ema_z_cm = if self.ema_z_cm > 0.0 {
            alpha.mul_add(raw_z_cm, (1.0 - alpha) * self.ema_z_cm)
        } else {
            raw_z_cm
        };
    }

    /// 返回 `true` 表示已连续居中且距离 `<= z_grab_cm` 满 `grab_confirm_ms`，立刻刹停下爪。
    pub fn step(&mut self, centered: bool, cfg: &config::Config, now: Instant) -> bool {
        if self.engaged {
            if self.ema_z_cm > cfg.grab.z_grab_cm + 2.5 {
                self.engaged = false;
            }
        } else if self.ema_z_cm > 0.0 && self.ema_z_cm <= cfg.grab.z_grab_cm {
            self.engaged = true;
        }

        if self.engaged && centered {
            let since = *self.since.get_or_insert(now);
            return now.duration_since(since) >= Duration::from_millis(cfg.grab.grab_confirm_ms);
        }
        self.since = None;
        false
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

/// 仅检测刚体球是否被画面底边严重削矮（`w - h > clip_aspect_px`），绝不贴底边误判引发无限倒车。
pub fn ball_bottom_clipped(w: f32, h: f32) -> bool {
    w - h > config::get().grab.clip_aspect_px
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BackoffNext {
    ReBackoff,
    GrabNow,
    Abort,
}

pub fn backoff_next(z_cm: f32, clipped: bool, cfg: &config::Config, retries: u32) -> BackoffNext {
    let too_close = z_cm < cfg.grab.z_too_close_cm || clipped;
    if too_close && retries < cfg.grab.grab_backoff_retry_max {
        BackoffNext::ReBackoff
    } else if too_close {
        BackoffNext::Abort
    } else if z_cm > cfg.grab.z_grab_cm + 15.0 {
        BackoffNext::Abort
    } else {
        BackoffNext::GrabNow
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrabOutcome {
    Busy,
    /// 球已稳稳夹起并抬到高抬持球/待抓高位，可直接转圈找红桶。
    Held,
    /// PRAD 判定空爪：已张爪并短后退脱离球身，主循环应进入 2 秒降速找球。
    EmptyClaw,
    /// 太近后退复判放弃，已恢复待抓位，直接回正常找球。
    Aborted,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Idle,
    Backoff,
    BackoffSettle { until: Instant },
}

#[derive(Clone, Copy, Debug)]
pub struct GrabMachine {
    phase: Phase,
    retries: u32,
    last_clipped: bool,
}

impl Default for GrabMachine {
    fn default() -> Self {
        Self {
            phase: Phase::Idle,
            retries: 0,
            last_clipped: false,
        }
    }
}

impl GrabMachine {
    pub fn is_active(&self) -> bool {
        !matches!(self.phase, Phase::Idle)
    }

    pub fn is_blocking_phase(&self) -> bool {
        matches!(self.phase, Phase::Backoff)
    }

    pub fn reset(&mut self) {
        self.phase = Phase::Idle;
        self.retries = 0;
        self.last_clipped = false;
    }

    pub fn observe_clipped(&mut self, clipped: bool) {
        self.last_clipped = clipped;
    }

    /// 启动抓球流程：若过近（`< z_too_close_cm`）先后退复判，若落在可抓带则立即一步抓球完成。
    pub fn start_and_run_if_ready(
        &mut self,
        ema_z_cm: f32,
        motor: &mut Motor,
        arm: &mut Arm,
    ) -> GrabOutcome {
        let cfg = config::get();
        self.retries = 0;
        self.last_clipped = false;
        if ema_z_cm > 0.0 && ema_z_cm < cfg.grab.z_too_close_cm {
            eprintln!("[grab] too close (z={ema_z_cm:.1}cm), backing off first");
            self.phase = Phase::Backoff;
            self.step(None, motor, arm);
            GrabOutcome::Busy
        } else {
            self.execute_grab(motor, arm)
        }
    }

    /// 推进抓球状态机（无盲转，一步完成下探→闭爪→抬回高抬持球位→PRAD 校验）。
    pub fn step(&mut self, observed_z_cm: Option<f32>, motor: &mut Motor, arm: &mut Arm) -> GrabOutcome {
        let cfg = config::get();
        let now = Instant::now();

        match self.phase {
            Phase::Idle => GrabOutcome::Aborted,

            Phase::Backoff => {
                let spd = -cfg.chassis.backward_speed;
                motor.drive_for(spd, spd, cfg.grab.grab_backoff_ms);
                motor.brake();
                self.phase = Phase::BackoffSettle {
                    until: Instant::now() + Duration::from_millis(cfg.grab.backoff_settle_ms),
                };
                GrabOutcome::Busy
            }

            Phase::BackoffSettle { until } => {
                motor.brake();
                if now < until {
                    return GrabOutcome::Busy;
                }
                let z = observed_z_cm.unwrap_or(999.0);
                match backoff_next(z, self.last_clipped, &cfg, self.retries) {
                    BackoffNext::ReBackoff => {
                        self.retries += 1;
                        eprintln!(
                            "[grab] still too close (z={z:.1}cm clipped={}), retry {}/{}",
                            self.last_clipped, self.retries, cfg.grab.grab_backoff_retry_max
                        );
                        self.phase = Phase::Backoff;
                        self.step(observed_z_cm, motor, arm)
                    }
                    BackoffNext::GrabNow => self.execute_grab(motor, arm),
                    BackoffNext::Abort => {
                        eprintln!(
                            "[grab] backoff aborted (z={z:.1}cm clipped={}), resume search",
                            self.last_clipped
                        );
                        self.reset();
                        GrabOutcome::Aborted
                    }
                }
            }
        }
    }

    /// 一步到位抓球：单动颚夹爪直接下探张爪 → 闭爪 → 抬回高抬持球位 → PRAD 判持球。
    /// 空爪时张爪并短后退 `missed_backoff_ms`，返回 `GrabOutcome::EmptyClaw` 触发 2 秒降速找球。
    fn execute_grab(&mut self, motor: &mut Motor, arm: &mut Arm) -> GrabOutcome {
        let cfg = config::get();
        let verdict = arm.grab_to_carry();
        match verdict {
            GrabVerdict::Held { .. } | GrabVerdict::Unknown => {
                self.reset();
                GrabOutcome::Held
            }
            GrabVerdict::Missed { .. } => {
                eprintln!("[grab] empty claw -> reopen, back off, then slow search");
                arm.open_claw();
                std::thread::sleep(Duration::from_millis(120));
                let back_ms = cfg.grab.missed_backoff_ms;
                if back_ms > 0 {
                    let spd = -cfg.chassis.backward_speed;
                    motor.drive_for(spd, spd, back_ms);
                    motor.brake();
                }
                self.reset();
                GrabOutcome::EmptyClaw
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{BackoffNext, GrabGate, GrabMachine, GrabOutcome, backoff_next, ball_bottom_clipped};
    use crate::config;
    use crate::hw::arm::Arm;
    use crate::hw::motor::Motor;
    use std::time::{Duration, Instant};

    #[test]
    fn grab_gate_engages_by_distance_with_hysteresis_and_fires_after_confirm_ms() {
        let mut cfg = config::Config::default();
        cfg.grab.z_grab_cm = 16.0;
        cfg.grab.grab_confirm_ms = 40;
        let t0 = Instant::now();
        let mut gate = GrabGate::default();

        gate.observe_distance(15.5, &cfg);
        assert!(!gate.step(true, &cfg, t0));
        assert!(gate.engaged);

        // 滞回带内轻微抖动到 17.5cm (<= 18.5) 仍保持 engaged
        gate.observe_distance(17.5, &cfg);
        assert!(!gate.step(true, &cfg, t0 + Duration::from_millis(20)));
        assert!(gate.engaged);

        // 满 40ms 触发抓球
        assert!(gate.step(true, &cfg, t0 + Duration::from_millis(40)));
    }

    #[test]
    fn clipped_only_triggers_on_aspect_squash_not_bottom_touch() {
        assert!(!ball_bottom_clipped(300.0, 300.0));
        assert!(!ball_bottom_clipped(350.0, 300.0));
        assert!(ball_bottom_clipped(395.0, 339.0));
    }

    #[test]
    fn backoff_decision_table() {
        let cfg = config::Config::default();
        assert_eq!(backoff_next(9.5, false, &cfg, 0), BackoffNext::ReBackoff);
        assert_eq!(backoff_next(16.5, false, &cfg, 0), BackoffNext::GrabNow);
        assert_eq!(backoff_next(40.0, false, &cfg, 0), BackoffNext::Abort);
        assert_eq!(
            backoff_next(9.5, false, &cfg, cfg.grab.grab_backoff_retry_max),
            BackoffNext::Abort
        );
    }

    #[test]
    fn grab_in_band_executes_in_one_step_without_blind_turn() {
        let mut m = GrabMachine::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        assert_eq!(m.start_and_run_if_ready(15.8, &mut motor, &mut arm), GrabOutcome::Held);
        assert!(!m.is_active());
    }
}
