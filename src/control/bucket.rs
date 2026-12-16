//! 抓完球后的纯红桶追踪与放球状态机（全程只动轮子，不动大臂/小臂！）：
//!
//! 1. `Search`：抓完球直接原地慢转找红桶（**不在抓球点倒退**），超过 `find_flip_ms` 自动换向防死转；
//! 2. `Approach`：连续看到红桶确认后，比例差速高速冲向红桶，近桶减速刹停；
//! 3. `Braking`：到桶跟前刹停稳住；
//! 4. `Releasing`：只张开夹爪（`arm.open_claw()`），等球干净落桶后倒退离开桶沿，直接回到找球。

use crate::config;
use crate::hw::arm::Arm;
use crate::hw::motor::Motor;
use crate::vision::TargetBlob;
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BucketOutcome {
    Busy,
    /// 放球并退开归位完成，主循环回到 `SearchBall` 找下一颗球。
    Finished,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BucketPhase {
    Idle,
    Search {
        dir: i32,
        flip_at: Instant,
    },
    Approach {
        last_dir: i32,
    },
    Braking {
        until: Instant,
    },
    Releasing {
        until: Instant,
    },
}

#[derive(Clone, Copy, Debug)]
pub struct BucketMachine {
    phase: BucketPhase,
    confirm_first: Option<Instant>,
    confirm_last: Option<Instant>,
    confirm_hits: i32,
    lost_since: Option<Instant>,
    last_seen_dir: i32,
}

impl Default for BucketMachine {
    fn default() -> Self {
        Self {
            phase: BucketPhase::Idle,
            confirm_first: None,
            confirm_last: None,
            confirm_hits: 0,
            lost_since: None,
            last_seen_dir: 1,
        }
    }
}

impl BucketMachine {
    pub fn is_active(&self) -> bool {
        !matches!(self.phase, BucketPhase::Idle)
    }

    pub fn phase_name(&self) -> &'static str {
        match self.phase {
            BucketPhase::Idle => "Idle",
            BucketPhase::Search { .. } => "SearchBucket",
            BucketPhase::Approach { .. } => "ChaseBucket",
            BucketPhase::Braking { .. } => "Braking",
            BucketPhase::Releasing { .. } => "DropBall",
        }
    }

    /// 抓到球后直接进入原地转圈找红桶（**不在抓球点倒退**，机械臂保持统一持球高位不动）。
    pub fn start(&mut self, now: Instant) {
        let cfg = config::get();
        let dir = if self.last_seen_dir == 0 {
            1
        } else {
            self.last_seen_dir
        };
        self.confirm_first = None;
        self.confirm_last = None;
        self.confirm_hits = 0;
        self.lost_since = None;
        self.phase = BucketPhase::Search {
            dir,
            flip_at: now + Duration::from_millis(cfg.bucket.find_flip_ms.max(1000)),
        };
    }

    /// 推进一帧红桶状态机（只在需要放球和退开归位时操作 `arm`，找桶/追桶全程绝不碰 `arm`）。
    pub fn step(
        &mut self,
        blob: Option<TargetBlob>,
        image_w: i32,
        motor: &mut Motor,
        arm: &mut Arm,
        now: Instant,
    ) -> BucketOutcome {
        let cfg = config::get();
        let bcfg = cfg.bucket;

        match self.phase {
            BucketPhase::Idle => BucketOutcome::Finished,

            BucketPhase::Search { dir, flip_at } => {
                if let Some(b) = blob {
                    if b.cx != image_w / 2 {
                        self.last_seen_dir = if b.cx > image_w / 2 { 1 } else { -1 };
                    }
                    // 一看到红桶立刻刹停，允许刹车期间 100ms 模糊间隙，满 2 帧且 >= 60ms 立刻锁定追桶
                    motor.brake();
                    self.confirm_hits += 1;
                    self.confirm_last = Some(now);
                    let first = *self.confirm_first.get_or_insert(now);
                    if self.confirm_hits >= 2 && now.duration_since(first) >= Duration::from_millis(60) {
                        eprintln!(
                            "[bucket] confirmed (area={:.3} cx={}), approaching",
                            b.area_ratio, b.cx
                        );
                        self.confirm_first = None;
                        self.confirm_last = None;
                        self.confirm_hits = 0;
                        self.lost_since = None;
                        self.phase = BucketPhase::Approach {
                            last_dir: self.last_seen_dir,
                        };
                    }
                    return BucketOutcome::Busy;
                }

                // 刹停确认期间允许最多 100ms 运动模糊间隙，超时才清空并继续转圈
                let still_braking = self
                    .confirm_last
                    .is_some_and(|t| now.duration_since(t) < Duration::from_millis(100));
                if still_braking {
                    motor.brake();
                    return BucketOutcome::Busy;
                }
                self.confirm_first = None;
                self.confirm_last = None;
                self.confirm_hits = 0;

                let (eff_dir, next_flip) = if now >= flip_at {
                    let flipped = -dir;
                    eprintln!("[bucket] search flip direction -> {flipped}");
                    (
                        flipped,
                        now + Duration::from_millis(bcfg.find_flip_ms.max(1000)),
                    )
                } else {
                    (dir, flip_at)
                };
                self.phase = BucketPhase::Search {
                    dir: eff_dir,
                    flip_at: next_flip,
                };

                // 平稳慢转：dir > 0 右转 (+s, -s)，dir < 0 左转 (-s, +s)
                let polarity = if cfg.chassis.turn_reverse { -1 } else { 1 };
                let s = cfg.chassis.bucket_search_speed * eff_dir * polarity;
                motor.drive(s, -s);
                BucketOutcome::Busy
            }

            BucketPhase::Approach { mut last_dir } => {
                let Some(b) = blob else {
                    let since = *self.lost_since.get_or_insert(now);
                    if now.duration_since(since) >= Duration::from_millis(400) {
                        eprintln!("[bucket] lost during approach -> back to SearchBucket");
                        motor.standby();
                        self.lost_since = None;
                        self.phase = BucketPhase::Search {
                            dir: if last_dir == 0 { 1 } else { last_dir },
                            flip_at: now + Duration::from_millis(bcfg.find_flip_ms.max(1000)),
                        };
                    } else {
                        motor.standby();
                    }
                    return BucketOutcome::Busy;
                };
                self.lost_since = None;

                let off = b.cx - image_w / 2;
                if off != 0 {
                    last_dir = if off > 0 { 1 } else { -1 };
                    self.last_seen_dir = last_dir;
                }

                // 必须既足够近（area >= area_deposit）又基本居中对准桶口（|off| <= deposit_center_margin）才刹停松爪！
                // 桶还在画面一侧时绝不提前松手，继续转向居中推进直到爪子伸到桶口正上方。
                let centered_for_drop = off.abs() <= bcfg.deposit_center_margin;
                if b.area_ratio >= bcfg.area_deposit && centered_for_drop {
                    eprintln!(
                        "[bucket] arrived & aligned (area={:.3} >= {:.2}, off={}), braking to drop",
                        b.area_ratio, bcfg.area_deposit, off
                    );
                    motor.brake();
                    self.phase = BucketPhase::Braking {
                        until: now + Duration::from_millis(bcfg.brake_ms),
                    };
                    return BucketOutcome::Busy;
                }

                let (left, right) = approach_wheels(b.area_ratio, off, image_w);
                motor.drive(left, right);
                self.phase = BucketPhase::Approach { last_dir };
                BucketOutcome::Busy
            }

            BucketPhase::Braking { until } => {
                motor.brake();
                if now < until {
                    return BucketOutcome::Busy;
                }
                // 只张开夹爪放球，大臂小臂始终保持统一高位不动！
                eprintln!("[bucket] opening claw to drop ball");
                arm.open_claw();
                self.phase = BucketPhase::Releasing {
                    until: now + Duration::from_millis(bcfg.deposit_ms),
                };
                BucketOutcome::Busy
            }

            BucketPhase::Releasing { until } => {
                motor.brake();
                if now < until {
                    return BucketOutcome::Busy;
                }
                // 放完球后在桶旁边倒退离开（臂本来就在统一待抓张爪高位，无需重复发 ready_pose 和空等）
                let back_ms = bcfg.deposit_backoff_ms;
                if back_ms > 0 {
                    let spd = -cfg.chassis.backward_speed;
                    eprintln!("[bucket] ball dropped, backing off {back_ms}ms from bucket");
                    motor.drive_for(spd, spd, back_ms);
                    motor.brake();
                }
                eprintln!("[bucket] deposit complete -> back to SearchBall");
                self.phase = BucketPhase::Idle;
                BucketOutcome::Finished
            }
        }
    }
}

/// 追红桶两轮速度：比例转向 + 中心死区 + 两级速度（近桶自动减速防撞桶）。
pub fn approach_wheels(area_ratio: f32, off: i32, image_w: i32) -> (i32, i32) {
    let cfg = config::get();
    let bcfg = cfg.bucket;
    let half_w = (image_w / 2).max(1);
    let bias = if off.abs() <= bcfg.center_dead_zone {
        0
    } else {
        (bcfg.k_turn * off as f32 / half_w as f32) as i32
    };
    let polarity = if cfg.chassis.turn_reverse { -1 } else { 1 };
    // 已经够近（>= area_deposit）但还没对准桶口中心时，停止前进只原地微调对准，防止撞桶或把球扔在桶边。
    if area_ratio >= bcfg.area_deposit {
        if bias == 0 {
            return (0, 0);
        }
        let dir = if bias > 0 { 1 } else { -1 };
        let mag = bias.abs().clamp(24, 28);
        let align_turn = dir * mag * polarity;
        return (align_turn, -align_turn);
    }
    let bias = bias.clamp(-bcfg.max_bias, bcfg.max_bias) * polarity;
    let spd = if area_ratio >= bcfg.area_brake {
        bcfg.brake_speed
    } else {
        bcfg.approach_speed
    };
    ((spd + bias).clamp(-100, 100), (spd - bias).clamp(-100, 100))
}

#[cfg(test)]
mod tests {
    use super::{BucketMachine, BucketOutcome, approach_wheels};
    use crate::hw::arm::Arm;
    use crate::hw::motor::Motor;
    use crate::vision::TargetBlob;
    use std::time::{Duration, Instant};

    fn blob(cx: i32, area_ratio: f32) -> TargetBlob {
        TargetBlob {
            x: cx - 50,
            y: 100,
            w: 100,
            h: 100,
            cx,
            cy: 150,
            area_ratio,
            fill_ratio: 0.7,
            aspect: 1.0,
        }
    }

    #[test]
    fn bucket_starts_directly_in_search_without_backoff_and_completes_drop() {
        let mut bm = BucketMachine::default();
        let mut motor = Motor::mock();
        let mut arm = Arm::mock();
        let t0 = Instant::now();

        bm.start(t0);
        assert_eq!(bm.phase_name(), "SearchBucket");

        // 持续看到红桶满 150ms -> 直接进入 Approach
        let mut t = t0;
        for _ in 0..3 {
            assert_eq!(
                bm.step(Some(blob(340, 0.25)), 640, &mut motor, &mut arm, t),
                BucketOutcome::Busy
            );
            t += Duration::from_millis(80);
        }
        assert_eq!(bm.phase_name(), "ChaseBucket");

        // 追到 area >= area_deposit -> Braking -> Releasing -> Backoff -> Homing -> Finished
        let mut now = t;
        for _ in 0..40 {
            now += Duration::from_millis(100);
            if bm.step(Some(blob(320, 0.92)), 640, &mut motor, &mut arm, now) == BucketOutcome::Finished {
                return;
            }
        }
        panic!("放球流程应在有限时间内完成并回到找球");
    }

    #[test]
    fn bucket_approach_steers_proportionally() {
        let (l_left, r_left) = approach_wheels(0.20, -120, 640);
        assert!(l_left < r_left, "桶在左侧时左轮慢于右轮(左转)");
        let (l_right, r_right) = approach_wheels(0.20, 120, 640);
        assert!(l_right > r_right, "桶在右侧时右轮慢于左轮(右转)");
    }
}
