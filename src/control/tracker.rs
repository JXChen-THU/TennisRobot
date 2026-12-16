//! 基于 6cm 网球针孔测距的高速直线追球控制器：
//! - **大角度直线走廊 + 两段柔和原地对准**：
//!   直线行驶时双轮严格同速 `(v, v)`，绝不左右晃；球偏出 `±align_enter_px (130px)` 才停下原地转向，
//!   接近中心（`±80px` 内）自动减速柔和收口，拉回 `±align_exit_px (55px)` 内立刻切回纯直线，彻底消除左右乒乓甩。
//! - **远/中距高速常数 + 近距连续减速曲线**：
//!   `z >= z_mid_cm (40cm)` 保持高速常数 `chase_speed_far (85)`；
//!   `z_grab_cm (16cm) ~ z_mid_cm (40cm)` 支持 **反比例 (`inverse`)** 与 **一次函数 (`linear`)** 两种曲线一键切换，
//!   平滑降到 `chase_speed_near (22)` 轻滑入爪，绝不冲过头撞球。

use crate::config::{self, NearSpeedMode};
use crate::hw::motor::Motor;
use std::time::{Duration, Instant};

const CRAWL_MAX_Z_CM: f32 = 26.0;
const CRAWL_PROGRESS_CM: f32 = 0.4;
const CRAWL_STABLE_CX_PX: i32 = 7;

/// 由网球外接框宽高 `(w, h)` 与真实直径 `D = 6.0 cm` 通过针孔模型估算到球距离（cm）：
/// `z_cm = (camera_focal_px * ball_diameter_cm) / sqrt(w * h)`。
pub fn estimate_distance_cm(w: f32, h: f32) -> f32 {
    let c = config::get().chassis;
    let d_px = (w.max(1.0) * h.max(1.0)).sqrt();
    (c.camera_focal_px * c.ball_diameter_cm) / d_px
}

/// 根据估算距离 `z_cm` 计算前进速度（远/中距高速常数，近距按 `inverse` 或 `linear` 平滑减速）。
pub fn speed_for_distance(z_cm: f32) -> i32 {
    speed_for_distance_with(z_cm, config::get())
}

pub fn speed_for_distance_with(z_cm: f32, cfg: &config::Config) -> i32 {
    let c = cfg.chassis;
    let z_grab = cfg.grab.z_grab_cm.max(1.0);
    let z_mid = c.z_mid_cm.max(z_grab + 1.0);
    let v_min = c.chase_speed_near;
    let v_mid = c.chase_speed_mid.max(v_min);
    let v_far = c.chase_speed_far.max(v_mid);

    if z_cm >= z_mid {
        return v_far;
    }
    if z_cm <= z_grab {
        return v_min;
    }

    let t = ((z_cm - z_grab) / (z_mid - z_grab)).clamp(0.0, 1.0);
    let frac = match c.near_speed_mode {
        NearSpeedMode::Linear => t,
        NearSpeedMode::Inverse => {
            let k = c.inverse_curve_k.max(0.05);
            (t / (t + k)) * (1.0 + k)
        }
    };
    (v_min as f32 + (v_mid - v_min) as f32 * frac)
        .round()
        .clamp(v_min as f32, v_far as f32) as i32
}

/// 近距离防卡死持续微挪状态（保持 `Copy`）。
#[derive(Clone, Copy, Debug, Default)]
pub struct CrawlState {
    frames: i32,
    ref_z_cm: f32,
    ref_cx: i32,
    until: Option<Instant>,
}

impl CrawlState {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn step(
        &mut self,
        centered: bool,
        offset: i32,
        z_cm: f32,
        engaged: bool,
        aligning: bool,
        cfg: &config::Config,
        now: Instant,
    ) -> bool {
        let c = cfg.chassis;
        if c.crawl_speed <= 0
            || c.crawl_after_frames <= 0
            || c.crawl_ms == 0
            || !centered
            || engaged
            || aligning
            || z_cm > CRAWL_MAX_Z_CM
            || z_cm <= cfg.grab.z_grab_cm
        {
            self.reset();
            return false;
        }

        if let Some(until) = self.until {
            if now < until {
                self.frames = 0;
                self.ref_z_cm = z_cm;
                self.ref_cx = offset;
                return true;
            }
            self.until = None;
        }

        if self.ref_z_cm <= 0.0
            || self.ref_z_cm - z_cm >= CRAWL_PROGRESS_CM
            || (offset - self.ref_cx).abs() > CRAWL_STABLE_CX_PX
        {
            self.frames = 0;
            self.ref_z_cm = z_cm;
            self.ref_cx = offset;
            return false;
        }

        self.frames += 1;
        if self.frames >= c.crawl_after_frames {
            self.frames = 0;
            self.ref_z_cm = z_cm;
            self.ref_cx = offset;
            self.until = Some(now + Duration::from_millis(c.crawl_ms));
            return true;
        }
        false
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ChaseController {
    /// 当前是否处于“停下原地转对准中心”状态（滞回防抖，消除直线左右晃）。
    aligning: bool,
    pub crawl: CrawlState,
    pub last_cmd: (i32, i32),
}

impl ChaseController {
    pub fn reset(&mut self) {
        self.aligning = false;
        self.crawl.reset();
        self.last_cmd = (0, 0);
    }

    pub fn is_aligning(&self) -> bool {
        self.aligning
    }

    /// 执行一帧“纯直线 + 偏离停下原地对准 + 6cm 测距连续减速”追球控制，返回 `(left, right)`。
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        offset: i32,
        image_w: i32,
        raw_z_cm: f32,
        ema_z_cm: f32,
        engaged: bool,
        motor: &mut Motor,
        now: Instant,
    ) -> (i32, i32) {
        let cfg = config::get();
        let c = cfg.chassis;
        let scale = image_w as f32 / c.reference_frame_width.max(1.0);
        let enter_px = ((c.align_enter_px as f32) * scale).round().max(1.0) as i32;
        let exit_px = ((c.align_exit_px as f32) * scale).round().max(1.0) as i32;

        // 滞回切换：偏出 ±130px 才停下原地对准，拉回 ±55px 内即恢复纯直线奔跑（中间留出 75px 纯直线防震荡走廊）
        if !self.aligning && offset.abs() > enter_px {
            self.aligning = true;
            self.crawl.reset();
        } else if self.aligning && offset.abs() <= exit_px {
            self.aligning = false;
        }

        let (left, right) = if self.aligning {
            let dir = if offset >= 0 { 1 } else { -1 };
            let polarity = if c.turn_reverse { -1 } else { 1 };
            // 两段柔和原地对准：接近中心（exit_px + 25px，默认 80px）自动减速，避免旋转惯性甩过头
            let slow_band = ((c.align_exit_px as f32 + 25.0) * scale).round() as i32;
            let turn_mag = if offset.abs() <= slow_band {
                (c.align_turn_speed - 8).max(24)
            } else {
                c.align_turn_speed.max(24)
            };
            let turn = turn_mag * dir * polarity;
            self.crawl.reset();
            (turn, -turn)
        } else {
            let base_v = if engaged {
                0
            } else {
                speed_for_distance(ema_z_cm)
            };
            let crawl_active = self.crawl.step(
                true,
                offset,
                raw_z_cm,
                engaged,
                self.aligning,
                &cfg,
                now,
            );
            let v = if crawl_active { c.crawl_speed } else { base_v };
            (v, v)
        };

        if left == 0 && right == 0 {
            if engaged {
                motor.brake();
            } else {
                motor.standby();
            }
        } else {
            motor.drive(left, right);
        }
        self.last_cmd = (left, right);
        (left, right)
    }
}

pub fn proximity_center_margin(image_w: i32) -> i32 {
    let c = config::get().chassis;
    ((c.align_enter_px as f32) * image_w as f32 / c.reference_frame_width)
        .round()
        .max(1.0) as i32
}

#[cfg(test)]
mod tests {
    use super::{
        ChaseController, CrawlState, estimate_distance_cm, speed_for_distance_with,
    };
    use crate::config::{self, NearSpeedMode};
    use crate::hw::motor::Motor;
    use std::time::{Duration, Instant};

    #[test]
    fn pinhole_distance_matches_six_cm_ball_geometry() {
        config::init(config::Config::default());
        // d_px = 300 -> z = 800 * 6.0 / 300 = 16.0 cm
        let z = estimate_distance_cm(300.0, 300.0);
        assert!((z - 16.0).abs() < 0.01, "expected 16cm, got {z}");
        // d_px = 120 -> z = 40.0 cm
        let z_mid = estimate_distance_cm(120.0, 120.0);
        assert!((z_mid - 40.0).abs() < 0.01, "expected 40cm, got {z_mid}");
    }

    #[test]
    fn both_linear_and_inverse_curves_decelerate_smoothly_to_grab_distance() {
        let mut cfg = config::Config::default();
        cfg.chassis.z_mid_cm = 40.0;
        cfg.chassis.chase_speed_far = 85;
        cfg.chassis.chase_speed_mid = 58;
        cfg.chassis.chase_speed_near = 22;
        cfg.grab.z_grab_cm = 16.0;

        // 一次函数
        cfg.chassis.near_speed_mode = NearSpeedMode::Linear;
        assert_eq!(speed_for_distance_with(60.0, &cfg), 85);
        assert_eq!(speed_for_distance_with(40.0, &cfg), 85);
        assert_eq!(speed_for_distance_with(39.0, &cfg), 57);
        let v_lin_28 = speed_for_distance_with(28.0, &cfg);
        assert!(v_lin_28 > 22 && v_lin_28 < 58);
        assert_eq!(speed_for_distance_with(16.0, &cfg), 22);

        // 反比例函数：同样单调平滑下降，且比一次函数更早收速
        cfg.chassis.near_speed_mode = NearSpeedMode::Inverse;
        let v_inv_35 = speed_for_distance_with(35.0, &cfg);
        let v_inv_28 = speed_for_distance_with(28.0, &cfg);
        let v_inv_20 = speed_for_distance_with(20.0, &cfg);
        assert!(v_inv_35 > v_inv_28 && v_inv_28 > v_inv_20 && v_inv_20 > 22);
        assert_eq!(speed_for_distance_with(40.0, &cfg), 85);
        assert_eq!(speed_for_distance_with(39.0, &cfg), 58);
        assert_eq!(speed_for_distance_with(16.0, &cfg), 22);
    }

    #[test]
    fn chase_goes_pure_straight_inside_band_and_aligns_in_place_when_drifted() {
        let cfg = config::Config::default();
        config::init(cfg.clone());
        let mut ctrl = ChaseController::default();
        let mut motor = Motor::mock();
        let t0 = Instant::now();

        // 偏移 110px (<= 130px 宽直线走廊)：严格直线，绝不左转右转
        let expected_v = speed_for_distance_with(35.0, &cfg);
        assert_eq!(ctrl.step(110, 640, 35.0, 35.0, false, &mut motor, t0), (expected_v, expected_v));
        assert!(!ctrl.is_aligning());

        // 偏移 150px (> 130px)：切入原地对准，外段使用 align_turn_speed (34)
        let (l, r) = ctrl.step(150, 640, 35.0, 35.0, false, &mut motor, t0);
        assert!(ctrl.is_aligning());
        assert_eq!((l, r), (cfg.chassis.align_turn_speed, -cfg.chassis.align_turn_speed));

        // 转到 70px（<= 80px 减速带，仍 > 55px）：降速柔和收口，不甩过头
        let (l2, r2) = ctrl.step(70, 640, 35.0, 35.0, false, &mut motor, t0);
        assert!(ctrl.is_aligning());
        assert_eq!(l2, -r2);
        assert!(l2.abs() < l.abs());

        // 对准到 <= 55px：切回纯直线全速前进
        let (l3, r3) = ctrl.step(45, 640, 35.0, 35.0, false, &mut motor, t0);
        assert!(!ctrl.is_aligning());
        assert_eq!(l3, r3);
    }

    #[test]
    fn crawl_holds_full_window_and_cancels_in_grab_zone() {
        let cfg = config::get();
        let t0 = Instant::now();
        let mut c = CrawlState::default();
        assert!(!c.step(true, 0, 22.0, false, false, &cfg, t0));
        for i in 1..(cfg.chassis.crawl_after_frames as u64) {
            assert!(!c.step(
                true,
                2,
                22.0,
                false,
                false,
                &cfg,
                t0 + Duration::from_millis(i * 30)
            ));
        }
        let t_fire = t0 + Duration::from_millis(cfg.chassis.crawl_after_frames as u64 * 30);
        assert!(c.step(true, 0, 22.0, false, false, &cfg, t_fire));
        assert!(c.step(
            true,
            0,
            21.8,
            false,
            false,
            &cfg,
            t_fire + Duration::from_millis(50)
        ));
        // 进入抓球区立刻取消
        assert!(!c.step(
            true,
            0,
            cfg.grab.z_grab_cm - 0.5,
            false,
            false,
            &cfg,
            t_fire + Duration::from_millis(80)
        ));
        assert!(c.until.is_none());
    }
}
