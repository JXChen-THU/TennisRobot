//! 运行时配置（板端默认 `/root/akars.toml`），所有字段省略时回退到内置安全默认值。

use crate::hw::arm::{
    ANGLE_MAX, GRAB_CLOSE_TOLERANCE_DEG, GRAB_MOVE_TIME_MS, GRAB_SETTLE_CLOSE_MS,
    GRAB_SETTLE_LIFT_MS, GRAB_SETTLE_PRE_CLOSE_MS, GRAB_VERIFY, ID2_ANGLE_CLOSE, ID2_ANGLE_OPEN,
    PULSE_MAX, PULSE_MIN, SERVO0_GRAB, SERVO0_READY, SERVO1_GRAB, SERVO1_READY,
};
use crate::vision::{ColorLut, HsvRange, TargetFilter};
use serde::Deserialize;
use std::path::Path;
use std::sync::OnceLock;

pub const DEFAULT_CONFIG_PATH: &str = "/root/akars.toml";

static CONFIG: OnceLock<Config> = OnceLock::new();

pub fn init(cfg: Config) {
    let _ = CONFIG.set(cfg);
}

pub fn get() -> &'static Config {
    CONFIG.get_or_init(Config::default)
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Config {
    pub chassis: ChassisConfig,
    pub ball: TennisBallConfig,
    pub grab: GrabConfig,
    pub bucket: BucketConfig,
    pub arm: ArmConfig,
    pub motor: MotorFileConfig,
}

/// 近距减速曲线类型（由 `[chassis] near_speed_mode` 一键切换对比）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum NearSpeedMode {
    /// 一次函数：`v = v_min + (v_mid - v_min) * t`
    Linear,
    /// 反比例函数：`v = v_min + (v_mid - v_min) * (t / (t + k)) * (1 + k)`（越靠近球压速越细腻，更防顶球）
    #[default]
    Inverse,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct ChassisConfig {
    pub reference_frame_width: f32,
    /// 针孔测距：网球真实直径（cm）与相机等效焦距（px）
    pub ball_diameter_cm: f32,
    pub camera_focal_px: f32,
    /// 直线追球 + 偏离大角度才停下原地转对准（宽进严出滞回区间，彻底消除左右晃）
    pub align_enter_px: i32,
    pub align_exit_px: i32,
    pub align_turn_speed: i32,
    /// 近距减速曲线模式与参数
    pub near_speed_mode: NearSpeedMode,
    pub z_mid_cm: f32,
    pub inverse_curve_k: f32,
    pub chase_speed_far: i32,
    pub chase_speed_mid: i32,
    pub chase_speed_near: i32,
    pub search_speed: i32,
    pub bucket_search_speed: i32,
    /// 空抓后降速找球的转速与持续时间（超时未找到回归正常 `search_speed`）。
    pub missed_search_speed: i32,
    pub missed_slow_search_ms: u64,
    pub backward_speed: i32,
    pub turn_reverse: bool,
    /// 近距离防卡死持续微挪：连续停滞 `crawl_after_frames` 帧后连续前推 `crawl_ms` 毫秒。
    pub crawl_speed: i32,
    pub crawl_after_frames: i32,
    pub crawl_ms: u64,
}

impl Default for ChassisConfig {
    fn default() -> Self {
        Self {
            reference_frame_width: 640.0,
            ball_diameter_cm: 6.0,
            camera_focal_px: 800.0,
            align_enter_px: 130,
            align_exit_px: 55,
            align_turn_speed: 34,
            near_speed_mode: NearSpeedMode::Inverse,
            z_mid_cm: 40.0,
            inverse_curve_k: 0.35,
            chase_speed_far: 85,
            chase_speed_mid: 58,
            chase_speed_near: 22,
            // 找球/找桶统一平稳慢转速度
            search_speed: 36,
            bucket_search_speed: 36,
            missed_search_speed: 26,
            missed_slow_search_ms: 2000,
            backward_speed: 60,
            turn_reverse: false,
            crawl_speed: 44,
            crawl_after_frames: 6,
            crawl_ms: 180,
        }
    }
}

/// 网球纯视觉颜色与形状参数（荧光黄绿 6cm 网球）。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct TennisBallConfig {
    pub hue_min: u16,
    pub hue_max: u16,
    pub min_sat: u8,
    pub min_val: u8,
    pub max_val: u8,
    pub min_area_fullres: i32,
    pub max_area_ratio: f32,
    pub min_aspect: f32,
    pub max_aspect: f32,
    pub min_fill_ratio: f32,
    pub roi_top_ratio: f32,
    pub roi_bottom_ratio: f32,
}

impl Default for TennisBallConfig {
    fn default() -> Self {
        Self {
            // 实拍验证的 v23/v26 灵敏度（6/6 真球全检出）+ 顶边杂物屏蔽
            hue_min: 42,
            hue_max: 92,
            min_sat: 80,
            min_val: 50,
            max_val: 255,
            min_area_fullres: 280,
            max_area_ratio: 0.70,
            min_aspect: 0.55,
            max_aspect: 1.75,
            min_fill_ratio: 0.54,
            roi_top_ratio: 0.0,
            roi_bottom_ratio: 1.0,
        }
    }
}

impl TennisBallConfig {
    pub fn filter(&self) -> TargetFilter {
        TargetFilter {
            hsv: HsvRange {
                hue_min: self.hue_min,
                hue_max: self.hue_max,
                wrap: false,
                min_sat: self.min_sat,
                min_val: self.min_val,
                max_val: self.max_val,
            },
            min_area_fullres: self.min_area_fullres,
            max_area_ratio: self.max_area_ratio,
            min_aspect: self.min_aspect,
            max_aspect: self.max_aspect,
            min_fill_ratio: self.min_fill_ratio,
            roi_top_ratio: self.roi_top_ratio,
            roi_bottom_ratio: self.roi_bottom_ratio,
            // 过滤画面顶边 y<45 且面积 < 8% 的高处背景杂物（近处真球 area>=0.14 不受影响）
            top_clutter_max_area: 0.08,
        }
    }

    pub fn build_lut(&self) -> ColorLut {
        ColorLut::new(self.filter().hsv)
    }
}

/// 抓球触发与保护参数（基于 6cm 网球针孔测距 `z_cm`，无盲转一步抓起）。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct GrabConfig {
    /// 停球下爪距离（cm）：EMA 估算距离 `<= z_grab_cm` 且居中即刹停抓球。
    pub z_grab_cm: f32,
    /// 过近后退距离阈值（cm）：比抓球点更近时先短后退再复判。
    pub z_too_close_cm: f32,
    pub clip_aspect_px: f32,
    pub area_filter_alpha: f32,
    pub grab_confirm_ms: u64,
    pub grab_backoff_ms: u64,
    pub backoff_settle_ms: u64,
    pub grab_backoff_retry_max: u32,
    /// 空抓张爪后短后退时长（ms），退离球身后再进入降速找球。
    pub missed_backoff_ms: u64,
}

impl Default for GrabConfig {
    fn default() -> Self {
        Self {
            z_grab_cm: 16.0,
            z_too_close_cm: 11.5,
            clip_aspect_px: 55.0,
            area_filter_alpha: 0.4,
            grab_confirm_ms: 40,
            grab_backoff_ms: 180,
            backoff_settle_ms: 200,
            grab_backoff_retry_max: 2,
            missed_backoff_ms: 250,
        }
    }
}

/// 红桶纯视觉颜色、形状与追桶放球参数。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct BucketConfig {
    pub chase_bucket: bool,
    // 红色横跨 0°/360° 接缝，窗口比原厂适度放宽以适应室内外光照与阴影
    pub hue_min: u16,
    pub hue_max: u16,
    pub min_sat: u8,
    pub min_val: u8,
    pub max_val: u8,
    pub min_area_fullres: i32,
    pub max_area_ratio: f32,
    pub min_aspect: f32,
    pub max_aspect: f32,
    pub min_fill_ratio: f32,
    pub roi_top_ratio: f32,
    pub roi_bottom_ratio: f32,
    pub k_turn: f32,
    pub max_bias: i32,
    pub center_dead_zone: i32,
    pub approach_speed: i32,
    pub brake_speed: i32,
    pub area_brake: f32,
    pub area_deposit: f32,
    /// 放球前要求红桶中心与画面中心的水平偏差不超过此像素值，防止桶还在边上就提前松爪。
    pub deposit_center_margin: i32,
    pub brake_ms: u64,
    pub deposit_ms: u64,
    pub deposit_backoff_ms: u64,
    /// 找桶单向旋转超时（ms）：超过后翻转搜索方向，避免原地死转。
    pub find_flip_ms: u64,
}

impl Default for BucketConfig {
    fn default() -> Self {
        Self {
            chase_bucket: true,
            // 实拍验证的 v23/v26 红桶灵敏度（4/4 真桶全检出，运动模糊与斜角桶不漏检）
            hue_min: 320,
            hue_max: 16,
            min_sat: 75,
            min_val: 35,
            max_val: 255,
            min_area_fullres: 2000,
            max_area_ratio: 0.95,
            min_aspect: 0.30,
            max_aspect: 3.0,
            min_fill_ratio: 0.35,
            // 屏蔽最顶部 5%（防顶灯/房间顶部红反光干扰）
            roi_top_ratio: 0.05,
            roi_bottom_ratio: 1.0,
            k_turn: 55.0,
            max_bias: 24,
            center_dead_zone: 20,
            approach_speed: 75,
            brake_speed: 44,
            area_brake: 0.38,
            area_deposit: 0.80,
            deposit_center_margin: 100,
            brake_ms: 250,
            deposit_ms: 600,
            deposit_backoff_ms: 600,
            find_flip_ms: 8000,
        }
    }
}

impl BucketConfig {
    pub fn filter(&self) -> TargetFilter {
        TargetFilter {
            hsv: HsvRange {
                hue_min: self.hue_min,
                hue_max: self.hue_max,
                wrap: true,
                min_sat: self.min_sat,
                min_val: self.min_val,
                max_val: self.max_val,
            },
            min_area_fullres: self.min_area_fullres,
            max_area_ratio: self.max_area_ratio,
            min_aspect: self.min_aspect,
            max_aspect: self.max_aspect,
            min_fill_ratio: self.min_fill_ratio,
            roi_top_ratio: self.roi_top_ratio,
            roi_bottom_ratio: self.roi_bottom_ratio,
            top_clutter_max_area: 0.0,
        }
    }

    pub fn build_lut(&self) -> ColorLut {
        ColorLut::new(self.filter().hsv)
    }
}

/// 机械臂参数：统一待抓/持球姿势（`servo0_ready / servo1_ready`）+ 100% 原厂运动时序。
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct ArmConfig {
    pub id2_angle_open: f32,
    pub id2_angle_close: f32,
    pub angle_max: f32,
    pub pulse_min: i32,
    pub pulse_max: i32,
    /// 统一姿势：既是待抓/找球姿势，也是抓完球抬起持球找桶/追桶的姿势！
    pub servo0_ready: f32,
    pub servo1_ready: f32,
    pub servo0_grab: f32,
    pub servo1_grab: f32,
    pub grab_verify: bool,
    pub grab_close_tolerance_deg: f32,
    pub grab_move_time_ms: u64,
    pub grab_settle_pre_close_ms: u64,
    pub grab_settle_close_ms: u64,
    pub grab_settle_lift_ms: u64,
}

impl Default for ArmConfig {
    fn default() -> Self {
        Self {
            id2_angle_open: ID2_ANGLE_OPEN,
            id2_angle_close: ID2_ANGLE_CLOSE,
            angle_max: ANGLE_MAX,
            pulse_min: PULSE_MIN,
            pulse_max: PULSE_MAX,
            servo0_ready: SERVO0_READY,
            servo1_ready: SERVO1_READY,
            servo0_grab: SERVO0_GRAB,
            servo1_grab: SERVO1_GRAB,
            grab_verify: GRAB_VERIFY,
            grab_close_tolerance_deg: GRAB_CLOSE_TOLERANCE_DEG,
            grab_move_time_ms: GRAB_MOVE_TIME_MS,
            grab_settle_pre_close_ms: GRAB_SETTLE_PRE_CLOSE_MS,
            grab_settle_close_ms: GRAB_SETTLE_CLOSE_MS,
            grab_settle_lift_ms: GRAB_SETTLE_LIFT_MS,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct MotorFileConfig {
    pub speed_scale: i32,
    pub min_speed: i32,
    pub ppr: u16,
    pub pwm_freq: u16,
}

impl Default for MotorFileConfig {
    fn default() -> Self {
        Self {
            speed_scale: 50,
            min_speed: 22,
            ppr: 4680,
            pwm_freq: 20000,
        }
    }
}

pub fn load(path: &Path) -> Config {
    match std::fs::read_to_string(path) {
        Ok(text) => match toml::from_str::<Config>(&text) {
            Ok(cfg) => {
                eprintln!("[config] loaded {}", path.display());
                cfg
            }
            Err(err) => {
                eprintln!(
                    "[config] failed to parse {}: {err}; using defaults",
                    path.display()
                );
                Config::default()
            }
        },
        Err(err) => {
            eprintln!(
                "[config] failed to read {}: {err}; using defaults",
                path.display()
            );
            Config::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Config, get};

    #[test]
    fn realcar_akars_toml_parses_and_keeps_factory_arm_invariants() {
        let cfg: Config = toml::from_str(include_str!("../akars.toml"))
            .expect("实车 akars.toml 必须完整解析无错");
        assert!(cfg.chassis.chase_speed_far >= 80);
        assert!(cfg.chassis.search_speed <= 55);
        assert!(cfg.chassis.bucket_search_speed <= 45);
        assert!(cfg.bucket.chase_bucket);
        // 机械臂 100% 原厂安全时序 + 统一待抓/持球姿势
        assert_eq!(cfg.arm.grab_move_time_ms, 1000);
        assert_eq!(cfg.arm.grab_settle_pre_close_ms, 1500);
        assert_eq!(cfg.arm.grab_settle_close_ms, 1000);
        assert_eq!(cfg.arm.grab_settle_lift_ms, 1200);
        assert_eq!(cfg.arm.servo0_ready, 150.0);
        assert_eq!(cfg.arm.servo1_ready, 95.0);
        assert_eq!(cfg.arm.servo0_grab, 235.0);
        assert_eq!(cfg.arm.servo1_grab, 85.0);
        assert_eq!(cfg.arm.id2_angle_open, 140.0);
        assert_eq!(cfg.arm.id2_angle_close, 40.0);
    }

    #[test]
    fn defaults_lock_arm_timings_and_dual_color_windows() {
        let d = Config::default();
        assert_eq!(d.arm.grab_move_time_ms, 1000);
        assert_eq!(d.arm.grab_settle_pre_close_ms, 1500);
        assert_eq!(d.arm.grab_settle_close_ms, 1000);
        assert_eq!(d.arm.grab_settle_lift_ms, 1200);
        assert!(d.ball.hue_min < d.ball.hue_max);
        assert!(d.bucket.hue_min > d.bucket.hue_max); // 红色跨 0/360 接缝
        assert_eq!(get().motor.min_speed, 22);
    }
}
