//! ZP10D / ZP10S 3-DOF 总线舵机机械臂驱动（`/dev/ttyS2`, 115200 8N1 ASCII 协议）。
//!
//! 铁律：
//! 1. 运动期间严格阻塞等待 `1000 / 1500 / 1000 / 1200 ms`，绝不在舵机运动中途发 `PRAD` 打断它。
//! 2. **统一姿势设计**：待抓/找球姿势 与 持球/找桶/追桶姿势共用同一组 `(servo0_ready, servo1_ready)`，
//!    抓完球一步抬到该姿势，之后找桶/追桶全程不再动大臂小臂；放球时只需张开夹爪，倒车离开即可。

use crate::config;
use crate::hw::serial::SerialPort;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

pub(crate) const ANGLE_MAX: f32 = 270.0;
pub(crate) const PULSE_MIN: i32 = 500;
pub(crate) const PULSE_MAX: i32 = 2500;

pub(crate) const ID2_ANGLE_OPEN: f32 = 140.0;
pub(crate) const ID2_ANGLE_CLOSE: f32 = 40.0;

// 实车统一标定姿势：直接采用原厂高抬持球姿势 (150°, 95°)，
// 抓完球一步抬到此高度，找桶/追桶全程不动大臂小臂，到桶口高度足够直接松爪落桶！
pub(crate) const SERVO0_READY: f32 = 150.0;
pub(crate) const SERVO1_READY: f32 = 95.0;
pub(crate) const SERVO0_GRAB: f32 = 235.0;
pub(crate) const SERVO1_GRAB: f32 = 85.0;

// 100% 保持原厂舵机运动与稳定等待时序
pub(crate) const GRAB_MOVE_TIME_MS: u64 = 1000;
pub(crate) const GRAB_SETTLE_PRE_CLOSE_MS: u64 = 1500;
pub(crate) const GRAB_SETTLE_CLOSE_MS: u64 = 1000;
pub(crate) const GRAB_SETTLE_LIFT_MS: u64 = 1200;

pub(crate) const GRAB_VERIFY: bool = true;
pub(crate) const GRAB_CLOSE_TOLERANCE_DEG: f32 = 15.0;

const CLAW_SERVO_ID: i32 = 2;
const READ_POSITION_TIMEOUT_MS: u64 = 200;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrabVerdict {
    /// 夹住了：抬臂到位后夹爪仍被球顶在闭合线之上。
    Held { pulse: i32 },
    /// 空爪：夹爪已合到闭合目标角附近，球不在爪里。
    Missed { pulse: i32 },
    /// 读不到回包：保守按持球处理。
    Unknown,
}

pub struct Arm {
    port: Option<SerialPort>,
}

impl Arm {
    pub fn open(device: &str, baudrate: i32) -> io::Result<Self> {
        crate::hw::pinmux::configure_for_device(device);
        Ok(Self {
            port: Some(SerialPort::open(device, baudrate, false)?),
        })
    }

    #[cfg(test)]
    pub fn mock() -> Self {
        Self { port: None }
    }

    /// 发送单舵机目标角度与运动时长：`#{id:03}P{pulse:04}T{time_ms}!`
    pub fn set_angle(&mut self, servo_id: i32, angle: f32, time_ms: i32) {
        let pulse = angle_to_pulse(angle);
        self.send_command(&format!("#{servo_id:03}P{pulse:04}T{time_ms}!"));
    }

    /// 一步到位抓球并直接抬回统一持球/待抓位（`servo0_ready, servo1_ready`），最后读一次 `PRAD` 判持球。
    pub fn grab_to_carry(&mut self) -> GrabVerdict {
        let a = config::get().arm;
        let move_ms = a.grab_move_time_ms as i32;

        // 第 1 步：下探到最低点并张爪
        self.set_angle(0, a.servo0_grab, move_ms);
        self.set_angle(1, a.servo1_grab, move_ms);
        self.set_angle(2, a.id2_angle_open, move_ms);
        sleep_ms(a.grab_settle_pre_close_ms);

        // 第 2 步：闭合夹爪兜住网球
        self.set_angle(2, a.id2_angle_close, move_ms);
        sleep_ms(a.grab_settle_close_ms);

        // 第 3 步：直接抬回统一持球/待抓高位（之后找桶/追桶不再动大臂小臂）
        self.set_angle(0, a.servo0_ready, move_ms);
        self.set_angle(1, a.servo1_ready, move_ms);
        sleep_ms(a.grab_settle_lift_ms);

        // 第 4 步：抬完后读一次 #002PRAD! 判定球是否仍在爪中
        self.claw_verdict()
    }

    /// 只张开夹爪（用于到桶边松爪放球，或空爪后重新张爪；大臂小臂保持在统一高位不动）。
    pub fn open_claw(&mut self) {
        let a = config::get().arm;
        self.set_angle(2, a.id2_angle_open, a.grab_move_time_ms as i32);
    }

    /// 回到统一待抓张爪姿势（开机初始化、放球倒退离开后调用）。
    pub fn ready_pose(&mut self) {
        let a = config::get().arm;
        let move_ms = a.grab_move_time_ms as i32;
        self.set_angle(0, a.servo0_ready, move_ms);
        self.set_angle(1, a.servo1_ready, move_ms);
        self.set_angle(2, a.id2_angle_open, move_ms);
    }

    /// 直接发送任意 3 轴角度（供 `armtest` 调试子命令使用）。
    pub fn set_pose_raw(&mut self, servo0: f32, servo1: f32, servo2: f32, time_ms: i32) {
        self.set_angle(0, servo0, time_ms);
        self.set_angle(1, servo1, time_ms);
        self.set_angle(2, servo2, time_ms);
    }

    pub fn read_pulse(&mut self, servo_id: i32) -> Option<i32> {
        let a = config::get().arm;
        if !a.grab_verify {
            return None;
        }
        let port = self.port.as_mut()?;
        port.flush();
        let command = format!("#{servo_id:03}PRAD!");
        if let Err(err) = port.write_all_drain(command.as_bytes()) {
            eprintln!("[arm] read position failed: {err}");
            return None;
        }

        let deadline = Instant::now() + Duration::from_millis(READ_POSITION_TIMEOUT_MS);
        let mut reply = String::new();
        while reply.len() < 31 {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            match port.read_byte(remaining) {
                Ok(Some(byte)) => {
                    reply.push(byte as char);
                    if byte == b'!' {
                        break;
                    }
                }
                Ok(None) => break,
                Err(err) => {
                    eprintln!("[arm] read position failed: {err}");
                    break;
                }
            }
        }
        parse_position_reply(&reply, servo_id, a.pulse_min, a.pulse_max)
    }

    fn claw_verdict(&mut self) -> GrabVerdict {
        let a = config::get().arm;
        let verdict = claw_verdict_from_pulse(self.read_pulse(CLAW_SERVO_ID), &a);
        match verdict {
            GrabVerdict::Held { pulse } => eprintln!(
                "[arm] claw blocked at {:.0}deg (pulse {pulse}, close {:.0}deg) -> HELD",
                pulse_to_angle(pulse, a.pulse_min, a.pulse_max, a.angle_max),
                a.id2_angle_close
            ),
            GrabVerdict::Missed { pulse } => eprintln!(
                "[arm] claw closed to {:.0}deg (pulse {pulse}, close {:.0}deg) -> EMPTY",
                pulse_to_angle(pulse, a.pulse_min, a.pulse_max, a.angle_max),
                a.id2_angle_close
            ),
            GrabVerdict::Unknown => {
                eprintln!("[arm] claw position unreadable -> assuming HELD")
            }
        }
        verdict
    }

    fn send_command(&mut self, command: &str) {
        let Some(port) = &mut self.port else {
            return;
        };
        if let Err(err) = port.write_all_drain(command.as_bytes()) {
            eprintln!("[arm] write failed: {err}");
        }
    }
}

pub fn angle_to_pulse(angle: f32) -> i32 {
    let a = config::get().arm;
    angle_to_pulse_cfg(angle, a.angle_max, a.pulse_min, a.pulse_max)
}

pub fn angle_to_pulse_cfg(angle: f32, angle_max: f32, pulse_min: i32, pulse_max: i32) -> i32 {
    let span = (pulse_max - pulse_min).max(1) as f32;
    let clamped = angle.clamp(0.0, angle_max);
    ((pulse_min as f32 + (clamped / angle_max) * span).round() as i32).clamp(pulse_min, pulse_max)
}

pub fn pulse_to_angle(pulse: i32, pulse_min: i32, pulse_max: i32, angle_max: f32) -> f32 {
    let span = (pulse_max - pulse_min).max(1) as f32;
    ((pulse - pulse_min) as f32 / span) * angle_max
}

pub fn parse_position_reply(
    reply: &str,
    servo_id: i32,
    pulse_min: i32,
    pulse_max: i32,
) -> Option<i32> {
    let rest = reply.trim().strip_prefix('#')?;
    if rest.get(0..3)?.parse::<i32>().ok()? != servo_id {
        return None;
    }
    let tail = rest.get(3..)?.strip_prefix('P')?;
    let digits: String = tail.chars().take_while(|c| c.is_ascii_digit()).collect();
    let pulse = digits.parse::<i32>().ok()?;
    (pulse_min..=pulse_max).contains(&pulse).then_some(pulse)
}

pub fn claw_verdict_from_pulse(read: Option<i32>, cfg: &config::ArmConfig) -> GrabVerdict {
    let Some(pulse) = read else {
        return GrabVerdict::Unknown;
    };
    let angle = pulse_to_angle(pulse, cfg.pulse_min, cfg.pulse_max, cfg.angle_max);
    if angle <= cfg.id2_angle_close + cfg.grab_close_tolerance_deg {
        GrabVerdict::Missed { pulse }
    } else {
        GrabVerdict::Held { pulse }
    }
}

fn sleep_ms(ms: u64) {
    thread::sleep(Duration::from_millis(ms));
}

#[cfg(test)]
mod tests {
    use super::{
        angle_to_pulse_cfg, claw_verdict_from_pulse, parse_position_reply, pulse_to_angle,
        GrabVerdict,
    };
    use crate::config::ArmConfig;

    #[test]
    fn angle_pulse_roundtrip() {
        assert_eq!(angle_to_pulse_cfg(0.0, 270.0, 500, 2500), 500);
        assert_eq!(angle_to_pulse_cfg(135.0, 270.0, 500, 2500), 1500);
        assert_eq!(angle_to_pulse_cfg(270.0, 270.0, 500, 2500), 2500);
        let p = angle_to_pulse_cfg(66.0, 270.0, 500, 2500);
        assert!((pulse_to_angle(p, 500, 2500, 270.0) - 66.0).abs() < 0.5);
    }

    #[test]
    fn parses_valid_prad_replies_only() {
        assert_eq!(parse_position_reply("#002P1500!", 2, 500, 2500), Some(1500));
        assert_eq!(
            parse_position_reply("#002P990!\r\n", 2, 500, 2500),
            Some(990)
        );
        assert_eq!(parse_position_reply("#002P!", 2, 500, 2500), None);
        assert_eq!(parse_position_reply("#001P1500!", 2, 500, 2500), None);
        assert_eq!(parse_position_reply("#002P9999!", 2, 500, 2500), None);
    }

    #[test]
    fn claw_verdict_distinguishes_held_and_empty() {
        let cfg = ArmConfig::default();
        assert_eq!(claw_verdict_from_pulse(None, &cfg), GrabVerdict::Unknown);
        // 45deg <= 40 + 15 -> Missed
        assert!(matches!(
            claw_verdict_from_pulse(Some(833), &cfg),
            GrabVerdict::Missed { .. }
        ));
        // 66deg > 55 -> Held
        assert!(matches!(
            claw_verdict_from_pulse(Some(989), &cfg),
            GrabVerdict::Held { .. }
        ));
    }
}
