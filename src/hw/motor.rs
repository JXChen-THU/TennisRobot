//! ESP32 底盘电机驱动（`/dev/ttyS1`, 115200 8N1 二进制帧协议）。
//!
//! 帧格式：`[0xAA, 0x55, CMD, LEN, PAYLOAD..., CHK]`
//! 校验和：`CHK = CMD ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`

use crate::hw::serial::SerialPort;
use std::io;
use std::thread;
use std::time::Duration;

const FRAME_SOF0: u8 = 0xAA;
const FRAME_SOF1: u8 = 0x55;

const CMD_INIT: u8 = 0x01;
const CMD_CONFIG: u8 = 0x02;
const CMD_SET_SPEED: u8 = 0x10;
const CMD_STOP: u8 = 0x11;
const CMD_BRAKE: u8 = 0x12;
const CMD_RESET: u8 = 0xFF;

const RSP_ACK: u8 = 0x80;

#[derive(Clone, Debug)]
pub struct MotorConfig {
    pub device: String,
    pub speed_scale: i32,
    pub ppr: u16,
    pub pwm_freq: u16,
    pub min_speed: i32,
}

pub struct Motor {
    port: Option<SerialPort>,
    speed_scale: i32,
    min_speed: i32,
}

impl Motor {
    pub fn open(config: &MotorConfig) -> io::Result<Self> {
        crate::hw::pinmux::configure_for_device(&config.device);
        let port = SerialPort::open(&config.device, 115200, true)?;
        thread::sleep(Duration::from_millis(40));
        port.flush();
        let mut motor = Self {
            port: Some(port),
            speed_scale: config.speed_scale,
            min_speed: config.min_speed,
        };
        motor.cmd_init();
        motor.cmd_config(config.ppr, config.pwm_freq);
        Ok(motor)
    }

    #[cfg(test)]
    pub fn mock() -> Self {
        Self {
            port: None,
            speed_scale: 1,
            min_speed: 0,
        }
    }

    /// 差速驱动：`left_speed` / `right_speed` 范围 `[-100, 100]`，正前负后。
    /// 左转 = `(-v, +v)`，右转 = `(+v, -v)`。
    pub fn drive(&mut self, left_speed: i32, right_speed: i32) {
        let left = to_pwm(map_deadzone(left_speed, self.min_speed), self.speed_scale);
        let right = to_pwm(map_deadzone(right_speed, self.min_speed), self.speed_scale);
        self.cmd_set_speed(0, left);
        self.cmd_set_speed(1, right);
    }

    /// 主动刹车（双轮抱死）。
    pub fn brake(&mut self) {
        self.cmd_brake(0);
        self.cmd_brake(1);
    }

    /// 滑行停止（双轮自由停转）。
    pub fn standby(&mut self) {
        self.cmd_stop(0);
        self.cmd_stop(1);
    }

    /// 按墙钟持续发差速速度 `ms` 毫秒（每 50ms 保活重发），到点自动停发。
    pub fn drive_for(&mut self, left: i32, right: i32, ms: u64) {
        let deadline = std::time::Instant::now() + Duration::from_millis(ms);
        loop {
            self.drive(left, right);
            let now = std::time::Instant::now();
            if now >= deadline {
                return;
            }
            thread::sleep((deadline - now).min(Duration::from_millis(50)));
        }
    }

    fn cmd_init(&mut self) {
        self.send_frame(CMD_INIT, &[]);
        match self.recv_frame(Duration::from_millis(120)) {
            Ok(Some((RSP_ACK, _))) => eprintln!("[motor] CMD_INIT ACK ok"),
            Ok(Some((cmd, _))) => eprintln!("[motor] CMD_INIT unexpected reply 0x{cmd:02X}"),
            Ok(None) => eprintln!("[motor] CMD_INIT timeout (no reply)"),
            Err(err) => eprintln!("[motor] CMD_INIT read error: {err}"),
        }
    }

    fn cmd_config(&mut self, ppr: u16, pwm_freq: u16) {
        let payload = [
            (ppr >> 8) as u8,
            ppr as u8,
            (pwm_freq >> 8) as u8,
            pwm_freq as u8,
        ];
        self.send_frame(CMD_CONFIG, &payload);
        let _ = self.recv_frame(Duration::from_millis(80));
    }

    fn cmd_set_speed(&mut self, motor_id: u8, pwm: i16) {
        let raw = pwm as u16;
        self.send_frame(CMD_SET_SPEED, &[motor_id, (raw >> 8) as u8, raw as u8]);
    }

    fn cmd_stop(&mut self, motor_id: u8) {
        self.send_frame(CMD_STOP, &[motor_id]);
    }

    fn cmd_brake(&mut self, motor_id: u8) {
        self.send_frame(CMD_BRAKE, &[motor_id]);
    }

    fn send_frame(&mut self, cmd: u8, payload: &[u8]) {
        if payload.len() > u8::MAX as usize {
            return;
        }
        let len = payload.len() as u8;
        let mut frame = Vec::with_capacity(payload.len() + 5);
        frame.push(FRAME_SOF0);
        frame.push(FRAME_SOF1);
        frame.push(cmd);
        frame.push(len);
        frame.extend_from_slice(payload);
        frame.push(checksum(cmd, len, payload));

        if let Some(port) = &mut self.port {
            if let Err(err) = port.write_all_drain(&frame) {
                eprintln!("[motor] write failed: {err}");
            }
        }
    }

    fn recv_frame(&mut self, timeout: Duration) -> io::Result<Option<(u8, Vec<u8>)>> {
        let Some(port) = &mut self.port else {
            return Ok(None);
        };

        let deadline = std::time::Instant::now() + timeout;
        loop {
            let remaining = deadline.saturating_duration_since(std::time::Instant::now());
            if remaining.is_zero() {
                return Ok(None);
            }
            if port.read_byte(remaining)? != Some(FRAME_SOF0) {
                continue;
            }
            if port.read_byte(Duration::from_millis(50))? != Some(FRAME_SOF1) {
                continue;
            }
            let Some(cmd) = port.read_byte(Duration::from_millis(50))? else {
                return Ok(None);
            };
            let Some(len) = port.read_byte(Duration::from_millis(50))? else {
                return Ok(None);
            };
            let mut payload = vec![0u8; len as usize];
            for byte in &mut payload {
                let Some(value) = port.read_byte(Duration::from_millis(50))? else {
                    return Ok(None);
                };
                *byte = value;
            }
            let Some(chk) = port.read_byte(Duration::from_millis(50))? else {
                return Ok(None);
            };
            if checksum(cmd, len, &payload) == chk {
                return Ok(Some((cmd, payload)));
            }
        }
    }
}

impl Drop for Motor {
    fn drop(&mut self) {
        self.send_frame(CMD_RESET, &[]);
    }
}

pub fn checksum(cmd: u8, len: u8, payload: &[u8]) -> u8 {
    payload.iter().fold(cmd ^ len, |acc, b| acc ^ *b)
}

/// 死区重映射：保证非零逻辑速度映射到 `>= min_speed`，能克服底盘静摩擦。
pub fn map_deadzone(value: i32, min_speed: i32) -> i32 {
    if value == 0 {
        return 0;
    }
    let sign = value.signum();
    let mag = value.abs().min(100);
    let mapped = min_speed + (mag - 1) * (100 - min_speed) / 99;
    sign * mapped.min(100)
}

pub fn to_pwm(speed: i32, scale: i32) -> i16 {
    let clamped = speed.clamp(-100, 100);
    (clamped * scale / 100) as i16
}

#[cfg(test)]
mod tests {
    use super::{checksum, map_deadzone, to_pwm};

    #[test]
    fn checksum_matches_esp32_protocol() {
        assert_eq!(checksum(0x02, 4, &[0x12, 0x48, 0x4E, 0x20]), 0x32);
    }

    #[test]
    fn deadzone_and_pwm_scaling() {
        assert_eq!(map_deadzone(0, 22), 0);
        assert_eq!(map_deadzone(1, 22), 22);
        assert_eq!(map_deadzone(-1, 22), -22);
        assert_eq!(map_deadzone(100, 22), 100);
        assert_eq!(to_pwm(100, 50), 50);
        assert_eq!(to_pwm(-100, 50), -50);
    }
}
