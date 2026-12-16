//! akars 纯色高速网球拾取与放桶程序入口。
//!
//! 子命令：
//! - `akars`（或 `akars hunt`）：主模式，自动找球 → 追球 → 一步抓球 → 转圈找红桶 → 追桶 → 松爪放球 → 倒退归位
//! - `akars sample [--target ball|bucket] [--frames 30]`：现场 10 秒采样当前画面中心 HSV 分布与检出框
//! - `akars armtest <servo0> <servo1> <servo2> [--time MS]`：单独调 3 个舵机角度
//! - `akars motortest [--speed N]`：架空车轮测试前后刹停

use akars::config::{self, DEFAULT_CONFIG_PATH};
use akars::hw::arm::Arm;
use akars::hw::camera::UsbCamera;
use akars::hw::linux::sync_disk;
use akars::hw::motor::{Motor, MotorConfig};
use akars::robot::{install_signal_handlers, run_hunter};
use akars::vision::{
    VisionScratch, detect_target, sample_center_hsv, write_i422_as_bmp,
};
use std::env;
use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

const CALIBRATE_FLAG_PATH: &str = "/root/CALIBRATE";

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("calib") => run_calib_cli(&args[1..]),
        Some("sample") => run_sample(&args[1..]),
        Some("armtest") => run_armtest(&args[1..]),
        Some("motortest") => run_motortest(&args[1..]),
        Some("hunt") => run_hunt_cli(&args[1..]),
        Some("-h") | Some("--help") => print_usage(),
        _ => run_hunt_cli(&args),
    }
}

fn print_usage() {
    eprintln!(
        "Usage:
  akars [hunt] [--camera DEV] [--motor DEV] [--arm DEV] [--config PATH]
  akars calib [--shots N] [--out-dir DIR] [--camera DEV] [--config PATH]
  akars sample [--target ball|bucket] [--frames N] [--camera DEV] [--config PATH]
  akars armtest <servo0> <servo1> <servo2> [--time MS] [--arm DEV] [--config PATH]
  akars motortest [--speed N] [--motor DEV] [--config PATH]"
    );
}

fn run_hunt_cli(args: &[String]) {
    let mut camera_dev = "/dev/cvi-usb-camera0".to_string();
    let mut motor_dev = "/dev/ttyS1".to_string();
    let mut arm_dev = "/dev/ttyS2".to_string();
    let mut config_path = PathBuf::from(DEFAULT_CONFIG_PATH);

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--camera" if i + 1 < args.len() => {
                camera_dev = args[i + 1].clone();
                i += 2;
            }
            "--motor" if i + 1 < args.len() => {
                motor_dev = args[i + 1].clone();
                i += 2;
            }
            "--arm" if i + 1 < args.len() => {
                arm_dev = args[i + 1].clone();
                i += 2;
            }
            "--config" if i + 1 < args.len() => {
                config_path = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            // 兼容旧 /root/run.sh 传入的 .cvimodel 位置参数与 --frames/--classes/--conf/--iou
            "--frames" | "--classes" | "--conf" | "--iou" if i + 1 < args.len() => {
                i += 2;
            }
            _ => {
                i += 1;
            }
        }
    }

    install_signal_handlers();
    config::init(config::load(&config_path));

    let camera = match UsbCamera::open(&camera_dev) {
        Ok(cam) => {
            let info = cam.info();
            eprintln!(
                "[camera] opened {camera_dev}: {}x{} connected={}",
                info.width, info.height, info.connected
            );
            cam
        }
        Err(err) => {
            eprintln!("[camera] failed to open {camera_dev}: {err}");
            std::process::exit(1);
        }
    };

    // 免串口静音标定开关：只要 /root/CALIBRATE 存在，绝不打开电机/机械臂，静音拍图+HSV落盘！
    if Path::new(CALIBRATE_FLAG_PATH).exists() {
        eprintln!("[calib] {CALIBRATE_FLAG_PATH} detected -> entering silent calibration (motors/arm untouched)");
        run_calib(camera, Path::new("/root"), 12);
        return;
    }

    let mf = config::get().motor;
    let motor = match Motor::open(&MotorConfig {
        device: motor_dev.clone(),
        speed_scale: mf.speed_scale,
        min_speed: mf.min_speed,
        ppr: mf.ppr,
        pwm_freq: mf.pwm_freq,
    }) {
        Ok(m) => m,
        Err(err) => {
            eprintln!("[motor] failed to open {motor_dev}: {err}");
            std::process::exit(1);
        }
    };

    let arm = match Arm::open(&arm_dev, 115200) {
        Ok(a) => a,
        Err(err) => {
            eprintln!("[arm] failed to open {arm_dev}: {err}");
            std::process::exit(1);
        }
    };

    run_hunter(camera, motor, arm);
}

fn run_calib_cli(args: &[String]) {
    let mut shots = 12u32;
    let mut out_dir = PathBuf::from("/root");
    let mut camera_dev = "/dev/cvi-usb-camera0".to_string();
    let mut config_path = PathBuf::from(DEFAULT_CONFIG_PATH);

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--shots" if i + 1 < args.len() => {
                shots = args[i + 1].parse().unwrap_or(12).clamp(1, 30);
                i += 2;
            }
            "--out-dir" if i + 1 < args.len() => {
                out_dir = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "--camera" if i + 1 < args.len() => {
                camera_dev = args[i + 1].clone();
                i += 2;
            }
            "--config" if i + 1 < args.len() => {
                config_path = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            _ => i += 1,
        }
    }

    install_signal_handlers();
    config::init(config::load(&config_path));

    let camera = match UsbCamera::open(&camera_dev) {
        Ok(c) => c,
        Err(err) => {
            eprintln!("[calib] failed to open {camera_dev}: {err}");
            std::process::exit(1);
        }
    };
    run_calib(camera, &out_dir, shots);
}

/// 免串口静音拍图标定：绝不触碰电机与舵机，定时拍 BMP 原图 + 球/桶检出 + 中心 HSV 落盘并 sync。
fn run_calib(mut camera: UsbCamera, out_dir: &Path, shots: u32) {
    let _ = std::fs::create_dir_all(out_dir);
    let log_path = out_dir.join("calib.log");
    let mut log = match OpenOptions::new()
        .create(true)
        .write(true)
        .truncate(true)
        .open(&log_path)
    {
        Ok(f) => Some(f),
        Err(err) => {
            eprintln!("[calib] failed to create {}: {err}", log_path.display());
            None
        }
    };

    let cfg = config::get();
    let ball_lut = cfg.ball.build_lut();
    let ball_filter = cfg.ball.filter();
    let bucket_lut = cfg.bucket.build_lut();
    let bucket_filter = cfg.bucket.filter();
    let mut scratch = VisionScratch::default();

    let header = format!(
        "[calib] start shots={shots} ball(H=[{},{}] S>={} V>={}) bucket(H=[{},{}] S>={} V>={})\n",
        cfg.ball.hue_min,
        cfg.ball.hue_max,
        cfg.ball.min_sat,
        cfg.ball.min_val,
        cfg.bucket.hue_min,
        cfg.bucket.hue_max,
        cfg.bucket.min_sat,
        cfg.bucket.min_val,
    );
    eprint!("{header}");
    if let Some(f) = log.as_mut() {
        let _ = f.write_all(header.as_bytes());
        let _ = f.flush();
    }
    sync_disk();

    // 预热 10 帧等自动曝光与白平衡收敛
    for _ in 0..10 {
        let _ = camera.get_frame_reuse();
        thread::sleep(Duration::from_millis(60));
    }

    for idx in 1..=shots {
        if akars::robot::stop_requested() {
            break;
        }
        let frame = match camera.get_frame_reuse() {
            Ok(f) => f,
            Err(err) => {
                let msg = format!("[calib] shot {idx:02} camera error: {err}\n");
                eprint!("{msg}");
                if let Some(f) = log.as_mut() {
                    let _ = f.write_all(msg.as_bytes());
                    let _ = f.flush();
                }
                sync_disk();
                thread::sleep(Duration::from_millis(500));
                continue;
            }
        };

        let w = frame.width as i32;
        let h = frame.height as i32;
        let ball_blob = detect_target(frame.pixels, w, h, &ball_lut, &ball_filter, &mut scratch);
        let bucket_blob =
            detect_target(frame.pixels, w, h, &bucket_lut, &bucket_filter, &mut scratch);
        let stats = sample_center_hsv(frame.pixels, w, h, 45, 55);

        let bmp_path = out_dir.join(format!("calib_{idx:02}.bmp"));
        let bmp_ok = write_i422_as_bmp(frame.pixels, frame.width as u32, frame.height as u32, &bmp_path)
            .is_ok();

        let line = format!(
            "shot={idx:02} ts={}ms bmp={} center_HSV(H={:.1}[{}/{}/{}] S={}/{}/{} V={}/{}/{} n={}) ball={:?} bucket={:?}\n",
            idx * 2500,
            if bmp_ok { "ok" } else { "err" },
            stats.hue_mean,
            stats.hue_p10,
            stats.hue_p50,
            stats.hue_p90,
            stats.sat_p10,
            stats.sat_p50,
            stats.sat_p90,
            stats.val_p10,
            stats.val_p50,
            stats.val_p90,
            stats.count,
            ball_blob,
            bucket_blob,
        );
        eprint!("{line}");
        if let Some(f) = log.as_mut() {
            let _ = f.write_all(line.as_bytes());
            let _ = f.flush();
        }
        // 每拍完一张立刻 sync 落盘，随时断电都不会丢数据或损坏文件系统
        sync_disk();

        if idx < shots {
            thread::sleep(Duration::from_millis(2500));
        }
    }

    let done = "[calib] done (motors/arm untouched, safe to power off)\n";
    eprint!("{done}");
    if let Some(f) = log.as_mut() {
        let _ = f.write_all(done.as_bytes());
        let _ = f.flush();
    }
    sync_disk();
}

fn run_sample(args: &[String]) {
    let mut target = "ball".to_string();
    let mut frames = 30u32;
    let mut camera_dev = "/dev/cvi-usb-camera0".to_string();
    let mut config_path = PathBuf::from(DEFAULT_CONFIG_PATH);

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--target" if i + 1 < args.len() => {
                target = args[i + 1].clone();
                i += 2;
            }
            "--frames" if i + 1 < args.len() => {
                frames = args[i + 1].parse().unwrap_or(30);
                i += 2;
            }
            "--camera" if i + 1 < args.len() => {
                camera_dev = args[i + 1].clone();
                i += 2;
            }
            "--config" if i + 1 < args.len() => {
                config_path = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            _ => i += 1,
        }
    }

    config::init(config::load(&config_path));
    let mut camera = match UsbCamera::open(&camera_dev) {
        Ok(c) => c,
        Err(err) => {
            eprintln!("[sample] failed to open {camera_dev}: {err}");
            std::process::exit(1);
        }
    };

    // 预热 5 帧让自动曝光/白平衡稳定
    for _ in 0..5 {
        let _ = camera.get_frame_reuse();
    }

    let cfg = config::get();
    let is_bucket = target.eq_ignore_ascii_case("bucket");
    let lut = if is_bucket {
        cfg.bucket.build_lut()
    } else {
        cfg.ball.build_lut()
    };
    let filter = if is_bucket {
        cfg.bucket.filter()
    } else {
        cfg.ball.filter()
    };
    let mut scratch = VisionScratch::default();
    let mut hits = 0u32;

    for idx in 1..=frames {
        let Ok(frame) = camera.get_frame_reuse() else {
            continue;
        };
        let w = frame.width as i32;
        let h = frame.height as i32;
        let blob = detect_target(frame.pixels, w, h, &lut, &filter, &mut scratch);
        if blob.is_some() {
            hits += 1;
        }
        if idx == frames {
            let last_stats = sample_center_hsv(frame.pixels, w, h, 35, 35);
            eprintln!(
                "[sample] target={target} ({w}x{h}) hits={hits}/{frames} last_blob={blob:?}"
            );
            eprintln!(
                "[sample] center HSV (n={}): H mean={:.1}deg p10={} p50={} p90={} | S p10={} p50={} p90={} | V p10={} p50={} p90={}",
                last_stats.count,
                last_stats.hue_mean,
                last_stats.hue_p10,
                last_stats.hue_p50,
                last_stats.hue_p90,
                last_stats.sat_p10,
                last_stats.sat_p50,
                last_stats.sat_p90,
                last_stats.val_p10,
                last_stats.val_p50,
                last_stats.val_p90,
            );
        }
        thread::sleep(Duration::from_millis(20));
    }
}

fn run_armtest(args: &[String]) {
    let mut arm_dev = "/dev/ttyS2".to_string();
    let mut config_path = PathBuf::from(DEFAULT_CONFIG_PATH);
    let mut time_ms = 1000i32;
    let mut angles: Vec<f32> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--arm" if i + 1 < args.len() => {
                arm_dev = args[i + 1].clone();
                i += 2;
            }
            "--config" if i + 1 < args.len() => {
                config_path = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "--time" if i + 1 < args.len() => {
                time_ms = args[i + 1].parse().unwrap_or(1000);
                i += 2;
            }
            other => {
                if let Ok(v) = other.parse::<f32>() {
                    angles.push(v);
                }
                i += 1;
            }
        }
    }
    if angles.len() != 3 {
        eprintln!("Usage: akars armtest <servo0> <servo1> <servo2> [--time MS]");
        std::process::exit(2);
    }

    config::init(config::load(&config_path));
    let mut arm = match Arm::open(&arm_dev, 115200) {
        Ok(a) => a,
        Err(err) => {
            eprintln!("[armtest] failed to open {arm_dev}: {err}");
            std::process::exit(1);
        }
    };
    arm.set_pose_raw(angles[0], angles[1], angles[2], time_ms.clamp(0, 10_000));
    eprintln!(
        "[armtest] sent servo0={:.1} servo1={:.1} servo2={:.1} time_ms={}",
        angles[0],
        angles[1],
        angles[2],
        time_ms.clamp(0, 10_000)
    );
}

fn run_motortest(args: &[String]) {
    let mut motor_dev = "/dev/ttyS1".to_string();
    let mut config_path = PathBuf::from(DEFAULT_CONFIG_PATH);
    let mut speed = 25i32;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--motor" if i + 1 < args.len() => {
                motor_dev = args[i + 1].clone();
                i += 2;
            }
            "--config" if i + 1 < args.len() => {
                config_path = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "--speed" if i + 1 < args.len() => {
                speed = args[i + 1].parse().unwrap_or(25);
                i += 2;
            }
            _ => i += 1,
        }
    }

    config::init(config::load(&config_path));
    let mf = config::get().motor;
    let mut motor = match Motor::open(&MotorConfig {
        device: motor_dev.clone(),
        speed_scale: mf.speed_scale,
        min_speed: mf.min_speed,
        ppr: mf.ppr,
        pwm_freq: mf.pwm_freq,
    }) {
        Ok(m) => m,
        Err(err) => {
            eprintln!("[motortest] failed to open {motor_dev}: {err}");
            std::process::exit(1);
        }
    };

    let speed = speed.clamp(1, 100);
    let phases = [
        ("FORWARD", Duration::from_secs(2)),
        ("BRAKE", Duration::from_secs(1)),
        ("BACKWARD", Duration::from_secs(2)),
        ("STOP", Duration::from_millis(300)),
    ];
    for (label, dur) in phases {
        eprintln!("[motortest] {label} speed={speed} {}ms", dur.as_millis());
        let until = Instant::now() + dur;
        while Instant::now() < until {
            match label {
                "FORWARD" => motor.drive(speed, speed),
                "BRAKE" => motor.brake(),
                "BACKWARD" => motor.drive(-speed, -speed),
                _ => motor.standby(),
            }
            thread::sleep(Duration::from_millis(100));
        }
    }
}
