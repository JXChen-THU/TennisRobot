//! 整车 6 步主循环：
//! 1. `SearchBall`（原地稳转找黄绿网球，连续看到满 150ms 确认）→
//! 2. `ChaseBall`（平滑连续比例高速冲球，零抖动）→
//! 3. `GrabBall`（无盲转一步抓起并抬到统一持球/待抓高位）→
//! 4. `SearchBucket`（直接原地慢转找红桶，不倒退不动臂）→
//! 5. `ChaseBucket`（高速比例冲向红桶，不动臂）→
//! 6. `DropBall`（只松爪放球 → 在桶旁倒退退开 → 回统一待抓张爪位）→ 回到 1。

use crate::config;
use crate::control::bucket::{BucketMachine, BucketOutcome};
use crate::control::grab::{GrabGate, GrabMachine, GrabOutcome, ball_bottom_clipped};
use crate::control::tracker::{ChaseController, estimate_distance_cm, proximity_center_margin};
use crate::hw::arm::Arm;
use crate::hw::camera::UsbCamera;
use crate::hw::linux::sync_disk;
use crate::hw::motor::Motor;
use crate::vision::{ColorLut, TargetBlob, VisionScratch, detect_target};
use std::fs::OpenOptions;
use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

const FPS_SUMMARY_INTERVAL: u64 = 300;
const LOOP_FRAME_PERIOD: Duration = Duration::from_millis(15); // ~60 FPS 上限：兼顾高速纯视觉，不把内核 USB 驱动打进 EIO 卡死
const SEARCH_CONFIRM_HITS: i32 = 3; // 第 1 帧即刹停不甩过球，连续 3 帧且 >= 90ms 锁定，过滤 1~2 帧闪现噪点
const SEARCH_CONFIRM_DURATION: Duration = Duration::from_millis(90);
const SEARCH_BLUR_GRACE: Duration = Duration::from_millis(100); // 刹停期间允许 100ms 运动模糊不断档
const BALL_FLICKER_HOLD: Duration = Duration::from_millis(120); // 追球短暂闪丢 (<120ms) 保持上一帧指令不急刹，消除顿挫
const BALL_LOST_GRACE: Duration = Duration::from_millis(350);
const BALL_EDGE_MARGIN_PX: i32 = 8;
const RUN_LOG_PATH: &str = "/root/run.log";

fn append_run_log(file: &mut Option<std::fs::File>, msg: &str) {
    eprintln!("{msg}");
    if let Some(f) = file.as_mut() {
        let _ = writeln!(f, "{msg}");
        let _ = f.flush();
    }
}

pub fn install_signal_handlers() {
    unsafe {
        crate::hw::linux::signal(crate::hw::linux::SIGINT, signal_handler);
        crate::hw::linux::signal(crate::hw::linux::SIGTERM, signal_handler);
    }
}

pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::SeqCst)
}

extern "C" fn signal_handler(_: i32) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RobotMode {
    SearchBall {
        dir: i32,
        flip_at: Instant,
        /// 空抓后退后的降速找球截止时刻；超过该时刻自动切回正常 `search_speed`。
        slow_until: Option<Instant>,
    },
    ChaseBall,
}

/// 搜索阶段过滤紧贴左右画面边缘被裁切的杂影，避免车还没转过去就被边缘残影拉偏。
fn is_edge_clipped(b: &TargetBlob, image_w: i32) -> bool {
    b.x < BALL_EDGE_MARGIN_PX || b.x + b.w > image_w - BALL_EDGE_MARGIN_PX
}

pub fn run_hunter(mut camera: UsbCamera, mut motor: Motor, mut arm: Arm) {
    let cfg = config::get();
    let mut run_log = OpenOptions::new()
        .create(true)
        .write(true)
        .truncate(true)
        .open(RUN_LOG_PATH)
        .ok();

    // 启动时各预计算一次 256×256 (U, V) LUT，热循环零堆分配。
    let ball_cfg = cfg.ball;
    let ball_filter = ball_cfg.filter();
    let ball_lut: ColorLut = ball_cfg.build_lut();

    let bucket_cfg = cfg.bucket;
    let bucket_filter = bucket_cfg.filter();
    let bucket_lut: ColorLut = bucket_cfg.build_lut();

    let mut scratch = VisionScratch::default();
    let mut tracker = ChaseController::default();
    let mut gate = GrabGate::default();
    let mut grab = GrabMachine::default();
    let mut bucket = BucketMachine::default();

    // 开机归到统一高抬待抓张爪姿势（抓完球也直接抬到此高度）；仅开机归位等 500ms，不动抓球舵机时序！
    arm.ready_pose();
    thread::sleep(Duration::from_millis(500));

    let flip_ms = cfg.bucket.find_flip_ms.max(1000);
    let mut mode = RobotMode::SearchBall {
        dir: 1,
        flip_at: Instant::now() + Duration::from_millis(flip_ms),
        slow_until: None,
    };
    let mut confirm_first: Option<Instant> = None;
    let mut confirm_last: Option<Instant> = None;
    let mut confirm_hits: i32 = 0;
    let mut lost_since: Option<Instant> = None;
    let mut last_ball_cx: i32 = 320;
    let mut frame_count: u64 = 0;
    let start_all = Instant::now();
    let mut last_heartbeat = start_all;
    let mut last_cmd: (i32, i32) = (0, 0);

    append_run_log(
        &mut run_log,
        &format!(
            "[hunter] started v28: ball H=[{},{}] S>={} V>={} area>={} fill>={}, bucket H=[{},{}] S>={} V>={} area>={} fill>={} align={}/{} curve={:?} z_grab={:.1}cm",
            ball_cfg.hue_min,
            ball_cfg.hue_max,
            ball_cfg.min_sat,
            ball_cfg.min_val,
            ball_cfg.min_area_fullres,
            ball_cfg.min_fill_ratio,
            bucket_cfg.hue_min,
            bucket_cfg.hue_max,
            bucket_cfg.min_sat,
            bucket_cfg.min_val,
            bucket_cfg.min_area_fullres,
            bucket_cfg.min_fill_ratio,
            cfg.chassis.align_enter_px,
            cfg.chassis.align_exit_px,
            cfg.chassis.near_speed_mode,
            cfg.grab.z_grab_cm
        ),
    );

    while !stop_requested() {
        let loop_start = Instant::now();
        let now = loop_start;

        let frame = match camera.get_frame_reuse() {
            Ok(f) => f,
            Err(err) => {
                append_run_log(&mut run_log, &format!("[camera] get_frame failed: {err}"));
                thread::sleep(Duration::from_millis(10));
                continue;
            }
        };
        let image_w = frame.width as i32;
        let image_h = frame.height as i32;

        // ── 抓球阻塞段（太近后退脉冲）直接推进，不空跑检测 ──
        if grab.is_blocking_phase() {
            let _ = grab.step(None, &mut motor, &mut arm);
            continue;
        }

        // ── 模式 B：找红桶 / 追红桶 / 放球 ──
        if bucket.is_active() {
            let blob = if matches!(
                bucket.phase_name(),
                "SearchBucket" | "ChaseBucket"
            ) {
                detect_target(
                    frame.pixels,
                    image_w,
                    image_h,
                    &bucket_lut,
                    &bucket_filter,
                    &mut scratch,
                )
            } else {
                None
            };
            let bphase = bucket.phase_name();
            let outcome = bucket.step(blob, image_w, &mut motor, &mut arm, now);
            if outcome == BucketOutcome::Finished {
                append_run_log(&mut run_log, "[hunter] bucket cycle finished -> SearchBall");
                sync_disk();
                tracker.reset();
                gate.reset();
                confirm_first = None;
                confirm_last = None;
                confirm_hits = 0;
                lost_since = None;
                mode = RobotMode::SearchBall {
                    dir: 1,
                    flip_at: Instant::now() + Duration::from_millis(flip_ms),
                    slow_until: None,
                };
            } else if last_heartbeat.elapsed() >= Duration::from_secs(1) {
                last_heartbeat = Instant::now();
                append_run_log(
                    &mut run_log,
                    &format!(
                        "[hb t={:.1}s] mode={bphase} blob={:?}",
                        start_all.elapsed().as_secs_f32(),
                        blob
                    ),
                );
            }
            pace_and_log_fps(&mut frame_count, start_all, loop_start, "bucket");
            continue;
        }

        // ── 模式 A：找网球 / 追网球 / 抓网球 ──
        let blob: Option<TargetBlob> = detect_target(
            frame.pixels,
            image_w,
            image_h,
            &ball_lut,
            &ball_filter,
            &mut scratch,
        );

        if last_heartbeat.elapsed() >= Duration::from_secs(1) {
            last_heartbeat = Instant::now();
            append_run_log(
                &mut run_log,
                &format!(
                    "[hb t={:.1}s] mode={:?} align={} cmd={:?} z={:.1}cm blob={:?}",
                    start_all.elapsed().as_secs_f32(),
                    mode,
                    tracker.is_aligning(),
                    last_cmd,
                    gate.ema_z_cm,
                    blob
                ),
            );
        }

        match mode {
            RobotMode::SearchBall {
                dir,
                flip_at,
                slow_until,
            } => {
                let valid_blob = blob.filter(|b| !is_edge_clipped(b, image_w));
                if let Some(b) = valid_blob {
                    last_ball_cx = b.cx;
                    // 一看到球立刻刹停，球马上停稳在镜头内；允许刹车时 100ms 模糊间隙，2 帧且 >= 60ms 立刻追球
                    motor.brake();
                    last_cmd = (0, 0);
                    confirm_hits += 1;
                    confirm_last = Some(now);
                    let first = *confirm_first.get_or_insert(now);
                    if confirm_hits >= SEARCH_CONFIRM_HITS
                        && now.duration_since(first) >= SEARCH_CONFIRM_DURATION
                    {
                        append_run_log(
                            &mut run_log,
                            &format!(
                                "[ball] found (cx={} cy={} area={:.3} fill={:.2} asp={:.2}), chasing",
                                b.cx, b.cy, b.area_ratio, b.fill_ratio, b.aspect
                            ),
                        );
                        confirm_first = None;
                        confirm_last = None;
                        confirm_hits = 0;
                        lost_since = None;
                        tracker.reset();
                        gate.reset();
                        mode = RobotMode::ChaseBall;
                    }
                } else {
                    let still_braking = confirm_last
                        .is_some_and(|t| now.duration_since(t) < SEARCH_BLUR_GRACE);
                    if still_braking {
                        motor.brake();
                        last_cmd = (0, 0);
                    } else {
                        confirm_first = None;
                        confirm_last = None;
                        confirm_hits = 0;
                        let (eff_dir, next_flip) = if now >= flip_at {
                            let flipped = -dir;
                            append_run_log(
                                &mut run_log,
                                &format!("[ball] search flip direction -> {flipped}"),
                            );
                            (flipped, now + Duration::from_millis(flip_ms))
                        } else {
                            (dir, flip_at)
                        };
                        // 空抓后的 2 秒内使用降速找球，满 2 秒未找到自动切回正常找球转速
                        let (eff_slow, spd_mag) = match slow_until {
                            Some(until) if now < until => (Some(until), cfg.chassis.missed_search_speed),
                            Some(_) => {
                                append_run_log(
                                    &mut run_log,
                                    "[ball] post-miss slow search 2s elapsed -> normal search speed",
                                );
                                (None, cfg.chassis.search_speed)
                            }
                            None => (None, cfg.chassis.search_speed),
                        };
                        let polarity = if cfg.chassis.turn_reverse { -1 } else { 1 };
                        let s = spd_mag * eff_dir * polarity;
                        motor.drive(s, -s);
                        last_cmd = (s, -s);
                        mode = RobotMode::SearchBall {
                            dir: eff_dir,
                            flip_at: next_flip,
                            slow_until: eff_slow,
                        };
                    }
                }
            }

            RobotMode::ChaseBall => {
                if grab.is_active() {
                    // BackoffSettle 静止观测阶段：只更新 EMA 与裁切状态并推进复判。
                    if let Some(b) = blob {
                        gate.observe_distance(
                            estimate_distance_cm(b.w as f32, b.h as f32),
                            &cfg,
                        );
                        grab.observe_clipped(ball_bottom_clipped(b.w as f32, b.h as f32));
                    } else {
                        grab.observe_clipped(false);
                    }
                    let outcome = grab.step(Some(gate.ema_z_cm), &mut motor, &mut arm);
                    handle_grab_outcome(
                        outcome,
                        &mut run_log,
                        &mut bucket,
                        &mut tracker,
                        &mut gate,
                        &mut mode,
                        cfg.bucket.chase_bucket,
                        cfg.chassis.missed_slow_search_ms,
                        cfg.chassis.missed_search_speed,
                        flip_ms,
                        last_ball_cx,
                        image_w,
                        "backoff",
                    );
                    pace_and_log_fps(&mut frame_count, start_all, loop_start, "grab");
                    continue;
                }

                let Some(b) = blob else {
                    let since = *lost_since.get_or_insert(now);
                    let lost_for = now.duration_since(since);
                    if lost_for >= BALL_LOST_GRACE {
                        gate.reset();
                        tracker.reset();
                        motor.standby();
                        last_cmd = (0, 0);
                        append_run_log(&mut run_log, "[ball] lost during chase -> SearchBall");
                        sync_disk();
                        lost_since = None;
                        let dir = search_dir_from_cx(last_ball_cx, image_w);
                        mode = RobotMode::SearchBall {
                            dir,
                            flip_at: Instant::now() + Duration::from_millis(flip_ms),
                            slow_until: None,
                        };
                    } else if lost_for >= BALL_FLICKER_HOLD {
                        // 短暂丢帧超过 120ms 才停轮，保留 tracker/gate 状态待续追
                        motor.standby();
                        last_cmd = (0, 0);
                    }
                    pace_and_log_fps(&mut frame_count, start_all, loop_start, "ball-miss");
                    continue;
                };
                lost_since = None;

                let raw_z_cm = estimate_distance_cm(b.w as f32, b.h as f32);
                let offset = b.cx - image_w / 2;
                last_ball_cx = b.cx;

                gate.observe_distance(raw_z_cm, &cfg);
                let center_margin = proximity_center_margin(image_w);
                let centered = !tracker.is_aligning() && offset.abs() <= center_margin;

                let fired = gate.step(centered, &cfg, now);
                if gate.engaged && centered {
                    tracker.reset();
                    motor.brake();
                    last_cmd = (0, 0);
                    if fired {
                        let ema_z = gate.ema_z_cm;
                        gate.reset();
                        append_run_log(&mut run_log, &format!("[grab] triggered at z={ema_z:.1}cm"));
                        sync_disk();
                        let outcome = grab.start_and_run_if_ready(ema_z, &mut motor, &mut arm);
                        handle_grab_outcome(
                            outcome,
                            &mut run_log,
                            &mut bucket,
                            &mut tracker,
                            &mut gate,
                            &mut mode,
                            cfg.bucket.chase_bucket,
                            cfg.chassis.missed_slow_search_ms,
                            cfg.chassis.missed_search_speed,
                            flip_ms,
                            last_ball_cx,
                            image_w,
                            "direct",
                        );
                    }
                    pace_and_log_fps(&mut frame_count, start_all, loop_start, "grab-gate");
                    continue;
                }

                last_cmd = tracker.step(
                    offset,
                    image_w,
                    raw_z_cm,
                    gate.ema_z_cm,
                    gate.engaged,
                    &mut motor,
                    now,
                );
            }
        }

        pace_and_log_fps(&mut frame_count, start_all, loop_start, "ball");
    }

    motor.standby();
    sync_disk();
}

/// 统一处理抓球结果（消除三处重复的 `GrabOutcome` 分支）。
#[allow(clippy::too_many_arguments)]
fn handle_grab_outcome(
    outcome: GrabOutcome,
    run_log: &mut Option<std::fs::File>,
    bucket: &mut BucketMachine,
    tracker: &mut ChaseController,
    gate: &mut GrabGate,
    mode: &mut RobotMode,
    chase_bucket: bool,
    slow_ms: u64,
    slow_spd: i32,
    flip_ms: u64,
    last_ball_cx: i32,
    image_w: i32,
    ctx: &str,
) {
    match outcome {
        GrabOutcome::Busy => {}
        GrabOutcome::Held => {
            append_run_log(run_log, "[grab] verdict=Held -> SearchBucket");
            sync_disk();
            enter_bucket_or_search(
                bucket,
                tracker,
                gate,
                mode,
                chase_bucket,
                last_ball_cx,
                image_w,
                Instant::now(),
            );
        }
        GrabOutcome::EmptyClaw => {
            append_run_log(
                run_log,
                &format!("[grab] EmptyClaw -> slow search ({slow_spd}) for {slow_ms}ms"),
            );
            sync_disk();
            let dir = search_dir_from_cx(last_ball_cx, image_w);
            *mode = RobotMode::SearchBall {
                dir,
                flip_at: Instant::now() + Duration::from_millis(flip_ms),
                slow_until: (slow_ms > 0)
                    .then(|| Instant::now() + Duration::from_millis(slow_ms)),
            };
        }
        GrabOutcome::Aborted => {
            append_run_log(
                run_log,
                &format!("[grab] {ctx} aborted (z={:.1}cm) -> SearchBall", gate.ema_z_cm),
            );
            sync_disk();
            let dir = search_dir_from_cx(last_ball_cx, image_w);
            *mode = RobotMode::SearchBall {
                dir,
                flip_at: Instant::now() + Duration::from_millis(flip_ms),
                slow_until: None,
            };
        }
    }
}

fn enter_bucket_or_search(
    bucket: &mut BucketMachine,
    tracker: &mut ChaseController,
    gate: &mut GrabGate,
    mode: &mut RobotMode,
    chase_bucket: bool,
    last_ball_cx: i32,
    image_w: i32,
    now: Instant,
) {
    tracker.reset();
    gate.reset();
    if chase_bucket {
        eprintln!("[hunter] ball held -> SearchBucket directly (no backoff, arm locked in carry pose)");
        bucket.start(now);
    } else {
        let dir = search_dir_from_cx(last_ball_cx, image_w);
        *mode = RobotMode::SearchBall {
            dir,
            flip_at: now + Duration::from_millis(config::get().bucket.find_flip_ms.max(1000)),
            slow_until: None,
        };
    }
}

fn search_dir_from_cx(cx: i32, image_w: i32) -> i32 {
    if cx >= image_w / 2 { 1 } else { -1 }
}

fn pace_and_log_fps(frame_count: &mut u64, start_all: Instant, loop_start: Instant, tag: &str) {
    *frame_count += 1;
    if *frame_count % FPS_SUMMARY_INTERVAL == 0 {
        let elapsed = start_all.elapsed().as_secs_f32().max(0.001);
        let frame_ms = loop_start.elapsed().as_secs_f32() * 1000.0;
        eprintln!(
            "[fps:{tag}] frames={} avg={:.1}fps frame={:.1}ms",
            *frame_count,
            *frame_count as f32 / elapsed,
            frame_ms
        );
    }
    // 节拍限速到 ~60 FPS 上限（15ms），既发挥纯视觉高速，又避免高频拉取触发 USB 驱动 EIO。
    let spent = loop_start.elapsed();
    if spent < LOOP_FRAME_PERIOD {
        thread::sleep(LOOP_FRAME_PERIOD - spent);
    }
}
