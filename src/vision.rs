//! 纯色高速视觉引擎：预计算 256×256 (U,V) 色相 LUT + 精确整数 HSV 验证 +
//! 零分配 4-连通域并查集 + 面积/长宽比/实心度/ROI 过滤 + 现场 HSV 采样统计。
//!
//! 针对本车 `640×360` Planar I422 摄像头帧：
//! - 色度网格为 `320×180`（仅 57,600 像素），全整数扫描耗时 ~1.5–3ms（比 TPU 快 ~15 倍）。
//! - 同一套引擎，找球时挂网球（黄绿+圆度）参数，抓到球后秒切红桶（红+桶形）参数。

use crate::hw::camera::YUV_BYTES_PER_PIXEL;

/// HSV 颜色窗口（`H ∈ [0, 360)`, `S ∈ [0, 255]`, `V ∈ [0, 255]`）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HsvRange {
    pub hue_min: u16,
    pub hue_max: u16,
    pub wrap: bool,
    pub min_sat: u8,
    pub min_val: u8,
    pub max_val: u8,
}

/// 目标几何与 ROI 过滤参数（网球与红桶共用同一结构，各自配置独立参数）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TargetFilter {
    pub hsv: HsvRange,
    /// 全分辨率等效最小像素面积（过滤小噪点）。
    pub min_area_fullres: i32,
    /// 最大允许占全画面面积比（过滤占满画面的墙面/海报）。
    pub max_area_ratio: f32,
    /// 允许的包围盒长宽比 `w / h` 范围（网球接近正圆，如 `0.55..=1.75`）。
    pub min_aspect: f32,
    pub max_aspect: f32,
    /// 最小实心度 `blob_area / (w * h)`（过滤空心/散碎反光）。
    pub min_fill_ratio: f32,
    /// 垂直有效检测区域 `[roi_top_ratio, roi_bottom_ratio]`（0.0=顶边，1.0=底边）。
    pub roi_top_ratio: f32,
    pub roi_bottom_ratio: f32,
    /// 过滤紧贴画面顶边且面积小于此阈值的高处背景杂物（0.0 表示不启用）。
    pub top_clutter_max_area: f32,
}

/// 识别到的单个目标（坐标均已还原到全分辨率坐标系）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TargetBlob {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
    pub cx: i32,
    pub cy: i32,
    pub area_ratio: f32,
    pub fill_ratio: f32,
    pub aspect: f32,
}

/// 现场 `sample` 颜色标定统计结果（全画面或中心窗口的 HSV 分位统计）。
#[derive(Clone, Debug, Default)]
pub struct HsvSampleStats {
    pub count: usize,
    pub hue_mean: f32,
    pub hue_p10: u16,
    pub hue_p50: u16,
    pub hue_p90: u16,
    pub sat_p10: u8,
    pub sat_p50: u8,
    pub sat_p90: u8,
    pub val_p10: u8,
    pub val_p50: u8,
    pub val_p90: u8,
}

/// 预计算的 256×256 `(U, V)` 查找表（64KB）。
///
/// 数学原理：在 BT.601 全范围 YUV→RGB 中，`R = y(Y) + r_uv`，`G = y(Y) + g_uv`，`B = y(Y) + b_uv`。
/// 同一亮度偏移 `y(Y)` 在 `R - G`、`G - B`、`B - R` 与色度差 `C = max - min` 中完全抵消，
/// 因此色相 `H` 与色度 `C` 是 `(U, V)` 的纯函数，可在启动/切换模式时一次算完。
#[derive(Clone, Copy)]
struct UvEntry {
    /// 色相命中且 `C > 0` 时为 `true`。
    hue_ok: bool,
    /// `min(r_uv, g_uv, b_uv)`（有符号 i16，供精确算 `S`/`V` 用）。
    min_uv: i16,
    /// `max(r_uv, g_uv, b_uv)`（有符号 i16）。
    max_uv: i16,
}

pub struct ColorLut {
    table: Box<[UvEntry; 256 * 256]>,
    min_sat: u8,
    min_val: u8,
    max_val: u8,
}

impl ColorLut {
    pub fn new(hsv: HsvRange) -> Self {
        let mut table = Box::new(
            [UvEntry {
                hue_ok: false,
                min_uv: 0,
                max_uv: 0,
            }; 256 * 256],
        );
        for u in 0..256usize {
            let u_f = u as i32 - 128;
            for v in 0..256usize {
                let v_f = v as i32 - 128;
                // BT.601 全范围色差项（×1024 定点）：
                // R = 1024*y + 1634*V
                // G = 1024*y - 401*U - 832*V
                // B = 1024*y + 2065*U
                let r = 1634 * v_f;
                let g = -401 * u_f - 832 * v_f;
                let b = 2065 * u_f;

                let max_c = r.max(g).max(b);
                let min_c = r.min(g).min(b);
                let chroma = max_c - min_c;

                let hue_ok = if chroma <= 0 {
                    false
                } else {
                    let h = hue_from_rgb_fixed(r, g, b, max_c, chroma);
                    hue_in_range(h, hsv)
                };

                table[(u << 8) | v] = UvEntry {
                    hue_ok,
                    min_uv: (min_c / 1024) as i16,
                    max_uv: (max_c / 1024) as i16,
                };
            }
        }
        Self {
            table,
            min_sat: hsv.min_sat,
            min_val: hsv.min_val,
            max_val: hsv.max_val,
        }
    }

    /// 给定半分辨率色度 `(u, v)` 与 2×2 块内最大亮度 `y_max`，精确判断是否命中目标 HSV 窗口。
    #[inline(always)]
    fn matches(&self, u: u8, v: u8, y_max: u8) -> bool {
        let entry = &self.table[((u as usize) << 8) | (v as usize)];
        if !entry.hue_ok {
            return false;
        }
        // 近似还原该 2×2 块最高亮度像素的 RGB 亮度范围（SG2002 USB 摄像头为 BT.601 全范围 Y∈[0,255]）
        let y_i = y_max as i32;
        let v_min = (y_i + entry.min_uv as i32).clamp(0, 255);
        let v_max = (y_i + entry.max_uv as i32).clamp(0, 255);
        if v_max < self.min_val as i32 || v_max > self.max_val as i32 {
            return false;
        }
        let chroma = (v_max - v_min).max(0);
        chroma * 255 >= (self.min_sat as i32) * v_max.max(1)
    }
}

/// 零分配复用的连通域检测缓冲区（避免主循环每帧堆分配）。
#[derive(Default)]
pub struct VisionScratch {
    mask: Vec<u8>,
    label: Vec<i32>,
    parent: Vec<i32>,
    x0: Vec<i32>,
    y0: Vec<i32>,
    x1: Vec<i32>,
    y1: Vec<i32>,
    cnt: Vec<i32>,
    boxes: Vec<GridBox>,
}

/// 在一帧 Planar I422 图像中，按 `filter`（HSV + 面积 + 长宽比 + 实心度 + ROI）找出最佳目标。
pub fn detect_target(
    frame: &[u8],
    width: i32,
    height: i32,
    lut: &ColorLut,
    filter: &TargetFilter,
    scratch: &mut VisionScratch,
) -> Option<TargetBlob> {
    if width < 4 || height < 4 || width % 2 != 0 || height % 2 != 0 {
        return None;
    }
    let w = width as usize;
    let h = height as usize;
    let y_size = w * h;
    let src_cw = w / 2;
    let src_ch = h;
    let expected = y_size * YUV_BYTES_PER_PIXEL;
    if frame.len() < expected {
        return None;
    }

    let s_y = &frame[..y_size];
    let s_u = &frame[y_size..y_size + y_size / 2];
    let s_v = &frame[y_size + y_size / 2..expected];

    // 半分辨率色度网格（320×180 for 640×360），垂直两行平均平滑色度噪声。
    let cw = src_cw;
    let ch = src_ch / 2;
    if cw == 0 || ch == 0 {
        return None;
    }
    let n = cw * ch;

    let roi_y0 = ((ch as f32) * filter.roi_top_ratio.clamp(0.0, 1.0)).floor() as usize;
    let roi_y1 = ((ch as f32) * filter.roi_bottom_ratio.clamp(0.0, 1.0)).ceil() as usize;
    let roi_y0 = roi_y0.min(ch);
    let roi_y1 = roi_y1.clamp(roi_y0, ch);
    if roi_y0 >= roi_y1 {
        return None;
    }

    scratch.mask.resize(n, 0);
    scratch.mask.fill(0);

    // 第 0 步：查 256×256 UV LUT + 2×2 最大亮度验证，生成二值掩码。
    for cy in roi_y0..roi_y1 {
        let sy0 = cy * 2;
        let sy1 = sy0 + 1;
        let u0_row = &s_u[sy0 * src_cw..sy0 * src_cw + cw];
        let u1_row = &s_u[sy1 * src_cw..sy1 * src_cw + cw];
        let v0_row = &s_v[sy0 * src_cw..sy0 * src_cw + cw];
        let v1_row = &s_v[sy1 * src_cw..sy1 * src_cw + cw];
        let y0_row = &s_y[sy0 * w..sy0 * w + w];
        let y1_row = &s_y[sy1 * w..sy1 * w + w];
        let dst = &mut scratch.mask[cy * cw..(cy + 1) * cw];

        for cx in 0..cw {
            let u_avg = ((u0_row[cx] as u16 + u1_row[cx] as u16 + 1) >> 1) as u8;
            let v_avg = ((v0_row[cx] as u16 + v1_row[cx] as u16 + 1) >> 1) as u8;
            let y00 = y0_row[cx * 2];
            let y01 = y0_row[cx * 2 + 1];
            let y10 = y1_row[cx * 2];
            let y11 = y1_row[cx * 2 + 1];
            let y_max = y00.max(y01).max(y10.max(y11));
            if lut.matches(u_avg, v_avg, y_max) {
                dst[cx] = 1;
            }
        }
    }

    // 第 1 步：4-连通域并查集找最大合法连通块（直接复用 scratch.boxes，零堆分配）。
    extract_boxes(cw, ch, scratch);
    let full_pixels = (width.max(1) * height.max(1)) as f32;
    // 每个色度格对应 4 个全分辨率像素（2×2）。
    let scale_area = (full_pixels / (n as f32)).max(1.0);
    let min_grid_area = ((filter.min_area_fullres as f32 / scale_area).ceil() as i32).max(1);
    let top_clutter_y_max = (height as f32 * 0.125).round() as i32; // 360 * 0.125 = 45px

    let mut best: Option<(TargetBlob, f32)> = None;
    for b in &scratch.boxes {
        if b.area < min_grid_area {
            continue;
        }
        // 与原厂 YOLO 口径 1:1 对齐：使用外接矩形框面积比 `(w * h) / full_pixels`，
        // 使抓球停车距离（grab_area=0.39）与停桶放球距离（area_deposit）直接复用原厂标定值；
        // 同时仍用真实像素面积 `b.area` 校验 `min_area_fullres` 与 `fill_ratio` 过滤背景杂斑。
        let bw = (b.w as f32).max(1.0);
        let bh = (b.h as f32).max(1.0);
        let area_ratio = (bw * 2.0) * (bh * 2.0) / full_pixels;
        if area_ratio > filter.max_area_ratio {
            continue;
        }
        let blob_y = b.y * 2;
        if filter.top_clutter_max_area > 0.0
            && blob_y < top_clutter_y_max
            && area_ratio < filter.top_clutter_max_area
        {
            continue;
        }
        let aspect = bw / bh;
        if aspect < filter.min_aspect || aspect > filter.max_aspect {
            continue;
        }
        let fill_ratio = (b.area as f32) / (bw * bh);
        if fill_ratio < filter.min_fill_ratio {
            continue;
        }

        let blob = TargetBlob {
            x: b.x * 2,
            y: blob_y,
            w: b.w * 2,
            h: b.h * 2,
            cx: (b.x + b.w / 2) * 2,
            cy: (b.y + b.h / 2) * 2,
            area_ratio,
            fill_ratio,
            aspect,
        };
        // 综合打分：面积主导，兼顾实心度（更饱满的目标更像真实球/桶）。
        let score = area_ratio * (0.5 + fill_ratio);
        if best.is_none_or(|(_, best_score)| score > best_score) {
            best = Some((blob, score));
        }
    }

    best.map(|(blob, _)| blob)
}

/// 现场 `sample` 颜色标定统计：提取中心窗口（默认中间 40%×40%）内所有高饱和像素的 HSV 分位数，
/// 用来在真实场地灯光下 10 秒确定网球/红桶的 `H/S/V` 范围。
pub fn sample_center_hsv(frame: &[u8], width: i32, height: i32, min_sat: u8, min_val: u8) -> HsvSampleStats {
    if width < 4 || height < 4 || width % 2 != 0 || height % 2 != 0 {
        return HsvSampleStats::default();
    }
    let w = width as usize;
    let h = height as usize;
    let y_size = w * h;
    let expected = y_size * YUV_BYTES_PER_PIXEL;
    if frame.len() < expected {
        return HsvSampleStats::default();
    }
    let s_y = &frame[..y_size];
    let s_u = &frame[y_size..y_size + y_size / 2];
    let s_v = &frame[y_size + y_size / 2..expected];
    let cw = w / 2;
    let ch = h / 2;

    let x0 = cw * 3 / 10;
    let x1 = cw * 7 / 10;
    let y0 = ch * 3 / 10;
    let y1 = ch * 7 / 10;

    let mut hues = Vec::new();
    let mut sats = Vec::new();
    let mut vals = Vec::new();

    for cy in y0..y1 {
        let sy0 = cy * 2;
        let sy1 = sy0 + 1;
        for cx in x0..x1 {
            let u = ((s_u[sy0 * cw + cx] as u16 + s_u[sy1 * cw + cx] as u16 + 1) >> 1) as i32;
            let v = ((s_v[sy0 * cw + cx] as u16 + s_v[sy1 * cw + cx] as u16 + 1) >> 1) as i32;
            let y = (s_y[sy0 * w + cx * 2]
                .max(s_y[sy0 * w + cx * 2 + 1])
                .max(s_y[sy1 * w + cx * 2].max(s_y[sy1 * w + cx * 2 + 1]))) as i32;
            let (r, g, b) = yuv_to_rgb(y, u, v);
            let (hue, sat, val) = rgb_to_hsv(r, g, b);
            if sat >= min_sat && val >= min_val {
                hues.push(hue);
                sats.push(sat);
                vals.push(val);
            }
        }
    }

    let count = hues.len();
    if count == 0 {
        return HsvSampleStats::default();
    }
    hues.sort_unstable();
    sats.sort_unstable();
    vals.sort_unstable();

    // 色相环绕均值（避免红桶跨越 0°/360° 时均值落到 180°）
    let (sin_sum, cos_sum) = hues.iter().fold((0.0f32, 0.0f32), |(s, c), &h| {
        let rad = (h as f32).to_radians();
        (s + rad.sin(), c + rad.cos())
    });
    let hue_mean = (sin_sum.atan2(cos_sum).to_degrees() + 360.0) % 360.0;

    HsvSampleStats {
        count,
        hue_mean,
        hue_p10: hues[count / 10],
        hue_p50: hues[count / 2],
        hue_p90: hues[count * 9 / 10],
        sat_p10: sats[count / 10],
        sat_p50: sats[count / 2],
        sat_p90: sats[count * 9 / 10],
        val_p10: vals[count / 10],
        val_p50: vals[count / 2],
        val_p90: vals[count * 9 / 10],
    }
}

/// BT.601 全范围整数 `(Y, U, V) -> (R, G, B)`。
#[inline]
pub fn yuv_to_rgb(y: i32, u: i32, v: i32) -> (u8, u8, u8) {
    let u_shift = u - 128;
    let v_shift = v - 128;
    let r = y + ((1634 * v_shift) >> 10);
    let g = y - ((401 * u_shift + 832 * v_shift) >> 10);
    let b = y + ((2065 * u_shift) >> 10);
    (
        r.clamp(0, 255) as u8,
        g.clamp(0, 255) as u8,
        b.clamp(0, 255) as u8,
    )
}

/// 纯整数 `(R, G, B) -> (H ∈ [0, 360), S ∈ [0, 255], V ∈ [0, 255])`。
#[inline]
pub fn rgb_to_hsv(r: u8, g: u8, b: u8) -> (u16, u8, u8) {
    let r_i = r as i32;
    let g_i = g as i32;
    let b_i = b as i32;
    let max_c = r_i.max(g_i).max(b_i);
    let min_c = r_i.min(g_i).min(b_i);
    let chroma = max_c - min_c;
    let sat = if max_c == 0 {
        0
    } else {
        ((chroma * 255 + max_c / 2) / max_c) as u8
    };
    if chroma == 0 {
        return (0, 0, max_c as u8);
    }
    // 乘 256 做定点与 LUT 保持完全一致
    let h = hue_from_rgb_fixed(r_i << 10, g_i << 10, b_i << 10, max_c << 10, chroma << 10);
    (h, sat, max_c as u8)
}

#[inline(always)]
fn hue_from_rgb_fixed(r: i32, g: i32, b: i32, max_c: i32, chroma: i32) -> u16 {
    let h = if max_c == r {
        let diff = g - b;
        let num = diff * 60;
        if num >= 0 {
            (num + chroma / 2) / chroma
        } else {
            360 + (num - chroma / 2) / chroma
        }
    } else if max_c == g {
        ((b - r) * 60 + 120 * chroma + chroma / 2) / chroma
    } else {
        ((r - g) * 60 + 240 * chroma + chroma / 2) / chroma
    };
    h.rem_euclid(360) as u16
}

#[inline(always)]
fn hue_in_range(h: u16, hsv: HsvRange) -> bool {
    if hsv.wrap {
        h >= hsv.hue_min || h <= hsv.hue_max
    } else {
        h >= hsv.hue_min && h <= hsv.hue_max
    }
}

#[derive(Clone, Copy)]
struct GridBox {
    x: i32,
    y: i32,
    w: i32,
    h: i32,
    area: i32,
}

fn extract_boxes(cw: usize, ch: usize, scratch: &mut VisionScratch) {
    scratch.boxes.clear();
    let n = cw * ch;
    scratch.label.resize(n, 0);
    scratch.label.fill(0);
    scratch.parent.clear();
    scratch.parent.push(0);

    for y in 0..ch {
        let row = y * cw;
        for x in 0..cw {
            let idx = row + x;
            if scratch.mask[idx] == 0 {
                continue;
            }
            let up = if y > 0 { scratch.label[idx - cw] } else { 0 };
            let left = if x > 0 { scratch.label[idx - 1] } else { 0 };
            match (up, left) {
                (0, 0) => {
                    let next = scratch.parent.len() as i32;
                    scratch.label[idx] = next;
                    scratch.parent.push(next);
                }
                (u, 0) => scratch.label[idx] = u,
                (0, l) => scratch.label[idx] = l,
                (u, l) => {
                    scratch.label[idx] = l;
                    let ru = uf_find(&mut scratch.parent, u as usize);
                    let rl = uf_find(&mut scratch.parent, l as usize);
                    if ru != rl {
                        scratch.parent[ru] = rl as i32;
                    }
                }
            }
        }
    }

    let num_labels = scratch.parent.len();
    if num_labels <= 1 {
        return;
    }
    scratch.x0.resize(num_labels, cw as i32);
    scratch.y0.resize(num_labels, ch as i32);
    scratch.x1.resize(num_labels, -1);
    scratch.y1.resize(num_labels, -1);
    scratch.cnt.resize(num_labels, 0);
    scratch.x0.fill(cw as i32);
    scratch.y0.fill(ch as i32);
    scratch.x1.fill(-1);
    scratch.y1.fill(-1);
    scratch.cnt.fill(0);

    for y in 0..ch {
        let row = y * cw;
        let yi = y as i32;
        for x in 0..cw {
            let idx = row + x;
            let lbl = scratch.label[idx];
            if lbl == 0 {
                continue;
            }
            let root = uf_find(&mut scratch.parent, lbl as usize);
            scratch.label[idx] = root as i32;
            scratch.cnt[root] += 1;
            let xi = x as i32;
            if xi < scratch.x0[root] {
                scratch.x0[root] = xi;
            }
            if yi < scratch.y0[root] {
                scratch.y0[root] = yi;
            }
            if xi > scratch.x1[root] {
                scratch.x1[root] = xi;
            }
            if yi > scratch.y1[root] {
                scratch.y1[root] = yi;
            }
        }
    }

    for l in 1..num_labels {
        if uf_find(&mut scratch.parent, l) != l || scratch.cnt[l] == 0 {
            continue;
        }
        scratch.boxes.push(GridBox {
            x: scratch.x0[l],
            y: scratch.y0[l],
            w: scratch.x1[l] - scratch.x0[l] + 1,
            h: scratch.y1[l] - scratch.y0[l] + 1,
            area: scratch.cnt[l],
        });
    }
}

#[inline]
fn uf_find(parent: &mut [i32], mut x: usize) -> usize {
    while parent[x] as usize != x {
        parent[x] = parent[parent[x] as usize];
        x = parent[x] as usize;
    }
    x
}

/// 将 Planar I422 裸帧编码为标准 24-bit BMP 写入磁盘（供免串口 SD 卡静音标定查看摄像头原图）。
pub fn write_i422_as_bmp(
    frame: &[u8],
    width: u32,
    height: u32,
    path: &std::path::Path,
) -> std::io::Result<()> {
    use std::io::Write;
    let w = width as usize;
    let h = height as usize;
    let y_size = w * h;
    let expected = y_size * YUV_BYTES_PER_PIXEL;
    if w == 0 || h == 0 || w % 2 != 0 || frame.len() < expected {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "invalid I422 frame dimensions",
        ));
    }
    let s_y = &frame[..y_size];
    let s_u = &frame[y_size..y_size + y_size / 2];
    let s_v = &frame[y_size + y_size / 2..expected];
    let cw = w / 2;

    let row_bytes = w * 3;
    let pad = (4 - (row_bytes % 4)) % 4;
    let stride = row_bytes + pad;
    let img_size = (stride * h) as u32;
    let file_size = 54 + img_size;

    let mut f = std::fs::File::create(path)?;
    let mut hdr = [0u8; 54];
    hdr[0] = b'B';
    hdr[1] = b'M';
    hdr[2..6].copy_from_slice(&file_size.to_le_bytes());
    hdr[10..14].copy_from_slice(&54u32.to_le_bytes());
    hdr[14..18].copy_from_slice(&40u32.to_le_bytes());
    hdr[18..22].copy_from_slice(&(width as i32).to_le_bytes());
    hdr[22..26].copy_from_slice(&(height as i32).to_le_bytes());
    hdr[26..28].copy_from_slice(&1u16.to_le_bytes());
    hdr[28..30].copy_from_slice(&24u16.to_le_bytes());
    hdr[34..38].copy_from_slice(&img_size.to_le_bytes());
    f.write_all(&hdr)?;

    let mut row_buf = vec![0u8; stride];
    // BMP 自底向上存储
    for y in (0..h).rev() {
        let y_row = &s_y[y * w..(y + 1) * w];
        let u_row = &s_u[y * cw..(y + 1) * cw];
        let v_row = &s_v[y * cw..(y + 1) * cw];
        for x in 0..w {
            let (r, g, b) = yuv_to_rgb(
                y_row[x] as i32,
                u_row[x / 2] as i32,
                v_row[x / 2] as i32,
            );
            let off = x * 3;
            row_buf[off] = b;
            row_buf[off + 1] = g;
            row_buf[off + 2] = r;
        }
        for p in &mut row_buf[row_bytes..stride] {
            *p = 0;
        }
        f.write_all(&row_buf)?;
    }
    f.flush()
}

#[cfg(test)]
mod tests {
    use super::{VisionScratch, detect_target, rgb_to_hsv, sample_center_hsv, yuv_to_rgb};
    use crate::config::{BucketConfig, TennisBallConfig};

    /// 构造一帧纯色背景 + 指定圆形/矩形色块的 640×360 I422 帧。
    fn make_i422_frame(
        w: usize,
        h: usize,
        bg_rgb: (u8, u8, u8),
        fg_rgb: (u8, u8, u8),
        rx0: usize,
        ry0: usize,
        rx1: usize,
        ry1: usize,
        circle: bool,
    ) -> Vec<u8> {
        let mut buf = vec![0u8; w * h * 2];
        let y_size = w * h;
        let cw = w / 2;
        for y in 0..h {
            for x in 0..w {
                let inside = if x >= rx0 && x < rx1 && y >= ry0 && y < ry1 {
                    if circle {
                        let cx = (rx0 + rx1) as f32 / 2.0;
                        let cy = (ry0 + ry1) as f32 / 2.0;
                        let rad = ((rx1 - rx0).min(ry1 - ry0)) as f32 / 2.0;
                        let dx = x as f32 - cx;
                        let dy = y as f32 - cy;
                        dx * dx + dy * dy <= rad * rad
                    } else {
                        true
                    }
                } else {
                    false
                };
                let (r, g, b) = if inside { fg_rgb } else { bg_rgb };
                let rf = r as f32;
                let gf = g as f32;
                let bf = b as f32;
                let y_val = (0.299 * rf + 0.587 * gf + 0.114 * bf).round().clamp(0.0, 255.0) as u8;
                buf[y * w + x] = y_val;
                if x % 2 == 0 {
                    let u_val = (128.0 - 0.168736 * rf - 0.331264 * gf + 0.5 * bf)
                        .round()
                        .clamp(0.0, 255.0) as u8;
                    let v_val = (128.0 + 0.5 * rf - 0.418688 * gf - 0.081312 * bf)
                        .round()
                        .clamp(0.0, 255.0) as u8;
                    buf[y_size + y * cw + x / 2] = u_val;
                    buf[y_size + y_size / 2 + y * cw + x / 2] = v_val;
                }
            }
        }
        buf
    }

    #[test]
    fn detects_yellow_green_tennis_ball_and_rejects_gray_and_thin_stripe() {
        let ball_cfg = TennisBallConfig::default();
        let lut = ball_cfg.build_lut();
        let mut scratch = VisionScratch::default();

        // 1. 灰地板上的 120×120 荧光黄绿网球
        let frame = make_i422_frame(640, 360, (130, 130, 130), (190, 230, 35), 250, 170, 370, 290, true);
        let blob = detect_target(&frame, 640, 360, &lut, &ball_cfg.filter(), &mut scratch)
            .expect("应检出荧光黄绿网球");
        assert!((blob.cx - 310).abs() <= 8);
        assert!((blob.cy - 230).abs() <= 8);
        assert!(blob.aspect > 0.8 && blob.aspect < 1.25);
        assert!(blob.fill_ratio > 0.6);

        // 2. 细长黄绿胶带（320×16）应被长宽比过滤掉
        let stripe = make_i422_frame(640, 360, (130, 130, 130), (190, 230, 35), 160, 180, 480, 196, false);
        assert!(
            detect_target(&stripe, 640, 360, &lut, &ball_cfg.filter(), &mut scratch).is_none(),
            "细长条同色杂物不应被当成网球"
        );

        // 3. 纯灰白画面不误检
        let empty = make_i422_frame(640, 360, (180, 180, 180), (180, 180, 180), 0, 0, 0, 0, false);
        assert!(detect_target(&empty, 640, 360, &lut, &ball_cfg.filter(), &mut scratch).is_none());

        // 4. 画面顶边 y=0 的黄色背景杂物（如 170×102）应被 top_clutter 过滤掉
        let top_clutter = make_i422_frame(640, 360, (130, 130, 130), (190, 210, 40), 200, 0, 370, 102, false);
        assert!(
            detect_target(&top_clutter, 640, 360, &lut, &ball_cfg.filter(), &mut scratch).is_none(),
            "顶边高处黄色背景杂物不应被当成地面网球"
        );
    }

    #[test]
    fn detects_red_bucket_across_hue_seam_and_rejects_yellow_ball() {
        let bucket_cfg = BucketConfig::default();
        let lut = bucket_cfg.build_lut();
        let mut scratch = VisionScratch::default();

        // 深红/正红桶在暗灰背景上
        let frame = make_i422_frame(640, 360, (110, 110, 110), (185, 25, 35), 260, 120, 420, 300, false);
        let blob = detect_target(&frame, 640, 360, &lut, &bucket_cfg.filter(), &mut scratch)
            .expect("应检出红桶");
        assert!((blob.cx - 340).abs() <= 8);
        assert!((blob.cy - 210).abs() <= 8);

        // 只有黄绿网球时，红桶检测器不能把球当桶
        let ball_only = make_i422_frame(640, 360, (130, 130, 130), (190, 230, 35), 260, 120, 380, 240, true);
        assert!(detect_target(&ball_only, 640, 360, &lut, &bucket_cfg.filter(), &mut scratch).is_none());

        // 松散斜条红杂物（fill_ratio ≈ 0.25 < 0.58）不应误判为红桶
        let diag_red = make_i422_frame(640, 360, (110, 110, 110), (185, 25, 35), 220, 120, 420, 300, true);
        let mut sparse = diag_red;
        // 只保留一条对角红带（约占框 30%），模拟 fill=0.35 散碎红杂物
        let y_size = 640 * 360;
        let cw = 320;
        for y in 120..300usize {
            for x in (220..420usize).step_by(2) {
                let dx = (x as f32 - 320.0) / 100.0;
                let dy = (y as f32 - 210.0) / 90.0;
                if (dy - 0.5 * dx).abs() > 0.14 {
                    let idx = y_size + y * cw + x / 2;
                    sparse[idx] = 128;
                    sparse[y_size + y_size / 2 + y * cw + x / 2] = 128;
                }
            }
        }
        assert!(
            detect_target(&sparse, 640, 360, &lut, &bucket_cfg.filter(), &mut scratch).is_none(),
            "松散低实心度红杂物不应被当成红桶"
        );

        // sample_center_hsv 能准确报出中心红块的色相环绕均值（接近 358°）
        let stats = sample_center_hsv(&frame, 640, 360, 40, 40);
        assert!(stats.count > 100);
        assert!(stats.hue_mean >= 340.0 || stats.hue_mean <= 20.0);
        let (r, g, b) = yuv_to_rgb(80, 100, 200);
        let (h, s, v) = rgb_to_hsv(r, g, b);
        assert!(h < 30 || h > 330);
        assert!(s > 100 && v > 150);
    }
}
