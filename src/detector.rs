#[derive(Clone, Copy, Debug, Default)]
pub struct Box2d {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Detection {
    pub bbox: Box2d,
    pub cls: i32,
    pub score: f32,
    pub batch_idx: i32,
}

pub fn cal_iou(a: Box2d, b: Box2d) -> f32 {
    let area1 = a.w * a.h;
    let area2 = b.w * b.h;
    let wi = (a.x + a.w / 2.0).min(b.x + b.w / 2.0) - (a.x - a.w / 2.0).max(b.x - b.w / 2.0);
    let hi = (a.y + a.h / 2.0).min(b.y + b.h / 2.0) - (a.y - a.h / 2.0).max(b.y - b.h / 2.0);
    let intersection = wi.max(0.0) * hi.max(0.0);
    let denom = area1 + area2 - intersection;
    if denom <= 0.0 {
        0.0
    } else {
        intersection / denom
    }
}

pub fn nms(detections: &mut Vec<Detection>, threshold: f32) {
    detections.sort_by(|a, b| b.score.total_cmp(&a.score));

    for i in 0..detections.len() {
        if detections[i].score == 0.0 {
            continue;
        }
        for j in (i + 1)..detections.len() {
            if detections[j].score != 0.0
                && detections[i].batch_idx == detections[j].batch_idx
                && detections[i].cls == detections[j].cls
                && cal_iou(detections[i].bbox, detections[j].bbox) > threshold
            {
                detections[j].score = 0.0;
            }
        }
    }

    detections.retain(|detection| detection.score != 0.0);
}

pub fn correct_yolo_boxes(
    detections: &mut [Detection],
    image_h: i32,
    image_w: i32,
    input_h: i32,
    input_w: i32,
) {
    let scale = (input_w as f32 / image_w as f32).min(input_h as f32 / image_h as f32);
    let new_h = (image_h as f32 * scale) as i32;
    let new_w = (image_w as f32 * scale) as i32;
    let pad_top = (input_h - new_h) / 2;
    let pad_left = (input_w - new_w) / 2;

    for detection in detections {
        let cx = detection.bbox.x;
        let cy = detection.bbox.y;
        let w = detection.bbox.w;
        let h = detection.bbox.h;

        let mut x1 = cx - 0.5 * w;
        let mut y1 = cy - 0.5 * h;
        let mut x2 = cx + 0.5 * w;
        let mut y2 = cy + 0.5 * h;

        x1 = ((x1 - pad_left as f32) / scale).max(0.0);
        y1 = ((y1 - pad_top as f32) / scale).max(0.0);
        x2 = ((x2 - pad_left as f32) / scale).min(image_w as f32);
        y2 = ((y2 - pad_top as f32) / scale).min(image_h as f32);

        detection.bbox.x = (x1 + x2) / 2.0;
        detection.bbox.y = (y1 + y2) / 2.0;
        detection.bbox.w = x2 - x1;
        detection.bbox.h = y2 - y1;
    }
}

pub fn parse_yolov8_output(
    data: &[f32],
    shape: [i32; 4],
    classes_num: i32,
    confidence_threshold: f32,
) -> Vec<Detection> {
    let batch = shape[0] as usize;
    let channels = shape[1] as usize;
    let num_boxes = shape[2] as usize;
    let classes_num = classes_num as usize;
    let mut detections = Vec::new();

    for b in 0..batch {
        let batch_base = b * channels * num_boxes;
        let cx_row = batch_base;
        let cy_row = batch_base + num_boxes;
        let w_row = batch_base + 2 * num_boxes;
        let h_row = batch_base + 3 * num_boxes;

        for j in 0..num_boxes {
            let mut max_score = -1.0f32;
            let mut max_cls = 0usize;
            for c in 0..classes_num {
                let score = data[batch_base + (4 + c) * num_boxes + j];
                if score > max_score {
                    max_score = score;
                    max_cls = c;
                }
            }

            if max_score <= confidence_threshold {
                continue;
            }

            detections.push(Detection {
                bbox: Box2d {
                    x: data[cx_row + j],
                    y: data[cy_row + j],
                    w: data[w_row + j],
                    h: data[h_row + j],
                },
                cls: max_cls as i32,
                score: max_score,
                batch_idx: b as i32,
            });
        }
    }

    detections
}

/// 直接从 YOLOv8 通道优先原始输出张量(`[batch, 4+classes, num_boxes]`)解析候选框:
/// 先做快速置信度预筛(单类热路径只读 1 个字节),跳过 99%+ 背景框的坐标反量化,
/// 消除每帧 168KB `Vec<f32>` 堆分配(musl 上会触发 mmap/munmap + 缺页中断)。
#[allow(clippy::too_many_arguments)]
pub fn parse_yolov8_output_raw(
    kind: RawTensorKind,
    ptr: *const u8,
    count: usize,
    shape: [i32; 4],
    classes_num: i32,
    confidence_threshold: f32,
    qscale: f32,
    zero_point: i32,
) -> Vec<Detection> {
    let batch = shape[0].max(0) as usize;
    let channels = shape[1].max(0) as usize;
    let num_boxes = shape[2].max(0) as usize;
    let classes_num = classes_num.max(0) as usize;
    if batch == 0 || channels <= 4 || num_boxes == 0 || classes_num == 0 {
        return Vec::new();
    }
    let total_needed = batch
        .saturating_mul(channels)
        .saturating_mul(num_boxes);
    if count < total_needed {
        return Vec::new();
    }
    if classes_num + 4 > channels {
        return Vec::new();
    }

    match kind {
        RawTensorKind::Fp32 => {
            let data = unsafe { std::slice::from_raw_parts(ptr as *const f32, count) };
            parse_yolov8_output(
                &data[..total_needed],
                [shape[0], shape[1], shape[2], shape[3]],
                classes_num as i32,
                confidence_threshold,
            )
        }
        RawTensorKind::Int8 => {
            let data = unsafe { std::slice::from_raw_parts(ptr as *const i8, total_needed) };
            // 安全整数下界:留 1 LSB 余量防浮点舍入边界误杀,命中后再做精确 f32 判定。
            let min_q = if qscale > 0.0 {
                ((confidence_threshold / qscale).floor() as i32 - 1).clamp(i8::MIN as i32, i8::MAX as i32) as i8
            } else {
                i8::MIN
            };
            let mut detections = Vec::with_capacity(16);
            for b in 0..batch {
                let batch_base = b * channels * num_boxes;
                if classes_num == 1 {
                    let score_row = batch_base + 4 * num_boxes;
                    let cx_row = batch_base;
                    let cy_row = batch_base + num_boxes;
                    let w_row = batch_base + 2 * num_boxes;
                    let h_row = batch_base + 3 * num_boxes;
                    for j in 0..num_boxes {
                        let q = data[score_row + j];
                        if q < min_q {
                            continue;
                        }
                        let score = q as f32 * qscale;
                        if score <= confidence_threshold {
                            continue;
                        }
                        detections.push(Detection {
                            bbox: Box2d {
                                x: data[cx_row + j] as f32 * qscale,
                                y: data[cy_row + j] as f32 * qscale,
                                w: data[w_row + j] as f32 * qscale,
                                h: data[h_row + j] as f32 * qscale,
                            },
                            cls: 0,
                            score,
                            batch_idx: b as i32,
                        });
                    }
                } else {
                    for j in 0..num_boxes {
                        let mut max_score = -1.0f32;
                        let mut max_cls = 0usize;
                        for c in 0..classes_num {
                            let score = data[batch_base + (4 + c) * num_boxes + j] as f32 * qscale;
                            if score > max_score {
                                max_score = score;
                                max_cls = c;
                            }
                        }
                        if max_score <= confidence_threshold {
                            continue;
                        }
                        detections.push(Detection {
                            bbox: Box2d {
                                x: data[batch_base + j] as f32 * qscale,
                                y: data[batch_base + num_boxes + j] as f32 * qscale,
                                w: data[batch_base + 2 * num_boxes + j] as f32 * qscale,
                                h: data[batch_base + 3 * num_boxes + j] as f32 * qscale,
                            },
                            cls: max_cls as i32,
                            score: max_score,
                            batch_idx: b as i32,
                        });
                    }
                }
            }
            detections
        }
        RawTensorKind::Uint8 => {
            let data = unsafe { std::slice::from_raw_parts(ptr, total_needed) };
            let min_q = if qscale > 0.0 {
                ((confidence_threshold / qscale).floor() as i32 + zero_point - 1)
                    .clamp(0, u8::MAX as i32) as u8
            } else {
                0
            };
            let mut detections = Vec::with_capacity(16);
            for b in 0..batch {
                let batch_base = b * channels * num_boxes;
                if classes_num == 1 {
                    let score_row = batch_base + 4 * num_boxes;
                    let cx_row = batch_base;
                    let cy_row = batch_base + num_boxes;
                    let w_row = batch_base + 2 * num_boxes;
                    let h_row = batch_base + 3 * num_boxes;
                    for j in 0..num_boxes {
                        let q = data[score_row + j];
                        if q < min_q {
                            continue;
                        }
                        let score = (q as i32 - zero_point) as f32 * qscale;
                        if score <= confidence_threshold {
                            continue;
                        }
                        detections.push(Detection {
                            bbox: Box2d {
                                x: (data[cx_row + j] as i32 - zero_point) as f32 * qscale,
                                y: (data[cy_row + j] as i32 - zero_point) as f32 * qscale,
                                w: (data[w_row + j] as i32 - zero_point) as f32 * qscale,
                                h: (data[h_row + j] as i32 - zero_point) as f32 * qscale,
                            },
                            cls: 0,
                            score,
                            batch_idx: b as i32,
                        });
                    }
                } else {
                    for j in 0..num_boxes {
                        let mut max_score = -1.0f32;
                        let mut max_cls = 0usize;
                        for c in 0..classes_num {
                            let score = (data[batch_base + (4 + c) * num_boxes + j] as i32
                                - zero_point) as f32
                                * qscale;
                            if score > max_score {
                                max_score = score;
                                max_cls = c;
                            }
                        }
                        if max_score <= confidence_threshold {
                            continue;
                        }
                        detections.push(Detection {
                            bbox: Box2d {
                                x: (data[batch_base + j] as i32 - zero_point) as f32 * qscale,
                                y: (data[batch_base + num_boxes + j] as i32 - zero_point) as f32
                                    * qscale,
                                w: (data[batch_base + 2 * num_boxes + j] as i32 - zero_point) as f32
                                    * qscale,
                                h: (data[batch_base + 3 * num_boxes + j] as i32 - zero_point) as f32
                                    * qscale,
                            },
                            cls: max_cls as i32,
                            score: max_score,
                            batch_idx: b as i32,
                        });
                    }
                }
            }
            detections
        }
        RawTensorKind::Bf16 => {
            let data = unsafe { std::slice::from_raw_parts(ptr as *const u16, total_needed) };
            let mut detections = Vec::with_capacity(16);
            for b in 0..batch {
                let batch_base = b * channels * num_boxes;
                for j in 0..num_boxes {
                    let mut max_score = -1.0f32;
                    let mut max_cls = 0usize;
                    for c in 0..classes_num {
                        let score = f32::from_bits(
                            (data[batch_base + (4 + c) * num_boxes + j] as u32) << 16,
                        );
                        if score > max_score {
                            max_score = score;
                            max_cls = c;
                        }
                    }
                    if max_score <= confidence_threshold {
                        continue;
                    }
                    detections.push(Detection {
                        bbox: Box2d {
                            x: f32::from_bits((data[batch_base + j] as u32) << 16),
                            y: f32::from_bits((data[batch_base + num_boxes + j] as u32) << 16),
                            w: f32::from_bits((data[batch_base + 2 * num_boxes + j] as u32) << 16),
                            h: f32::from_bits((data[batch_base + 3 * num_boxes + j] as u32) << 16),
                        },
                        cls: max_cls as i32,
                        score: max_score,
                        batch_idx: b as i32,
                    });
                }
            }
            detections
        }
        RawTensorKind::Int16 => {
            let data = unsafe { std::slice::from_raw_parts(ptr as *const i16, total_needed) };
            let min_q = if qscale > 0.0 {
                ((confidence_threshold / qscale).floor() as i32 - 1)
                    .clamp(i16::MIN as i32, i16::MAX as i32) as i16
            } else {
                i16::MIN
            };
            let mut detections = Vec::with_capacity(16);
            for b in 0..batch {
                let batch_base = b * channels * num_boxes;
                if classes_num == 1 {
                    let score_row = batch_base + 4 * num_boxes;
                    let cx_row = batch_base;
                    let cy_row = batch_base + num_boxes;
                    let w_row = batch_base + 2 * num_boxes;
                    let h_row = batch_base + 3 * num_boxes;
                    for j in 0..num_boxes {
                        let q = data[score_row + j];
                        if q < min_q {
                            continue;
                        }
                        let score = q as f32 * qscale;
                        if score <= confidence_threshold {
                            continue;
                        }
                        detections.push(Detection {
                            bbox: Box2d {
                                x: data[cx_row + j] as f32 * qscale,
                                y: data[cy_row + j] as f32 * qscale,
                                w: data[w_row + j] as f32 * qscale,
                                h: data[h_row + j] as f32 * qscale,
                            },
                            cls: 0,
                            score,
                            batch_idx: b as i32,
                        });
                    }
                } else {
                    for j in 0..num_boxes {
                        let mut max_score = -1.0f32;
                        let mut max_cls = 0usize;
                        for c in 0..classes_num {
                            let score = data[batch_base + (4 + c) * num_boxes + j] as f32 * qscale;
                            if score > max_score {
                                max_score = score;
                                max_cls = c;
                            }
                        }
                        if max_score <= confidence_threshold {
                            continue;
                        }
                        detections.push(Detection {
                            bbox: Box2d {
                                x: data[batch_base + j] as f32 * qscale,
                                y: data[batch_base + num_boxes + j] as f32 * qscale,
                                w: data[batch_base + 2 * num_boxes + j] as f32 * qscale,
                                h: data[batch_base + 3 * num_boxes + j] as f32 * qscale,
                            },
                            cls: max_cls as i32,
                            score: max_score,
                            batch_idx: b as i32,
                        });
                    }
                }
            }
            detections
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RawTensorKind {
    Fp32,
    Int8,
    Uint8,
    Bf16,
    Int16,
}

#[cfg(test)]
mod tests {
    use super::{
        Box2d, Detection, RawTensorKind, cal_iou, correct_yolo_boxes, nms, parse_yolov8_output,
        parse_yolov8_output_raw,
    };

    #[test]
    fn raw_int8_and_uint8_match_full_dequant_exactly() {
        // 1 batch, 5 channels, 6 boxes; 3rd box sits right on the 0.5 threshold boundary.
        let num_boxes = 6usize;
        let qscale = 0.005f32;
        let scores_f = [0.10f32, 0.49, 0.50, 0.51, 0.88, 0.05];
        let cx_f = [0.10f32, 0.20, 0.30, 0.40, 0.50, 0.60];
        let cy_f = [0.11f32, 0.21, 0.31, 0.41, 0.51, 0.61];
        let w_f = [0.05f32, 0.06, 0.07, 0.08, 0.09, 0.10];
        let h_f = [0.04f32, 0.05, 0.06, 0.07, 0.08, 0.09];

        // Reference: full dequantization -> parse_yolov8_output
        let mut int8 = Vec::new();
        for row in [cx_f, cy_f, w_f, h_f, scores_f] {
            for v in row {
                int8.push((v / qscale).round() as i8);
            }
        }
        let deq_i8: Vec<f32> = int8.iter().map(|&v| v as f32 * qscale).collect();
        let ref_i8 = parse_yolov8_output(&deq_i8, [1, 5, num_boxes as i32, 1], 1, 0.5);
        let raw_int8 = parse_yolov8_output_raw(
            RawTensorKind::Int8,
            int8.as_ptr() as *const u8,
            int8.len(),
            [1, 5, num_boxes as i32, 1],
            1,
            0.5,
            qscale,
            0,
        );
        assert_eq!(raw_int8.len(), ref_i8.len());
        assert_eq!(raw_int8.len(), 2);
        for (a, b) in raw_int8.iter().zip(ref_i8.iter()) {
            assert_eq!(a.bbox.x, b.bbox.x);
            assert_eq!(a.bbox.y, b.bbox.y);
            assert_eq!(a.bbox.w, b.bbox.w);
            assert_eq!(a.bbox.h, b.bbox.h);
            assert_eq!(a.score, b.score);
        }

        // UINT8 with zero_point
        let zp = 20i32;
        let mut uint8 = Vec::new();
        for row in [cx_f, cy_f, w_f, h_f, scores_f] {
            for v in row {
                uint8.push(((v / qscale).round() as i32 + zp) as u8);
            }
        }
        let deq_u8: Vec<f32> = uint8
            .iter()
            .map(|&v| (v as i32 - zp) as f32 * qscale)
            .collect();
        let ref_u8 = parse_yolov8_output(&deq_u8, [1, 5, num_boxes as i32, 1], 1, 0.5);
        let raw_u8 = parse_yolov8_output_raw(
            RawTensorKind::Uint8,
            uint8.as_ptr(),
            uint8.len(),
            [1, 5, num_boxes as i32, 1],
            1,
            0.5,
            qscale,
            zp,
        );
        assert_eq!(raw_u8.len(), ref_u8.len());
        assert_eq!(raw_u8.len(), 2);
        for (a, b) in raw_u8.iter().zip(ref_u8.iter()) {
            assert_eq!(a.bbox.x, b.bbox.x);
            assert_eq!(a.bbox.y, b.bbox.y);
            assert_eq!(a.bbox.w, b.bbox.w);
            assert_eq!(a.bbox.h, b.bbox.h);
            assert_eq!(a.score, b.score);
        }
    }

    #[test]
    fn iou_identical_boxes_is_one() {
        let b = Box2d {
            x: 10.0,
            y: 10.0,
            w: 4.0,
            h: 4.0,
        };
        assert!((cal_iou(b, b) - 1.0).abs() < 0.0001);
    }

    #[test]
    fn nms_removes_lower_duplicate() {
        let mut detections = vec![
            Detection {
                bbox: Box2d {
                    x: 10.0,
                    y: 10.0,
                    w: 4.0,
                    h: 4.0,
                },
                cls: 0,
                score: 0.9,
                batch_idx: 0,
            },
            Detection {
                bbox: Box2d {
                    x: 10.2,
                    y: 10.2,
                    w: 4.0,
                    h: 4.0,
                },
                cls: 0,
                score: 0.8,
                batch_idx: 0,
            },
        ];
        nms(&mut detections, 0.5);
        assert_eq!(detections.len(), 1);
        assert_eq!(detections[0].score, 0.9);
    }

    #[test]
    fn parses_yolov8_channel_first_output() {
        let data = [
            10.0, 20.0, // cx
            11.0, 21.0, // cy
            4.0, 5.0, // w
            6.0, 7.0, // h
            0.4, 0.9, // class 0
        ];
        let detections = parse_yolov8_output(&data, [1, 5, 2, 1], 1, 0.5);
        assert_eq!(detections.len(), 1);
        assert_eq!(detections[0].bbox.x, 20.0);
        assert_eq!(detections[0].score, 0.9);
    }

    #[test]
    fn corrects_letterbox_coordinates() {
        let mut detections = vec![Detection {
            bbox: Box2d {
                x: 320.0,
                y: 320.0,
                w: 100.0,
                h: 100.0,
            },
            cls: 0,
            score: 1.0,
            batch_idx: 0,
        }];
        correct_yolo_boxes(&mut detections, 480, 640, 640, 640);
        assert!((detections[0].bbox.x - 320.0).abs() < 0.01);
        assert!((detections[0].bbox.y - 240.0).abs() < 0.01);
    }
}
