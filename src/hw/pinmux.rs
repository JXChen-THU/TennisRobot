//! SG2002 UART1 / UART2 引脚复用（通过内核 `/dev/pinmux` 写 FMUX 寄存器）。
//!
//! - UART1 (`/dev/ttyS1`, ESP32 底盘电机):
//!   - `0x64` (`JTAG_CPU_TMS`) = `6` → `UART1_TX`
//!   - `0x68` (`JTAG_CPU_TCK`) = `6` → `UART1_RX`
//! - UART2 (`/dev/ttyS2`, ZP10D/ZP10S 机械臂总线舵机):
//!   - `0x70` (`IIC0_SCL`) = `2` → `UART2_TX`
//!   - `0x74` (`IIC0_SDA`) = `2` → `UART2_RX`

#[cfg(unix)]
const PINMUX_DEVICE: &str = "/dev/pinmux";
#[cfg(unix)]
const FMUX_JTAG_CPU_TMS: u32 = 0x64;
#[cfg(unix)]
const FMUX_JTAG_CPU_TCK: u32 = 0x68;
#[cfg(unix)]
const FSEL_UART1: u32 = 6;

#[cfg(unix)]
const FMUX_IIC0_SCL: u32 = 0x70;
#[cfg(unix)]
const FMUX_IIC0_SDA: u32 = 0x74;
#[cfg(unix)]
const FSEL_UART2: u32 = 2;

#[cfg(unix)]
fn write_fmux(offset: u32, value: u32) -> std::io::Result<()> {
    use std::io::Write;
    let mut dev = std::fs::OpenOptions::new()
        .write(true)
        .open(PINMUX_DEVICE)?;
    let line = format!("0x{offset:X} {value}");
    dev.write_all(line.as_bytes())?;
    Ok(())
}

#[cfg(unix)]
pub fn configure_for_device(device: &str) {
    if device.ends_with("ttyS1") {
        let res = write_fmux(FMUX_JTAG_CPU_TMS, FSEL_UART1)
            .and_then(|()| write_fmux(FMUX_JTAG_CPU_TCK, FSEL_UART1));
        match res {
            Ok(()) => eprintln!("[pinmux] UART1 routed (JTAG TMS/TCK -> UART1 TX/RX)"),
            Err(err) => eprintln!("[pinmux] failed to route UART1 via {PINMUX_DEVICE}: {err}"),
        }
    } else if device.ends_with("ttyS2") {
        let res = write_fmux(FMUX_IIC0_SCL, FSEL_UART2)
            .and_then(|()| write_fmux(FMUX_IIC0_SDA, FSEL_UART2));
        match res {
            Ok(()) => eprintln!("[pinmux] UART2 routed (IIC0 SCL/SDA -> UART2 TX/RX)"),
            Err(err) => eprintln!("[pinmux] failed to route UART2 via {PINMUX_DEVICE}: {err}"),
        }
    } else {
        eprintln!("[pinmux] no pinmux profile for {device}; assuming pads already muxed");
    }
}

#[cfg(not(unix))]
pub fn configure_for_device(_device: &str) {}
