//! USB 摄像头驱动（`/dev/cvi-usb-camera0` IOCTL，内核直接输出 Planar I422 裸帧）。

#[cfg(unix)]
use crate::hw::linux;
#[cfg(unix)]
use std::fs::File;
use std::io;
#[cfg(unix)]
use std::os::fd::AsRawFd;
#[cfg(unix)]
use std::os::unix::fs::OpenOptionsExt;

#[cfg(unix)]
const CVI_CAMERA_IOCTL_INIT: u64 = 1;
#[cfg(unix)]
const CVI_CAMERA_IOCTL_GET_INFO: u64 = 2;
#[cfg(unix)]
const CVI_CAMERA_IOCTL_GET_FRAME: u64 = 4;
pub const YUV_BYTES_PER_PIXEL: usize = 2;

#[cfg(unix)]
#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct RawCameraInfo {
    width: u16,
    height: u16,
    format: u8,
    connected: u8,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct CameraInfo {
    pub width: u16,
    pub height: u16,
    pub format: u8,
    pub connected: bool,
}

/// 零拷贝 I422 帧视图：Y (`w*h`) + U (`w/2*h`) + V (`w/2*h`)。
#[derive(Debug)]
pub struct CameraFrameView<'a> {
    pub pixels: &'a [u8],
    pub width: u16,
    pub height: u16,
}

pub struct UsbCamera {
    #[cfg(unix)]
    file: File,
    info: CameraInfo,
    #[cfg(unix)]
    reuse_buf: Vec<u8>,
}

impl UsbCamera {
    #[cfg(unix)]
    pub fn open(path: &str) -> io::Result<Self> {
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(linux::O_NOCTTY)
            .open(path)?;

        ioctl_no_arg(file.as_raw_fd(), CVI_CAMERA_IOCTL_INIT)?;

        let mut raw = RawCameraInfo::default();
        ioctl_ptr(
            file.as_raw_fd(),
            CVI_CAMERA_IOCTL_GET_INFO,
            &mut raw as *mut RawCameraInfo,
        )?;

        let width = unsafe { std::ptr::addr_of!(raw.width).read_unaligned() };
        let height = unsafe { std::ptr::addr_of!(raw.height).read_unaligned() };
        let connected = raw.connected != 0;
        let info = CameraInfo {
            width,
            height,
            format: raw.format,
            connected,
        };
        if !info.connected {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "camera reports disconnected",
            ));
        }

        Ok(Self {
            file,
            info,
            reuse_buf: Vec::new(),
        })
    }

    #[cfg(not(unix))]
    pub fn open(_path: &str) -> io::Result<Self> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "camera requires a unix target",
        ))
    }

    pub fn info(&self) -> CameraInfo {
        self.info
    }

    #[cfg(unix)]
    pub fn get_frame_reuse(&mut self) -> io::Result<CameraFrameView<'_>> {
        let width = self.info.width as usize;
        let height = self.info.height as usize;
        let expected = width * height * YUV_BYTES_PER_PIXEL;
        if expected == 0 {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "camera reported zero-sized frame",
            ));
        }

        if self.reuse_buf.len() != expected {
            self.reuse_buf.resize(expected, 0);
        }

        let ret = unsafe {
            linux::ioctl(
                self.file.as_raw_fd(),
                CVI_CAMERA_IOCTL_GET_FRAME as _,
                self.reuse_buf.as_mut_ptr(),
            )
        };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        let size = ret as usize;
        if size != 0 && size < expected {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "camera returned short YUV frame",
            ));
        }

        Ok(CameraFrameView {
            pixels: &self.reuse_buf[..expected],
            width: self.info.width,
            height: self.info.height,
        })
    }

    #[cfg(not(unix))]
    pub fn get_frame_reuse(&mut self) -> io::Result<CameraFrameView<'_>> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "camera capture requires a unix target",
        ))
    }
}

#[cfg(unix)]
fn ioctl_no_arg(fd: i32, request: u64) -> io::Result<()> {
    let ret = unsafe { linux::ioctl(fd, request as _, 0usize) };
    if ret < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

#[cfg(unix)]
fn ioctl_ptr<T>(fd: i32, request: u64, ptr: *mut T) -> io::Result<()> {
    let ret = unsafe { linux::ioctl(fd, request as _, ptr) };
    if ret < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}
