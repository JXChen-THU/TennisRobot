#[cfg(unix)]
use crate::hw::linux;
#[cfg(unix)]
use std::fs::File;
use std::io;
#[cfg(unix)]
use std::mem::MaybeUninit;
#[cfg(unix)]
use std::os::fd::AsRawFd;
#[cfg(unix)]
use std::os::unix::fs::OpenOptionsExt;
#[cfg(unix)]
use std::thread;
#[cfg(unix)]
use std::time::{Duration, Instant};

#[cfg(unix)]
pub struct SerialPort {
    file: File,
}

#[cfg(not(unix))]
pub struct SerialPort;

#[cfg(unix)]
impl SerialPort {
    pub fn open(path: &str, baudrate: i32, nonblocking: bool) -> io::Result<Self> {
        let mut flags = linux::O_NOCTTY;
        if nonblocking {
            flags |= linux::O_NONBLOCK;
        }
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(flags)
            .open(path)?;
        configure(file.as_raw_fd(), baudrate)?;
        Ok(Self { file })
    }

    pub fn write_all_drain(&mut self, data: &[u8]) -> io::Result<()> {
        use std::io::Write;
        self.file.write_all(data)?;
        let ret = unsafe { linux::tcdrain(self.file.as_raw_fd()) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    pub fn read_byte(&mut self, timeout: Duration) -> io::Result<Option<u8>> {
        use std::io::Read;
        let deadline = Instant::now() + timeout;
        let mut byte = [0u8; 1];
        loop {
            match self.file.read(&mut byte) {
                Ok(1) => return Ok(Some(byte[0])),
                Ok(_) => {}
                Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => {}
                Err(err) => return Err(err),
            }
            if Instant::now() >= deadline {
                return Ok(None);
            }
            thread::sleep(Duration::from_millis(2));
        }
    }

    pub fn flush(&self) {
        unsafe {
            linux::tcflush(self.file.as_raw_fd(), linux::TCIOFLUSH);
        }
    }
}

#[cfg(not(unix))]
impl SerialPort {
    pub fn open(_path: &str, _baudrate: i32, _nonblocking: bool) -> io::Result<Self> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "serial ports require a unix target",
        ))
    }

    pub fn write_all_drain(&mut self, _data: &[u8]) -> io::Result<()> {
        Ok(())
    }

    pub fn read_byte(&mut self, _timeout: std::time::Duration) -> io::Result<Option<u8>> {
        Ok(None)
    }

    pub fn flush(&self) {}
}

#[cfg(unix)]
fn configure(fd: i32, baudrate: i32) -> io::Result<()> {
    let mut termios = MaybeUninit::<linux::Termios>::uninit();
    if unsafe { linux::tcgetattr(fd, termios.as_mut_ptr()) } < 0 {
        return Err(io::Error::last_os_error());
    }
    let mut tty = unsafe { termios.assume_init() };

    let speed = baud_to_speed(baudrate);
    if unsafe { linux::cfsetispeed(&mut tty, speed) } < 0 {
        return Err(io::Error::last_os_error());
    }
    if unsafe { linux::cfsetospeed(&mut tty, speed) } < 0 {
        return Err(io::Error::last_os_error());
    }

    // 115200 8N1 Raw 模式，无流控、无回显、无行缓冲。
    tty.c_cflag &= !linux::PARENB;
    tty.c_cflag &= !linux::PARODD;
    tty.c_cflag &= !linux::CSTOPB;
    tty.c_cflag &= !linux::CSIZE;
    tty.c_cflag |= linux::CS8;
    tty.c_cflag &= !linux::CRTSCTS;
    tty.c_cflag |= linux::CLOCAL | linux::CREAD;

    tty.c_iflag &= !(linux::IXON
        | linux::IXOFF
        | linux::IXANY
        | linux::IGNBRK
        | linux::BRKINT
        | linux::PARMRK
        | linux::ISTRIP
        | linux::INLCR
        | linux::IGNCR
        | linux::ICRNL);
    tty.c_oflag &= !linux::OPOST;
    tty.c_lflag = 0;
    tty.c_cc[6] = 0; // VMIN
    tty.c_cc[5] = 0; // VTIME

    unsafe {
        linux::tcflush(fd, linux::TCIOFLUSH);
    }
    if unsafe { linux::tcsetattr(fd, linux::TCSANOW, &tty) } < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

#[cfg(unix)]
fn baud_to_speed(baudrate: i32) -> linux::speed_t {
    match baudrate {
        9600 => linux::B9600,
        57600 => linux::B57600,
        230400 => linux::B230400,
        _ => linux::B115200,
    }
}
