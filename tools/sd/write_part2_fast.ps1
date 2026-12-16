$ErrorActionPreference = "Stop"
$imgPath = Join-Path $PSScriptRoot "part2_for_this_car.img"
$outDir = Join-Path $PSScriptRoot "sd_calib_out"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$logFile = Join-Path $outDir "write_status.txt"

try {
    if (-not (Test-Path $imgPath)) { throw "Image not found: $imgPath" }
    $disk = Get-Disk | Where-Object { $_.Number -ne 0 -and ($_.BusType -eq 'USB' -or $_.BusType -eq 'SD') -and $_.Size -le 68719476736 } | Select-Object -First 1
    if (-not $disk) { throw "SD card not found" }
    $p2 = Get-Partition -DiskNumber $disk.Number | Where-Object { $_.PartitionNumber -eq 2 } | Select-Object -First 1
    if (-not $p2) { throw "Partition 2 not found" }

    $imgInfo = Get-Item $imgPath
    if ($imgInfo.Length -ne $p2.Size) { throw "Size mismatch: img=$($imgInfo.Length) part2=$($p2.Size)" }

    $dPath = "\\.\PhysicalDrive" + $disk.Number
    $offset = [int64]$p2.Offset

    Add-Type -TypeDefinition @"
using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using Microsoft.Win32.SafeHandles;

public static class FastPart2Flasher {
    public const uint GENERIC_READ = 0x80000000;
    public const uint GENERIC_WRITE = 0x40000000;
    public const uint FILE_SHARE_READ = 1;
    public const uint FILE_SHARE_WRITE = 2;
    public const uint OPEN_EXISTING = 3;
    public const uint FILE_FLAG_NO_BUFFERING = 0x20000000;
    public const uint FILE_FLAG_WRITE_THROUGH = 0x80000000;
    public const uint IOCTL_DISK_UPDATE_PROPERTIES = 0x00070140;

    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Auto)]
    public static extern SafeFileHandle CreateFile(string name, uint access, uint share, IntPtr sec, uint disp, uint flags, IntPtr tmpl);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool SetFilePointerEx(SafeFileHandle h, long dist, out long pos, uint method);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool WriteFile(SafeFileHandle h, IntPtr buf, uint n, out uint written, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool ReadFile(SafeFileHandle h, IntPtr buf, uint n, out uint read, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool FlushFileBuffers(SafeFileHandle h);
    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool DeviceIoControl(SafeFileHandle h, uint code, IntPtr inBuf, uint inSz, IntPtr outBuf, uint outSz, ref uint ret, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern IntPtr VirtualAlloc(IntPtr addr, UIntPtr size, uint type, uint prot);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool VirtualFree(IntPtr addr, UIntPtr size, uint type);

    public static void WriteImage(string diskPath, long startOffset, string srcFile) {
        const int CHUNK = 4 * 1024 * 1024;
        IntPtr buf = VirtualAlloc(IntPtr.Zero, (UIntPtr)CHUNK, 0x3000, 0x04);
        if (buf == IntPtr.Zero) throw new IOException("VirtualAlloc failed");
        byte[] managed = new byte[CHUNK];
        try {
            using (var fs = new FileStream(srcFile, FileMode.Open, FileAccess.Read))
            using (var h = CreateFile(diskPath, GENERIC_WRITE | GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, IntPtr.Zero, OPEN_EXISTING, FILE_FLAG_NO_BUFFERING | FILE_FLAG_WRITE_THROUGH, IntPtr.Zero)) {
                if (h.IsInvalid) throw new IOException("CreateFile write err=" + Marshal.GetLastWin32Error());
                long done = 0;
                while (done < fs.Length) {
                    int toWrite = fs.Read(managed, 0, CHUNK);
                    if (toWrite <= 0) break;
                    long pos;
                    if (!SetFilePointerEx(h, startOffset + done, out pos, 0))
                        throw new IOException("Seek write err=" + Marshal.GetLastWin32Error());
                    Marshal.Copy(managed, 0, buf, toWrite);
                    uint written;
                    if (!WriteFile(h, buf, (uint)toWrite, out written, IntPtr.Zero) || written != toWrite)
                        throw new IOException("WriteFile err=" + Marshal.GetLastWin32Error() + " written=" + written);
                    done += toWrite;
                }
                FlushFileBuffers(h);
            }
        } finally {
            VirtualFree(buf, UIntPtr.Zero, 0x8000);
        }
    }

    public static string VerifySha256(string diskPath, long startOffset, long totalBytes) {
        const int CHUNK = 4 * 1024 * 1024;
        IntPtr buf = VirtualAlloc(IntPtr.Zero, (UIntPtr)CHUNK, 0x3000, 0x04);
        if (buf == IntPtr.Zero) throw new IOException("VirtualAlloc failed");
        byte[] managed = new byte[CHUNK];
        try {
            using (var sha = SHA256.Create())
            using (var h = CreateFile(diskPath, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, IntPtr.Zero, OPEN_EXISTING, FILE_FLAG_NO_BUFFERING, IntPtr.Zero)) {
                if (h.IsInvalid) throw new IOException("CreateFile verify err=" + Marshal.GetLastWin32Error());
                long done = 0;
                while (done < totalBytes) {
                    int toRead = (int)Math.Min(CHUNK, totalBytes - done);
                    long pos;
                    if (!SetFilePointerEx(h, startOffset + done, out pos, 0))
                        throw new IOException("Seek verify err=" + Marshal.GetLastWin32Error());
                    uint got;
                    if (!ReadFile(h, buf, (uint)toRead, out got, IntPtr.Zero) || got != toRead)
                        throw new IOException("ReadFile verify err=" + Marshal.GetLastWin32Error());
                    Marshal.Copy(buf, managed, 0, toRead);
                    sha.TransformBlock(managed, 0, toRead, null, 0);
                    done += toRead;
                }
                sha.TransformFinalBlock(new byte[0], 0, 0);
                return BitConverter.ToString(sha.Hash).Replace("-", "").ToLowerInvariant();
            }
        } finally {
            VirtualFree(buf, UIntPtr.Zero, 0x8000);
        }
    }
}
"@

    $expected = (Get-FileHash -Algorithm SHA256 -Path $imgPath).Hash.ToLowerInvariant()
    [FastPart2Flasher]::WriteImage($dPath, $offset, $imgPath)
    $actual = [FastPart2Flasher]::VerifySha256($dPath, $offset, $imgInfo.Length)

    $h = [FastPart2Flasher]::CreateFile($dPath, [FastPart2Flasher]::GENERIC_READ, [FastPart2Flasher]::FILE_SHARE_READ -bor [FastPart2Flasher]::FILE_SHARE_WRITE, [IntPtr]::Zero, [FastPart2Flasher]::OPEN_EXISTING, 0, [IntPtr]::Zero)
    if (-not $h.IsInvalid) {
        $ret = [uint32]0
        [FastPart2Flasher]::DeviceIoControl($h, [FastPart2Flasher]::IOCTL_DISK_UPDATE_PROPERTIES, [IntPtr]::Zero, 0, [IntPtr]::Zero, 0, [ref]$ret, [IntPtr]::Zero) | Out-Null
        $h.Close()
    }

    if ($actual -ne $expected) {
        throw "SHA256 mismatch! expected=$expected actual=$actual"
    }
    [System.IO.File]::WriteAllText($logFile, "OK $actual`n", [System.Text.Encoding]::UTF8)
} catch {
    [System.IO.File]::WriteAllText($logFile, "ERR $_`n", [System.Text.Encoding]::UTF8)
    exit 1
}
