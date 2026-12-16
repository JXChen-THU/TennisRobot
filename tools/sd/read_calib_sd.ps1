$ErrorActionPreference = "Stop"
$outDir = Join-Path $PSScriptRoot "sd_calib_out"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$logFile = Join-Path $outDir "status.txt"

try {
    $disk = Get-Disk | Where-Object { $_.Number -ne 0 -and ($_.BusType -eq 'USB' -or $_.BusType -eq 'SD') -and $_.Size -le 68719476736 } | Select-Object -First 1
    if (-not $disk) { throw "SD card not found" }
    $p2 = Get-Partition -DiskNumber $disk.Number | Where-Object { $_.PartitionNumber -eq 2 } | Select-Object -First 1
    if (-not $p2) { throw "Partition 2 not found" }

    $len = [int64]$p2.Size
    $offset = [int64]$p2.Offset
    $dPath = "\\.\PhysicalDrive" + $disk.Number
    $imgPath = Join-Path $outDir "part2_live.img"

    Add-Type -TypeDefinition @"
using System;
using System.IO;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

public static class RawPartReader {
    public const uint GENERIC_READ = 0x80000000;
    public const uint FILE_SHARE_READ = 1;
    public const uint FILE_SHARE_WRITE = 2;
    public const uint OPEN_EXISTING = 3;
    public const uint FILE_FLAG_NO_BUFFERING = 0x20000000;

    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Auto)]
    public static extern SafeFileHandle CreateFile(string name, uint access, uint share, IntPtr sec, uint disp, uint flags, IntPtr tmpl);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool SetFilePointerEx(SafeFileHandle h, long dist, out long pos, uint method);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool ReadFile(SafeFileHandle h, IntPtr buf, uint n, out uint read, IntPtr ov);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern IntPtr VirtualAlloc(IntPtr addr, UIntPtr size, uint type, uint prot);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool VirtualFree(IntPtr addr, UIntPtr size, uint type);

    public static void DumpRange(string diskPath, long startOffset, long totalBytes, string outPath) {
        const int CHUNK = 4 * 1024 * 1024;
        IntPtr buf = VirtualAlloc(IntPtr.Zero, (UIntPtr)CHUNK, 0x3000, 0x04);
        if (buf == IntPtr.Zero) throw new IOException("VirtualAlloc failed");
        byte[] managed = new byte[CHUNK];
        try {
            using (var h = CreateFile(diskPath, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, IntPtr.Zero, OPEN_EXISTING, FILE_FLAG_NO_BUFFERING, IntPtr.Zero)) {
                if (h.IsInvalid) throw new IOException("CreateFile err=" + Marshal.GetLastWin32Error());
                using (var fs = new FileStream(outPath, FileMode.Create, FileAccess.Write)) {
                    long done = 0;
                    while (done < totalBytes) {
                        int toRead = (int)Math.Min(CHUNK, totalBytes - done);
                        long pos;
                        if (!SetFilePointerEx(h, startOffset + done, out pos, 0))
                            throw new IOException("Seek err=" + Marshal.GetLastWin32Error());
                        uint got;
                        if (!ReadFile(h, buf, (uint)toRead, out got, IntPtr.Zero) || got != toRead)
                            throw new IOException("ReadFile err=" + Marshal.GetLastWin32Error() + " got=" + got);
                        Marshal.Copy(buf, managed, 0, toRead);
                        fs.Write(managed, 0, toRead);
                        done += toRead;
                    }
                }
            }
        } finally {
            VirtualFree(buf, UIntPtr.Zero, 0x8000);
        }
    }
}
"@

    [RawPartReader]::DumpRange($dPath, $offset, $len, $imgPath)
    [System.IO.File]::WriteAllText($logFile, "OK $imgPath $len`n", [System.Text.Encoding]::UTF8)
} catch {
    [System.IO.File]::WriteAllText($logFile, "ERR $_`n", [System.Text.Encoding]::UTF8)
    exit 1
}
