# USB stick fill-and-verify capacity test (catches fake-capacity sticks). Windows PowerShell 5.1.
#   1) -Mode write   fills the free space with seeded random data in <Drive>:\_captest (existing files untouched)
#   2) eject, unplug, replug (so the read-back comes from the stick, not the RAM cache)
#   3) -Mode verify  must print bad=0;  4) -Mode clean removes _captest
# 12-13: the generic "General UDisk" 14.6 GB stick failed (ok=28 bad=907: writes wrapped onto the FAT).
param([Parameter(Mandatory)][ValidateSet('write','verify','clean')][string]$Mode, [string]$Drive = 'D')
$ErrorActionPreference = 'Stop'
$Dir = "${Drive}:\_captest"
$chunk = 16MB; $perFile = 32
function Fill($buf, $seed) { (New-Object System.Random $seed).NextBytes($buf) }
$buf = New-Object byte[] $chunk; $rd = New-Object byte[] $chunk
if ($Mode -eq 'write') {
    New-Item -ItemType Directory -Force $Dir | Out-Null
    $f = 0; $sw = [Diagnostics.Stopwatch]::StartNew(); $total = 0
    while ($true) {
        $free = (Get-Volume -DriveLetter $Drive).SizeRemaining
        $n = [math]::Min($perFile, [math]::Floor(($free - 32MB) / $chunk))
        if ($n -lt 1) { break }
        $fs = New-Object IO.FileStream -ArgumentList ([string]("$Dir\t{0:D4}.bin" -f $f)), ([IO.FileMode]::Create), ([IO.FileAccess]::Write), ([IO.FileShare]::None), ([int]1MB), ([IO.FileOptions]::WriteThrough)
        for ($i = 0; $i -lt $n; $i++) { Fill $buf ($f * 1000 + $i); $fs.Write($buf, 0, $chunk) }
        $fs.Flush($true); $fs.Close(); $total += $n
        "{0} wrote file {1} ({2} chunks), {3:N1} MB/s" -f (Get-Date -Format HH:mm:ss), $f, $n, ($total * 16 / $sw.Elapsed.TotalSeconds)
        $f++
    }
    "WRITE DONE: $f files, {0:N2} GB. Now eject, unplug, replug, then run -Mode verify." -f ($total * 16 / 1024)
}
elseif ($Mode -eq 'verify') {
    $bad = 0; $ok = 0
    foreach ($file in Get-ChildItem "$Dir\t*.bin" | Sort-Object Name) {
        $f = [int]$file.BaseName.Substring(1)
        $fs = [IO.File]::OpenRead($file.FullName); $i = 0
        while (($got = $fs.Read($rd, 0, $chunk)) -gt 0) {
            while ($got -lt $chunk) { $m = $fs.Read($rd, $got, $chunk - $got); if ($m -le 0) { break }; $got += $m }
            Fill $buf ($f * 1000 + $i)
            if (-not [Linq.Enumerable]::SequenceEqual([byte[]]$buf, [byte[]]$rd)) { $bad++; "BAD chunk file $f idx $i" } else { $ok++ }
            $i++
        }
        $fs.Close()
    }
    "VERIFY DONE: ok=$ok bad=$bad ({0:N2} GB checked) -> {1}" -f ($ok * 16 / 1024), $(if ($bad -eq 0 -and $ok -gt 0) { 'PASS' } else { 'FAIL: do not trust this stick' })
}
else { Remove-Item -Recurse -Force $Dir; "cleaned" }
