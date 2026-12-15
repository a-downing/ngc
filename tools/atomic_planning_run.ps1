param(
    [ValidateSet(1, 50)][int]$Rate = 50,
    [int]$Seconds = 86400
)

$ErrorActionPreference = 'Stop'
$dir = (Resolve-Path build/atomic/runs).Path
$exe = (Resolve-Path build/atomic/bin/ngc_simulation_diagnostic.exe).Path
foreach ($name in '3600','1828.8','adaptive','adaptive_pockets','linear','gentle','100k','full') {
    $base = Join-Path $dir "$Rate-$name"
    if (Test-Path -LiteralPath "$base.log") { throw "Existing run $base" }
    $arguments = @("$name.nc", $Seconds, $Rate, '--smoother=velocity-targeted', '--mode=spatial')
    $process = Start-Process -FilePath $exe -WorkingDirectory $dir -WindowStyle Hidden -PassThru `
        -RedirectStandardOutput "$base.log" -RedirectStandardError "$base.trace" -ArgumentList $arguments
    $peak = 0
    while (!$process.WaitForExit(50)) {
        $process.Refresh()
        if (!$process.HasExited) { $peak = [Math]::Max([long]$peak, $process.PeakWorkingSet64) }
    }
    $process.WaitForExit()
    if (!$peak) { throw "Missing peak working set for $name" }
    "$name $peak" | Set-Content -Encoding ASCII "$base.rss"
    Get-Content "$base.log" -Tail 2
    if (!(Select-String -Path "$base.log" -Pattern '^final status=(Stopped|Completed) ' -Quiet)) {
        Write-Warning "Check $base.trace and $base.log for a diagnostic failure"
    }
}
