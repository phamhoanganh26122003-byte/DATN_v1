param([ValidateSet('chu_c','stm32','quy_dao')][string]$Mode='chu_c',[string]$Csv='')
$ErrorActionPreference='Stop'
$Root=Split-Path -Parent $PSScriptRoot
$Results=Join-Path $Root 'results'
$Lock=Join-Path $Results '.khoa_matlab.json'
$Guard=Join-Path $Results '.launch_guard'
New-Item -ItemType Directory -Force -Path $Results | Out-Null
function Find-MatlabExe {
 if ($env:MATLAB_EXE -and (Test-Path -LiteralPath $env:MATLAB_EXE -PathType Leaf)) { return $env:MATLAB_EXE }
 $cmd = Get-Command matlab.exe -ErrorAction SilentlyContinue | Select-Object -First 1
 if ($cmd -and (Test-Path -LiteralPath $cmd.Source -PathType Leaf)) { return $cmd.Source }
 $regRoots = @('HKLM:\SOFTWARE\MathWorks\MATLAB','HKCU:\SOFTWARE\MathWorks\MATLAB')
 foreach ($rr in $regRoots) {
  if (Test-Path $rr) {
   $vers = Get-ChildItem -Path $rr -ErrorAction SilentlyContinue | Sort-Object PSChildName -Descending
   foreach ($v in $vers) {
    $mr = (Get-ItemProperty -Path $v.PSPath -Name 'MATLABROOT' -ErrorAction SilentlyContinue).MATLABROOT
    if ($mr) {
     $cand = Join-Path $mr 'bin\matlab.exe'
     if (Test-Path -LiteralPath $cand -PathType Leaf) { return $cand }
    }
   }
  }
 }
 $drives = Get-PSDrive -PSProvider FileSystem | Where-Object { $_.Root -match '^[A-Za-z]:\\$' } | Select-Object -ExpandProperty Root
 $patterns = @('Program Files\MATLAB\R*\bin\matlab.exe','Program Files (x86)\MATLAB\R*\bin\matlab.exe','MATLAB\R*\bin\matlab.exe','matlab*\bin\matlab.exe')
 $found = @()
 foreach ($drv in $drives) {
  foreach ($pat in $patterns) {
   $found += Get-ChildItem -Path (Join-Path $drv $pat) -ErrorAction SilentlyContinue
  }
 }
 if ($found) {
  return ($found | Sort-Object FullName -Descending | Select-Object -First 1).FullName
 }
 throw "Khong tim thay MATLAB (matlab.exe). Hay cai dat MATLAB (khuyen nghi R2021b-R2024b) hoac dat bien moi truong MATLAB_EXE tro toi ...\bin\matlab.exe."
}

$stream=$null
try {
 $stream=[IO.File]::Open($Guard,[IO.FileMode]::OpenOrCreate,[IO.FileAccess]::ReadWrite,[IO.FileShare]::None)
 if (Test-Path -LiteralPath $Lock) {
  $k=Get-Content -LiteralPath $Lock -Raw | ConvertFrom-Json
  if ($k.pid -gt 0) { $p=Get-Process -Id $k.pid -ErrorAction SilentlyContinue; if ($p -and $p.ProcessName -match 'MATLAB') { throw "MATLAB PID $($k.pid) is active. Keep one session; close it normally first." } }
 }
 # Check parent and worker MATLABs; never stop somebody else's session.
 $other=Get-Process -Name MATLAB -ErrorAction SilentlyContinue
 if ($other) { throw 'MATLAB is already open. Close it normally before launching v2; no parallel session started.' }
 if ($Csv -and -not (Test-Path -LiteralPath $Csv -PathType Leaf)) { throw "Missing file: $Csv" }
 if ($Mode -eq 'quy_dao' -and -not $Csv) { throw 'Keo tha file Excel quy dao vao 01_MO_PHONG_LQG.cmd' }
 $tag=$Mode;if ($Csv) {$tag=$Mode+'_'+(([IO.Path]::GetFileNameWithoutExtension($Csv)) -replace '[^A-Za-z0-9_-]','_')}
 $run=Join-Path $Results ((Get-Date -Format 'yyyyMMdd_HHmmss_fff')+'_'+$tag)
 New-Item -ItemType Directory -Path $run -Force | Out-Null
 $escRoot=$Root.Replace("'","''");$escRun=$run.Replace("'","''")
 $arg='';if ($Csv) {$arg=",'"+(Resolve-Path -LiteralPath $Csv).Path.Replace("'","''")+"'"}
 $code="addpath(fullfile('$escRoot','sim'));v2_entry('$Mode','$escRun'$arg);"
 @{pid=0;mode=$Mode;outdir=$run;time=(Get-Date).ToString('o')} | ConvertTo-Json | Set-Content -LiteralPath $Lock
 $matlab=Find-MatlabExe
 Write-Host "Su dung MATLAB: $matlab"
 $p=Start-Process -FilePath $matlab -ArgumentList @('-softwareopengl','-nosplash','-sd',('"'+$Root+'"'),'-logfile',('"'+(Join-Path $run 'startup.log')+'"'),'-r',('"'+$code+'"')) -PassThru
 Write-Host "MATLAB GUI started. Results: $run"
 # Keep startup guard until v2_entry has taken ownership or process actually exits.
 for ($i=0;$i -lt 900;$i++) {
  Start-Sleep -Seconds 1
  if (Test-Path -LiteralPath $Lock) {$k=Get-Content -LiteralPath $Lock -Raw | ConvertFrom-Json;if ($k.pid -gt 0) {break}}
  if (-not (Get-Process -Name MATLAB -ErrorAction SilentlyContinue)) {
   'MATLAB exited before v2_entry; inspect Windows Application events and startup.log.' | Set-Content -LiteralPath (Join-Path $run 'XONG_LOI.txt')
   break
  }
 }
} catch { if ($run -and (Test-Path -LiteralPath $run)) { $_ | Out-String | Set-Content -LiteralPath (Join-Path $run 'XONG_LOI.txt') }; Write-Host $_ -ForegroundColor Red; Read-Host 'Enter to close' }
finally { if ($stream) {$stream.Dispose()} }

