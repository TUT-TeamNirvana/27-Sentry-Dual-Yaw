param(
 [Parameter(Mandatory)][ValidateSet('Build','Test','Backup','FlashChassis','FlashGimbal','RTT','Capture','Viewer')][string]$Action,
 [ValidateSet('Debug','Gimbal-Debug','Gimbal-Vision-Debug')][string]$Preset='Debug',
 [ValidateRange(0,2)][int]$Channel=0,
 [ValidateRange(1,300)][int]$Seconds=10,
 [ValidatePattern('^[0-9a-fA-F]{8}-[0-9a-fA-F]{8}-[0-9a-fA-F]{8}$')][string]$ExpectedUid
)
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot
$tc='D:/Codex/toolchains/stm32'
$gcc="$tc/gcc/xpack-arm-none-eabi-gcc-13.3.1-1.1/bin"
$cmake="$tc/cmake/cmake-3.31.11-windows-x86_64/bin/cmake.exe"
$ocdRoot="$tc/openocd/xpack-openocd-0.12.0-7"
$openocd="$ocdRoot/bin/openocd.exe"
$scripts="$ocdRoot/openocd/scripts"
$env:PATH="$gcc;$tc/ninja;"+$env:PATH
$build=Join-Path $root 'build'
if (!(Test-Path $build)) { throw 'The authorized build directory must exist.' }
if (((Get-Item $root).Attributes -band [IO.FileAttributes]::ReparsePoint) -or ((Get-Item $build).Attributes -band [IO.FileAttributes]::ReparsePoint)) { throw 'Root/build must not be a reparse point.' }
$env:TMP=$build; $env:TEMP=$build
function Run([string]$Exe,[string[]]$Arguments) {
 & $Exe @Arguments
 if ($LASTEXITCODE -ne 0) { throw "$Exe failed: $LASTEXITCODE" }
}
function Build-Firmware {
 Run $cmake @('--preset',$Preset,'-DCMAKE_EXPORT_COMPILE_COMMANDS=ON')
 Run $cmake @('--build','--preset',$Preset,'--parallel','4')
}
function Backup-Flash([string]$FlashElf='') {
 $stamp=Get-Date -Format 'yyyyMMdd-HHmmss-fff'
 $backup=(Join-Path $build "flash-before-$stamp.bin").Replace('\','/')
 $cfg=Join-Path $build "backup-$stamp.cfg"
 $body=@'
init
set target [target current]
set original_state [$target curstate]
# After attach the core may briefly report a transitional state; halt before
# deciding whether to resume later.
set was_running [expr {$original_state eq "running"}]
set result [catch {
    halt
    set words [read_memory 0x1fff7a10 32 3]
 set uid [format "%08x-%08x-%08x" [lindex $words 0] [lindex $words 1] [lindex $words 2]]
 echo "MCU_UID=$uid"
 set expected {EXPECTED_UID}
 if {$expected ne "" && ![string equal -nocase $expected $uid]} {error "MCU UID mismatch"}
 set flash_kib [lindex [read_memory 0x1fff7a22 16 1] 0]
 if {$flash_kib < 128 || $flash_kib > 2048} {error "Invalid flash size"}
 set size [expr {$flash_kib * 1024}]
 echo "FLASH_SIZE_KIB=$flash_kib"
 dump_image {BACKUP_PATH} 0x08000000 $size
 if {[file size {BACKUP_PATH}] != $size} {error "Flash backup length mismatch"}
 set f [open {BACKUP_PATH.identity.txt} w]
 puts $f "MCU_UID=$uid\nFLASH_SIZE_BYTES=$size"
 close $f
 set hash [exec certutil -hashfile {BACKUP_PATH} SHA256]
 set f [open {BACKUP_PATH.sha256} w]
 puts $f $hash
 close $f
} message]
set restored [catch {if {$was_running} {resume}} restore_error]
if {$restored} {error "CPU state restore failed: $restore_error"}
if {$result} {error $message}
FLASH_COMMAND
shutdown
'@
 $flashCommand=''
 if ($FlashElf) {$flashCommand='program {'+$FlashElf.Replace('\','/')+'} verify reset'}
 $body.Replace('EXPECTED_UID',$ExpectedUid).Replace('BACKUP_PATH',$backup).Replace('FLASH_COMMAND',$flashCommand) | Set-Content $cfg -Encoding utf8
 Run $openocd @('-s',$scripts,'-f',(Join-Path $root 'openocd_dap.cfg'),'-f',$cfg)
 $identity=Get-Content "$backup.identity.txt" -Raw
 $size=[long]([regex]::Match($identity,'FLASH_SIZE_BYTES=(\d+)').Groups[1].Value)
 if ((Get-Item $backup).Length -ne $size) { throw 'Flash backup length mismatch.' }
 $hash=Get-FileHash $backup -Algorithm SHA256
 Write-Host "Flash backup: $backup SHA256=$($hash.Hash)"
}
Push-Location $root
try {
 switch ($Action) {
 Build { Build-Firmware }
 Test {
  $hostGcc=Join-Path $build 'w64devkit/bin/gcc.exe'
  if (!(Test-Path $hostGcc)) { throw "Missing host C compiler: $hostGcc" }
  $env:PATH=(Split-Path $hostGcc)+';'+$env:PATH
  foreach ($suite in @('control','board_link','vision_protocol','vision_scan','pc')) {
   & (Join-Path $root "tests/$suite/run.ps1") -Compiler $hostGcc
   if ($LASTEXITCODE -ne 0) { throw "Test failed: $suite" }
  }
 }
 Backup { Backup-Flash }
 FlashChassis {
  if ($Preset -ne 'Debug') { throw 'FlashChassis only accepts Debug (CHASSIS lower board).' }
  if (!$ExpectedUid) {throw 'Flash requires -ExpectedUid from Backup and physical CHASSIS board confirmation.'}
  Build-Firmware
  $cache=Get-Content (Join-Path $build 'Debug/CMakeCache.txt') -Raw
  if ($cache -notmatch '(?m)^ROBOT_BOARD_ROLE:STRING=CHASSIS\r?$') { throw 'Refusing flash: role is not CHASSIS.' }
  $elf=Join-Path $build 'Debug/StandardRobotpp_master.elf'
  if (!(Test-Path $elf)) { throw "Missing ELF: $elf" }
  Backup-Flash -FlashElf $elf
  Get-FileHash $elf -Algorithm SHA256
 }
 FlashGimbal {
  if ($Preset -notin @('Gimbal-Debug','Gimbal-Vision-Debug')) {
   throw 'FlashGimbal only accepts Gimbal-Debug or Gimbal-Vision-Debug.'
  }
  if (!$ExpectedUid) {throw 'Flash requires -ExpectedUid from a live probe UID read and physical GIMBAL board confirmation.'}
  Build-Firmware
  $cache=Get-Content (Join-Path $build "$Preset/CMakeCache.txt") -Raw
  if ($cache -notmatch '(?m)^ROBOT_BOARD_ROLE:STRING=GIMBAL\r?$') { throw 'Refusing flash: role is not GIMBAL.' }
  $elf=Join-Path $build "$Preset/StandardRobotpp_master.elf"
  if (!(Test-Path $elf)) { throw "Missing ELF: $elf" }
  # Wireless DAP often drops during a full 1 MiB dump; verify UID then program.
  $stamp=Get-Date -Format 'yyyyMMdd-HHmmss-fff'
  $cfg=Join-Path $build "flash-gimbal-$stamp.cfg"
  $elfUnix=$elf.Replace('\','/')
  $cfgBody=@"
init
halt
set words [read_memory 0x1fff7a10 32 3]
set uid [format "%08x-%08x-%08x" [lindex `$words 0] [lindex `$words 1] [lindex `$words 2]]
echo "MCU_UID=`$uid"
if {![string equal -nocase `$uid {$ExpectedUid}]} {error "MCU UID mismatch"}
program {$elfUnix} verify reset
shutdown
"@
  [IO.File]::WriteAllText($cfg, $cfgBody, [Text.UTF8Encoding]::new($false))
  Run $openocd @('-s',$scripts,'-f',(Join-Path $root 'openocd_dap.cfg'),'-f',$cfg)
  Get-FileHash $elf -Algorithm SHA256
 }
 RTT { Run $openocd @('-s',$scripts,'-f',(Join-Path $root 'openocd_dap.cfg'),'-f',(Join-Path $root 'openocd_pid_rtt.cfg')) }
 Capture {
  $tcp=[Net.Sockets.TcpClient]::new()
  $output=Join-Path $build ("rtt-ch$Channel-"+[guid]::NewGuid().ToString('N')+'.log')
  $file=[IO.File]::Open($output,[IO.FileMode]::CreateNew)
  try {
   $tcp.Connect('127.0.0.1',(9090+$Channel)); $stream=$tcp.GetStream()
   $buffer=[byte[]]::new(8192); $deadline=[DateTime]::UtcNow.AddSeconds($Seconds)
   while ([DateTime]::UtcNow -lt $deadline) {
    if ($tcp.Client.Poll(0,[Net.Sockets.SelectMode]::SelectRead) -and $tcp.Available -eq 0) {throw 'RTT server disconnected before capture completed.'}
    if ($stream.DataAvailable) {
     $count=$stream.Read($buffer,0,$buffer.Length)
     if ($count -eq 0) { break }
     $file.Write($buffer,0,$count)
    } else { Start-Sleep -Milliseconds 20 }
   }
  } finally { $file.Dispose(); $tcp.Dispose() }
  if ((Get-Item $output).Length -eq 0) { throw "No data on channel $Channel; log: $output" }
  Write-Host "RTT channel $Channel saved: $output ($((Get-Item $output).Length) bytes)"
  if ($Channel -eq 0) {Get-Content $output -TotalCount 12}
 }
 Viewer { & (Join-Path $root 'start_rtt_viewer.ps1') }
 }
} finally { Pop-Location }
