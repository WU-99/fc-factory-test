#requires -Version 5.1
<#
.SYNOPSIS
  飞控真机验证脚本（MSP v1 / Betaflight 兼容固件）

.DESCRIPTION
  通过 USB 虚拟串口直连飞控，以只读命令验证 MSP 协议与数值换算：
    固件/板卡信息、IMU 静态零偏与噪声、姿态输出、气压计、电源遥测；可选 RC、黑匣子、SD 卡。
  需要人工配合或高危的操作放在开关后面：
    -Attitude   6 秒倾斜飞控板，验证姿态随动
    -AccCal     水平静置后执行加速度计校准（会改变飞控校准数据）
    -Blackbox   检查板载 Flash 黑匣子（MSP_DATAFLASH_SUMMARY 70 / MSP_BLACKBOX_CONFIG 80）
    -SdCard     检查 SD 卡在位与文件系统就绪（MSP_SDCARD_SUMMARY 79）
    -MotorTest  电机输出测试：全部电机同时输出，由飞控 RPM 遥测（MSP_MOTOR_TELEMETRY 139 或
                MSP_ESC_SENSOR_DATA 134）自动判定；有电机 RPM 不达标时自动逐路定位（必须先拆桨，
                飞控须开启双向 DShot / ESC 遥测）。非交互终端可用 -MotorConfirm PROPS-OFF 跳过确认

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File verify-fc.ps1 -Port COM6

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File verify-fc.ps1 -Attitude -AccCal -Blackbox -SdCard -MotorTest -MotorConfirm PROPS-OFF
#>
[CmdletBinding()]
param(
  [string]$Port = '',
  [int]$Baud = 115200,
  [int]$ImuFrames = 50,
  [double]$GyroBiasMax = 3.0,
  [double]$GyroNoiseMax = 1.0,
  [double]$AccMin = 0.85,
  [double]$AccMax = 1.15,
  [switch]$Attitude,
  [switch]$AccCal,
  [switch]$Rc,
  [switch]$BaroResponse,
  [double]$BaroNoiseMaxCm = 20.0,
  [double]$BaroDeltaMinCm = 200.0,
  [int]$BaroFrames = 30,
  [switch]$Blackbox,
  [switch]$SdCard,
  [switch]$MotorTest,
  [int]$MotorCount = 4,
  [int]$MotorPercent = 10,
  [int]$MotorRpmMin = 500,
  [int]$MotorSpinMs = 2000,
  [int]$MotorEachMs = 1200,
  [string]$MotorConfirm = '',
  [string]$OutFile = ''
)

$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

$script:Lines = New-Object System.Collections.Generic.List[string]
$script:Stats = @{ Pass = 0; Fail = 0; Info = 0; Skip = 0 }
$script:sp = $null

# ───────────────────────── 输出 ─────────────────────────
function Say {
  param([string]$Text = '', [string]$Color = 'Gray')
  Write-Host $Text -ForegroundColor $Color
  $script:Lines.Add($Text)
}
function Section {
  param([string]$Title)
  Say ''
  Say ('── ' + $Title + ' ' + ('─' * [Math]::Max(2, 56 - $Title.Length))) 'DarkCyan'
}
function Result {
  param([string]$Status, [string]$Name, [string]$Detail)
  switch ($Status) {
    'PASS' { $color = 'Green'; $script:Stats.Pass++ }
    'FAIL' { $color = 'Red'; $script:Stats.Fail++ }
    'WARN' { $color = 'Yellow'; $script:Stats.Info++ }
    'SKIP' { $color = 'DarkGray'; $script:Stats.Skip++ }
    default { $color = 'Cyan'; $script:Stats.Info++ }
  }
  Say ('[{0}] {1} — {2}' -f $Status, $Name, $Detail) $color
}

# ───────────────────────── MSP 协议 ─────────────────────────
function New-MspFrame {
  param([int]$Cmd, [byte[]]$Payload = @())
  if ($null -eq $Payload) { $Payload = @() }
  $len = $Payload.Length
  $crc = $len -bxor $Cmd
  $list = New-Object System.Collections.Generic.List[byte]
  $list.Add([byte]0x24); $list.Add([byte]0x4D); $list.Add([byte]0x3C)
  $list.Add([byte]$len); $list.Add([byte]$Cmd)
  foreach ($b in $Payload) { $list.Add([byte]$b); $crc = $crc -bxor $b }
  $list.Add([byte]($crc -band 0xFF))
  return $list.ToArray()
}

function Send-Msp {
  param([int]$Cmd, [byte[]]$Payload = @())
  if ($null -eq $Payload) { $Payload = @() }
  $frame = New-MspFrame -Cmd $Cmd -Payload $Payload
  $script:sp.Write($frame, 0, $frame.Length)
}

function Get-Crc8DvbS2 {
  param([byte[]]$B, [int]$Start, [int]$End)
  $crc = 0
  for ($i = $Start; $i -lt $End; $i++) {
    $crc = $crc -bxor [int]$B[$i]
    for ($bit = 0; $bit -lt 8; $bit++) {
      if (($crc -band 0x80) -ne 0) { $crc = (($crc -shl 1) -band 0xFF) -bxor 0xD5 } else { $crc = ($crc -shl 1) -band 0xFF }
    }
  }
  return [int]$crc
}

function New-Msp2Frame {
  param([int]$Cmd, [byte[]]$Payload = @())
  if ($null -eq $Payload) { $Payload = @() }
  $len = $Payload.Length
  $frame = New-Object byte[] ($len + 9)
  $frame[0] = 0x24; $frame[1] = 0x58; $frame[2] = 0x3C; $frame[3] = 0
  $frame[4] = [byte]($Cmd -band 0xFF); $frame[5] = [byte](($Cmd -shr 8) -band 0xFF)
  $frame[6] = [byte]($len -band 0xFF); $frame[7] = [byte](($len -shr 8) -band 0xFF)
  for ($i = 0; $i -lt $len; $i++) { $frame[8 + $i] = $Payload[$i] }
  $frame[8 + $len] = [byte](Get-Crc8DvbS2 -B $frame -Start 3 -End (8 + $len))
  return ,$frame
}

function Invoke-Msp2 {
  param([int]$Cmd, [byte[]]$Payload = @(), [int]$TimeoutMs = 600, [int]$Retries = 0)
  if ($null -eq $Payload) { $Payload = @() }
  for ($attempt = 0; $attempt -le $Retries; $attempt++) {
    $frame = New-Msp2Frame -Cmd $Cmd -Payload $Payload
    try { $script:sp.DiscardInBuffer() } catch {}
    $script:sp.Write($frame, 0, $frame.Length)
    $deadline = [DateTime]::Now.AddMilliseconds($TimeoutMs)
    $buf = New-Object System.Collections.Generic.List[byte]
    while ([DateTime]::Now -lt $deadline) {
      if ($script:sp.BytesToRead -gt 0) {
        $tmp = New-Object byte[] 512
        $want = [Math]::Min($tmp.Length, $script:sp.BytesToRead)
        $n = $script:sp.Read($tmp, 0, $want)
        for ($i = 0; $i -lt $n; $i++) { $buf.Add($tmp[$i]) }
        $a = $buf.ToArray()
        for ($s = 0; $s -le $a.Length - 9; $s++) {
          if ($a[$s] -eq 0x24 -and $a[$s + 1] -eq 0x58 -and ($a[$s + 2] -eq 0x3E -or $a[$s + 2] -eq 0x21)) {
            $cmdR = ([int]$a[$s + 4] -bor ([int]$a[$s + 5] -shl 8))
            $len = ([int]$a[$s + 6] -bor ([int]$a[$s + 7] -shl 8))
            $total = $len + 9
            if ($a.Length -ge $s + $total) {
              $crc = Get-Crc8DvbS2 -B $a -Start ($s + 3) -End ($s + $total - 1)
              if ($crc -eq [int]$a[$s + $total - 1]) {
                if ($a[$s + 2] -eq 0x3E -and $cmdR -eq $Cmd) {
                  $pl = New-Object byte[] $len
                  if ($len -gt 0) { [Array]::Copy($a, $s + 8, $pl, 0, $len) }
                  return ,$pl
                }
              }
            }
          }
        }
      } else {
        Start-Sleep -Milliseconds 5
      }
    }
  }
  return $null
}

function Invoke-Msp {
  param([int]$Cmd, [byte[]]$Payload = @(), [int]$TimeoutMs = 600, [int]$Retries = 1)
  if ($null -eq $Payload) { $Payload = @() }
  for ($attempt = 0; $attempt -le $Retries; $attempt++) {
    $frame = New-MspFrame -Cmd $Cmd -Payload $Payload
    try { $script:sp.DiscardInBuffer() } catch {}
    $script:sp.Write($frame, 0, $frame.Length)
    $deadline = [DateTime]::Now.AddMilliseconds($TimeoutMs)
    $buf = New-Object System.Collections.Generic.List[byte]
    while ([DateTime]::Now -lt $deadline) {
      if ($script:sp.BytesToRead -gt 0) {
        $tmp = New-Object byte[] 512
        $want = [Math]::Min($tmp.Length, $script:sp.BytesToRead)
        $n = $script:sp.Read($tmp, 0, $want)
        for ($i = 0; $i -lt $n; $i++) { $buf.Add($tmp[$i]) }
        $a = $buf.ToArray()
        for ($s = 0; $s -le $a.Length - 6; $s++) {
          if ($a[$s] -eq 0x24 -and $a[$s + 1] -eq 0x4D -and ($a[$s + 2] -eq 0x3E -or $a[$s + 2] -eq 0x21)) {
            $len = $a[$s + 3]
            $cmdR = $a[$s + 4]
            $total = $len + 6
            if ($a.Length -ge $s + $total) {
              $crc = 0
              for ($k = $s + 3; $k -lt $s + $total - 1; $k++) { $crc = $crc -bxor $a[$k] }
              if (($crc -band 0xFF) -eq $a[$s + $total - 1]) {
                if ($a[$s + 2] -eq 0x3E -and $cmdR -eq $Cmd) {
                  $pl = New-Object byte[] $len
                  if ($len -gt 0) { [Array]::Copy($a, $s + 5, $pl, 0, $len) }
                  return ,$pl
                }
              }
            }
          }
        }
      } else {
        Start-Sleep -Milliseconds 5
      }
    }
  }
  return $null
}

# ───────────────────────── 数据转换 ─────────────────────────
function Get-I16 {
  param([byte[]]$B, [int]$O)
  $v = [int]$B[$O] -bor ([int]$B[$O + 1] -shl 8)
  if ($v -ge 32768) { $v -= 65536 }
  return $v
}
function Get-U16 {
  param([byte[]]$B, [int]$O)
  return ([int]$B[$O] -bor ([int]$B[$O + 1] -shl 8))
}
function Get-I32 {
  param([byte[]]$B, [int]$O)
  return [BitConverter]::ToInt32($B, $O)
}
function Get-U32 {
  param([byte[]]$B, [int]$O)
  return ([uint32]$B[$O] -bor ([uint32]$B[$O + 1] -shl 8) -bor ([uint32]$B[$O + 2] -shl 16) -bor ([uint32]$B[$O + 3] -shl 24))
}
function Get-Ascii {
  param([byte[]]$B, [int]$O, [int]$N)
  if ($N -le 0) { return '' }
  return [System.Text.Encoding]::ASCII.GetString($B, $O, $N)
}
function Format-Hex {
  param([byte[]]$B)
  if ($null -eq $B -or $B.Length -eq 0) { return '' }
  return (($B | ForEach-Object { $_.ToString('X2') }) -join ' ')
}
function Get-MeanStd {
  param([System.Collections.Generic.List[double]]$Values)
  $n = $Values.Count
  $sum = 0.0
  foreach ($v in $Values) { $sum += $v }
  $mean = $sum / $n
  $sq = 0.0
  foreach ($v in $Values) { $sq += ($v - $mean) * ($v - $mean) }
  $std = 0.0
  if ($n -gt 1) { $std = [Math]::Sqrt($sq / ($n - 1)) }
  return [PSCustomObject]@{ Mean = $mean; Std = $std }
}
function Get-SerialPortCandidates {
  $out = @()
  try {
    $pnp = Get-PnpDevice -Class Ports -ErrorAction SilentlyContinue | Where-Object { $_.Status -eq 'OK' -and $_.FriendlyName -match '\(COM(\d+)\)' }
    foreach ($d in $pnp) {
      $m = [regex]::Match($d.FriendlyName, '\(COM(\d+)\)')
      $out += [PSCustomObject]@{ Port = ('COM' + $m.Groups[1].Value); Name = $d.FriendlyName }
    }
  } catch {}
  if ($out.Count -eq 0) {
    foreach ($p in [System.IO.Ports.SerialPort]::GetPortNames()) {
      $out += [PSCustomObject]@{ Port = $p; Name = '串口' }
    }
  }
  return $out
}

function Test-FcPort {
  param([string]$Name, [int]$Rate = 115200)
  $probe = $null
  try {
    $probe = New-Object System.IO.Ports.SerialPort($Name, $Rate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $probe.ReadTimeout = 300
    $probe.WriteTimeout = 300
    $probe.Open()
    Start-Sleep -Milliseconds 80
    [byte[]]$frame = New-MspFrame -Cmd 1 -Payload @()
    try { $probe.DiscardInBuffer() } catch {}
    $probe.Write($frame, 0, $frame.Length)
    $deadline = [DateTime]::Now.AddMilliseconds(500)
    $buf = New-Object System.Collections.Generic.List[byte]
    while ([DateTime]::Now -lt $deadline) {
      if ($probe.BytesToRead -gt 0) {
        $tmp = New-Object byte[] 128
        $n = $probe.Read($tmp, 0, [Math]::Min($tmp.Length, $probe.BytesToRead))
        for ($i = 0; $i -lt $n; $i++) { $buf.Add($tmp[$i]) }
        $a = $buf.ToArray()
        for ($s = 0; $s -le $a.Length - 6; $s++) {
          if ($a[$s] -eq 0x24 -and $a[$s + 1] -eq 0x4D -and $a[$s + 2] -eq 0x3E -and $a[$s + 4] -eq 0x01) {
            $l = $a[$s + 3]
            $total = $l + 6
            if ($l -ge 3 -and $a.Length -ge $s + $total) {
              $crc = 0
              for ($k = $s + 3; $k -lt $s + $total - 1; $k++) { $crc = $crc -bxor $a[$k] }
              if (($crc -band 0xFF) -eq $a[$s + $total - 1]) { return $true }
            }
          }
        }
      } else {
        Start-Sleep -Milliseconds 5
      }
    }
    return $false
  } catch {
    return $false
  } finally {
    if ($null -ne $probe) {
      try { if ($probe.IsOpen) { $probe.Close() } } catch {}
    }
  }
}

function New-MotorPayload {
  param([int[]]$ActiveMotors, [int]$Value)
  $payload = New-Object byte[] 16
  for ($i = 0; $i -lt 8; $i++) {
    $v = 0
    if ($ActiveMotors -contains ($i + 1)) { $v = $Value }
    $payload[$i * 2] = [byte]($v -band 0xFF)
    $payload[$i * 2 + 1] = [byte](($v -shr 8) -band 0xFF)
  }
  return ,$payload
}

function Convert-MotorTelemetry {
  param([byte[]]$B)
  if ($null -eq $B -or $B.Length -lt 1) { return $null }
  $n = [int]$B[0]
  if ($n -eq 0 -or $B.Length -lt (1 + $n * 13)) { return $null }
  $out = @()
  for ($i = 0; $i -lt $n; $i++) {
    $o = 1 + $i * 13
    $out += [PSCustomObject]@{
      Rpm     = [double](Get-U32 $B $o)
      Invalid = (Get-U16 $B ($o + 4))
      Temp    = [int]$B[$o + 6]
      Voltage = (Get-U16 $B ($o + 7)) / 100.0
      Current = (Get-U16 $B ($o + 9)) / 100.0
    }
  }
  return ,$out
}

function Convert-EscSensorData {
  param([byte[]]$B)
  if ($null -eq $B -or $B.Length -lt 1) { return $null }
  $n = [int]$B[0]
  if ($n -eq 0 -or $B.Length -lt (1 + $n * 3)) { return $null }
  $out = @()
  for ($i = 0; $i -lt $n; $i++) {
    $o = 1 + $i * 3
    $out += [PSCustomObject]@{ Rpm = [double](Get-U16 $B ($o + 1)); Invalid = 0; Temp = [int]$B[$o]; Voltage = 0.0; Current = 0.0 }
  }
  return ,$out
}

function Get-MotorRpmSample {
  param([string]$Via, [int]$TimeoutMs = 150)
  if ($Via -eq 'ESC_SENSOR_DATA') {
    $b = Invoke-Msp -Cmd 134 -TimeoutMs $TimeoutMs -Retries 0
    if ($null -eq $b) { return $null }
    return (Convert-EscSensorData $b)
  }
  $b = Invoke-Msp -Cmd 139 -TimeoutMs $TimeoutMs -Retries 0
  if ($null -eq $b) { return $null }
  return (Convert-MotorTelemetry $b)
}

function Invoke-MotorSpinRpm {
  param([byte[]]$Payload, [int]$Millis = 1500, [string]$Via = 'MOTOR_TELEMETRY')
  [double[]]$max = @(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  $samples = 0
  $sw = [System.Diagnostics.Stopwatch]::StartNew()
  try {
    while ($sw.ElapsedMilliseconds -lt $Millis) {
      Send-Msp -Cmd 214 -Payload $Payload
      $r = Get-MotorRpmSample -Via $Via -TimeoutMs 150
      if ($null -ne $r -and $r.Count -gt 0) {
        $samples++
        for ($i = 0; $i -lt $r.Count -and $i -lt 8; $i++) {
          if ($r[$i].Rpm -gt $max[$i]) { $max[$i] = [double]$r[$i].Rpm }
        }
      }
      Start-Sleep -Milliseconds 50
    }
  } finally {
    $zero = New-Object byte[] 16
    try { Send-Msp -Cmd 214 -Payload $zero; Send-Msp -Cmd 214 -Payload $zero } catch {}
    $sw.Stop()
  }
  try { $script:sp.DiscardInBuffer() } catch {}
  return [PSCustomObject]@{ MaxRpm = $max; Samples = $samples }
}

# ───────────────────────── 主流程 ─────────────────────────
$exitCode = 0
Say ('FC 真机验证 · {0}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss')) 'White'

try {
  # 1. 选择并打开串口
  $portName = $Port
  if (-not $portName) {
    $cands = Get-SerialPortCandidates
    if ($cands.Count -eq 0) { throw '未发现可用串口：请检查 USB 数据线、驱动，确认飞控已正常上电（非 DFU 模式）' }
    if ($cands.Count -eq 1) {
      $portName = $cands[0].Port
      Say ('自动选择串口 {0}（{1}）' -f $portName, $cands[0].Name) 'DarkGray'
    } else {
      Say '扫描串口并自动识别飞控（MSP 握手）…' 'DarkGray'
      $found = $null
      foreach ($c in $cands) {
        if (Test-FcPort -Name $c.Port -Rate $Baud) { $found = $c; break }
      }
      if ($null -ne $found) {
        $portName = $found.Port
        Say ('自动识别到飞控：{0}（{1}）' -f $portName, $found.Name) 'DarkGray'
      } else {
        Say '未自动识别到飞控，可用串口：' 'White'
        foreach ($c in $cands) { Say ('  {0}  {1}' -f $c.Port, $c.Name) 'Gray' }
        $portName = (Read-Host '请输入要验证的串口（如 COM6）').Trim()
      }
    }
  }
  Say ('打开 {0} @ {1} bps …' -f $portName, $Baud) 'DarkGray'
  $script:sp = New-Object System.IO.Ports.SerialPort($portName, $Baud, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
  $script:sp.ReadTimeout = 500
  $script:sp.WriteTimeout = 500
  $script:sp.Open()
  Start-Sleep -Milliseconds 150
  $script:sp.DiscardInBuffer()

  # 2. 固件与板卡信息
  Section '固件与板卡信息'
  $api = Invoke-Msp -Cmd 1
  if ($null -eq $api -or $api.Length -lt 3) {
    Result 'FAIL' 'MSP_API_VERSION' '无响应：端口可能选错、飞控处于 DFU/CLI 模式，或固件不支持 MSP'
    throw '无法与飞控通信'
  }
  Result 'PASS' 'MSP_API_VERSION' ('协议 v{0} · MSP API {1}.{2}' -f $api[0], $api[1], $api[2])

  $variantRaw = Invoke-Msp -Cmd 2
  $variant = ''
  if ($null -ne $variantRaw) { $variant = (Get-Ascii $variantRaw 0 ([Math]::Min(4, $variantRaw.Length))).Trim([char]0) }
  if ($variant -match '^[A-Za-z0-9]{3,6}$') {
    Result 'PASS' 'MSP_FC_VARIANT' ('固件标识：{0}' -f $variant)
  } else {
    Result 'WARN' 'MSP_FC_VARIANT' ('异常响应：{0}' -f (Format-Hex $variantRaw))
  }

  $verRaw = Invoke-Msp -Cmd 3
  $fwVersion = '?'
  if ($null -ne $verRaw -and $verRaw.Length -ge 3) {
    $fwVersion = '{0}.{1}.{2}' -f $verRaw[0], $verRaw[1], $verRaw[2]
    $extra = ''
    if ($verRaw.Length -gt 4) {
      $slen = [int]$verRaw[3]
      if ($slen -gt 0 -and $verRaw.Length -ge (4 + $slen)) { $extra = '（附加版本串 ' + (Get-Ascii $verRaw 4 $slen) + '）' }
    }
    Result 'PASS' 'MSP_FC_VERSION' ('{0} {1}{2} · 响应 {3} 字节' -f $variant, $fwVersion, $extra, $verRaw.Length)
  } else {
    Result 'FAIL' 'MSP_FC_VERSION' ('响应异常：{0}' -f (Format-Hex $verRaw))
  }

  $boardRaw = Invoke-Msp -Cmd 4
  $boardDesc = ''
  if ($null -eq $boardRaw -or $boardRaw.Length -lt 8) {
    Result 'FAIL' 'MSP_BOARD_INFO' ('响应异常：{0}' -f (Format-Hex $boardRaw))
  } else {
    $boardId = (Get-Ascii $boardRaw 0 4).Trim([char]0)
    $hwRev = Get-U16 $boardRaw 4
    $parsed = $null
    foreach ($off in @(8, 7)) {
      $o = $off
      $strs = @()
      $ok = $true
      for ($k = 0; $k -lt 3; $k++) {
        if ($o -ge $boardRaw.Length) { $ok = $false; break }
        $n = [int]$boardRaw[$o]; $o++
        if ($n -eq 0 -or $n -gt 48 -or ($o + $n) -gt $boardRaw.Length) { $ok = $false; break }
        $s = Get-Ascii $boardRaw $o $n
        if ($s -notmatch '^[\x20-\x7E]+$') { $ok = $false; break }
        $strs += $s
        $o += $n
      }
      if ($ok) {
        $parsed = [PSCustomObject]@{ Target = $strs[0]; BoardName = $strs[1]; Manufacturer = $strs[2]; Offset = $off }
        break
      }
    }
    if ($null -ne $parsed) {
      $layout = '旧版布局（targetName 紧接 boardType）'
      if ($parsed.Offset -eq 8) { $layout = 'API 1.47 扩展布局（boardType 后多 1 字节）' }
      $boardDesc = '{0} / {1}' -f $parsed.BoardName, $parsed.Target
      Result 'PASS' 'MSP_BOARD_INFO' ('板卡ID {0} · 名称 {1} · Target {2} · 厂商 {3} · HW rev {4} · {5}' -f $boardId, $parsed.BoardName, $parsed.Target, $parsed.Manufacturer, $hwRev, $layout)
    } else {
      $boardDesc = $boardId
      Result 'WARN' 'MSP_BOARD_INFO' ('板卡ID {0}，字符串区无法解析，原始数据：{1}' -f $boardId, (Format-Hex $boardRaw))
    }
  }

  # 2b. 传感器型号（MSP2_SENSOR_CONFIG_ACTIVE 0x300A，API ≥ 1.46）
  $gyroModels = @('NONE','AUTO','MPU6050','L3GD20','MPU6000','MPU6500','MPU9250','ICM20601','ICM20602','ICM20608G','ICM20649','ICM20689','ICM42605','ICM42688P','BMI160','BMI270','LSM6DSO','LSM6DSV16X','IIM42653','ICM45605','ICM45686','ICM40609D','IIM42652','VIRTUAL')
  $baroModels = @('AUTO','NONE','BMP085','MS5611','BMP280','LPS','QMP6988','BMP388','DPS310','2SMPB_02B','LPS22DF','VIRTUAL')
  $sens = Invoke-Msp2 -Cmd 0x300A -TimeoutMs 600
  if ($null -eq $sens -or $sens.Length -lt 3) {
    Result 'INFO' '传感器型号' '未获取（MSP2_SENSOR_CONFIG_ACTIVE 无响应，需固件 MSP API ≥ 1.46）'
  } else {
    $gIdx = [int]$sens[0]
    $bIdx = [int]$sens[2]
    $gName = '未知'
    if ($gIdx -eq 0xFF) { $gName = '无（固件未包含陀螺仪支持）' }
    elseif ($gIdx -eq 0) { $gName = '未检测到' }
    elseif ($gIdx -lt $gyroModels.Count) { $gName = $gyroModels[$gIdx] }
    else { $gName = ('未知（{0}）' -f $gIdx) }
    $bName = '未知'
    if ($bIdx -eq 0xFF) { $bName = '无（固件未包含气压计支持）' }
    elseif ($bIdx -eq 1) { $bName = '未检测到' }
    elseif ($bIdx -lt $baroModels.Count) { $bName = $baroModels[$bIdx] }
    else { $bName = ('未知（{0}）' -f $bIdx) }
    if ($gIdx -ne 0xFF -and $gIdx -ne 0) {
      Result 'PASS' '陀螺仪型号' ('{0}（gyro_hardware={1}）' -f $gName, $gIdx)
    } else {
      Result 'WARN' '陀螺仪型号' ('{0}（gyro_hardware={1}）' -f $gName, $gIdx)
    }
    if ($bIdx -ne 0xFF -and $bIdx -ne 1) {
      Result 'PASS' '气压计型号' ('{0}（baro_hardware={1}）' -f $bName, $bIdx)
    } else {
      Result 'INFO' '气压计型号' ('{0}（baro_hardware={1}）' -f $bName, $bIdx)
    }
  }

  # 3. IMU 静态检查
  Section 'IMU 静态检查（陀螺仪 / 气压计型号见上方固件与板卡信息）'
  Say ('采集 {0} 帧 MSP_RAW_IMU（飞控保持静止）…' -f $ImuFrames) 'DarkGray'
  $gx = New-Object System.Collections.Generic.List[double]
  $gy = New-Object System.Collections.Generic.List[double]
  $gz = New-Object System.Collections.Generic.List[double]
  $axSum = 0.0; $aySum = 0.0; $azSum = 0.0
  $bad = 0
  for ($i = 0; $i -lt $ImuFrames; $i++) {
    $imu = Invoke-Msp -Cmd 102 -TimeoutMs 500
    if ($null -eq $imu -or $imu.Length -lt 12) { $bad++; continue }
    $axSum += (Get-I16 $imu 0) / 2048.0
    $aySum += (Get-I16 $imu 2) / 2048.0
    $azSum += (Get-I16 $imu 4) / 2048.0
    $gx.Add((Get-I16 $imu 6) / 16.4)
    $gy.Add((Get-I16 $imu 8) / 16.4)
    $gz.Add((Get-I16 $imu 10) / 16.4)
    Start-Sleep -Milliseconds 16
  }
  $n = $gx.Count
  if ($n -lt 10) {
    Result 'FAIL' 'IMU 静态检查' ('有效帧过少：{0}/{1}' -f $n, $ImuFrames)
  } else {
    $sx = Get-MeanStd $gx; $sy = Get-MeanStd $gy; $sz = Get-MeanStd $gz
    $bias = [Math]::Max([Math]::Abs($sx.Mean), [Math]::Max([Math]::Abs($sy.Mean), [Math]::Abs($sz.Mean)))
    $noise = [Math]::Max($sx.Std, [Math]::Max($sy.Std, $sz.Std))
    $amx = $axSum / $n; $amy = $aySum / $n; $amz = $azSum / $n
    $accG = [Math]::Sqrt($amx * $amx + $amy * $amy + $amz * $amz)
    Say ('  陀螺原始均值 (raw)：X {0:F1} · Y {1:F1} · Z {2:F1}（约定 16.4 raw = 1 °/s）' -f ($sx.Mean * 16.4), ($sy.Mean * 16.4), ($sz.Mean * 16.4)) 'DarkGray'
    Say ('  加速度原始均值 (raw)：X {0:F0} · Y {1:F0} · Z {2:F0}（约定 2048 raw = 1 g，幅值 {3:F3} g）' -f ($amx * 2048), ($amy * 2048), ($amz * 2048), $accG) 'DarkGray'
    if ($bad -gt 0) { Say ('  注意：有 {0} 帧未收到响应' -f $bad) 'DarkGray' }
    if ($bias -le $GyroBiasMax) { Result 'PASS' '陀螺零偏' ('{0:F2} °/s（上限 {1} °/s）' -f $bias, $GyroBiasMax) }
    else { Result 'FAIL' '陀螺零偏' ('{0:F2} °/s（上限 {1} °/s）' -f $bias, $GyroBiasMax) }
    if ($noise -le $GyroNoiseMax) {
      Result 'PASS' '陀螺噪声 σ' ('{0:F2} °/s（上限 {1} °/s，{2} 帧）' -f $noise, $GyroNoiseMax, $n)
    } else {
      Result 'FAIL' '陀螺噪声 σ' ('{0:F2} °/s（上限 {1} °/s，{2} 帧）' -f $noise, $GyroNoiseMax, $n)
      Say '  提示：采样期间飞控需保持静止，触碰/移动板子或台面振动都会让噪声超标，静止后重测。' 'DarkGray'
    }
    if ($accG -ge $AccMin -and $accG -le $AccMax) { Result 'PASS' '重力幅值' ('{0:F3} g（范围 {1}–{2} g）' -f $accG, $AccMin, $AccMax) }
    else { Result 'FAIL' '重力幅值' ('{0:F3} g（范围 {1}–{2} g）' -f $accG, $AccMin, $AccMax) }
  }

  # 4. 姿态输出
  Section '姿态输出（MSP_ATTITUDE）'
  $att = Invoke-Msp -Cmd 108
  if ($null -eq $att -or $att.Length -lt 6) {
    Result 'FAIL' 'MSP_ATTITUDE' '无响应或长度不足'
  } else {
    $roll = (Get-I16 $att 0) / 10.0
    $pitch = (Get-I16 $att 2) / 10.0
    $yaw = (Get-I16 $att 4) / 10.0
    Result 'INFO' 'MSP_ATTITUDE' ('静态读数 Roll {0:F1}° · Pitch {1:F1}° · Yaw {2:F1}°（0.1°/LSB，应与板子摆放倾角一致）' -f $roll, $pitch, $yaw)
    if ($Attitude) {
      Say '请在 6 秒内缓慢倾斜 / 前后左右晃动飞控板…' 'Yellow'
      $minR = 9999.0; $maxR = -9999.0; $minP = 9999.0; $maxP = -9999.0; $frames = 0
      $deadline = [DateTime]::Now.AddMilliseconds(6000)
      while ([DateTime]::Now -lt $deadline) {
        $a = Invoke-Msp -Cmd 108 -TimeoutMs 300 -Retries 0
        if ($null -ne $a -and $a.Length -ge 6) {
          $r = (Get-I16 $a 0) / 10.0
          $p = (Get-I16 $a 2) / 10.0
          if ($r -lt $minR) { $minR = $r }
          if ($r -gt $maxR) { $maxR = $r }
          if ($p -lt $minP) { $minP = $p }
          if ($p -gt $maxP) { $maxP = $p }
          $frames++
        }
        Start-Sleep -Milliseconds 40
      }
      $dR = 0.0; $dP = 0.0
      if ($frames -gt 0) { $dR = $maxR - $minR; $dP = $maxP - $minP }
      $motion = [Math]::Max($dR, $dP)
      if ($frames -gt 0 -and $motion -ge 10) {
        Result 'PASS' '姿态随动' ('Roll 变化 {0:F1}° · Pitch 变化 {1:F1}°（{2} 帧，要求 ≥ 10°）' -f $dR, $dP, $frames)
      } else {
        Result 'FAIL' '姿态随动' ('变化过小：Roll {0:F1}° · Pitch {1:F1}°（{2} 帧），未检测到倾斜动作' -f $dR, $dP, $frames)
      }
    } else {
      Say '  （加 -Attitude 可执行 6 秒倾斜随动测试）' 'DarkGray'
    }
  }

  # 5. 气压计（在线 + 静态 + 可选轻压响应）
  Section '气压计（MSP_STATUS / MSP_ALTITUDE）'
  $st = Invoke-Msp -Cmd 101
  $baroMask = $null
  if ($null -ne $st -and $st.Length -ge 6) { $baroMask = Get-U16 $st 4 }
  if ($null -eq $baroMask) {
    Result 'WARN' 'MSP_STATUS' '无响应，无法确认气压计状态'
  } elseif (($baroMask -band 0x02) -eq 0) {
    Result 'SKIP' '气压计' ('传感器位 0x{0:X4} 无 BARO 标志：固件未识别到气压计（若该型号无气压计属正常）' -f $baroMask)
  } else {
    Result 'PASS' '气压计识别' ('MSP_STATUS 传感器位 0x{0:X4}，BARO 位已置位' -f $baroMask)
    $alts = New-Object System.Collections.Generic.List[double]
    for ($i = 0; $i -lt $BaroFrames; $i++) {
      $r = Invoke-Msp -Cmd 109 -TimeoutMs 400
      if ($null -ne $r -and $r.Length -ge 6) {
        $av = Get-I32 $r 0
        $alts.Add([double]$av)
      }
      Start-Sleep -Milliseconds 35
    }
    if ($alts.Count -lt 10) {
      Result 'FAIL' 'MSP_ALTITUDE' ('有效帧过少：{0}/{1}' -f $alts.Count, $BaroFrames)
    } else {
      $bs = Get-MeanStd $alts
      $aStats = $alts | Measure-Object -Minimum -Maximum
      Say ('  高度原始均值 {0:F1} cm · 范围 {1:F0}–{2:F0} cm（0.01 m/LSB，相对/绝对基准随固件而定）' -f $bs.Mean, $aStats.Minimum, $aStats.Maximum) 'DarkGray'
      if ($bs.Std -le $BaroNoiseMaxCm) {
        Result 'PASS' '气压计静态噪声' ('σ {0:F1} cm（上限 {1} cm，{2} 帧）' -f $bs.Std, $BaroNoiseMaxCm, $alts.Count)
      } else {
        Result 'FAIL' '气压计静态噪声' ('σ {0:F1} cm（上限 {1} cm，{2} 帧）；采样时请保持静止并避免气流直吹' -f $bs.Std, $BaroNoiseMaxCm, $alts.Count)
      }
    }
    if ($BaroResponse) {
      Say '请把飞控放入密封袋/密封盒中，轻压容器给气压计加压（8 秒窗口）…' 'Yellow'
      $bMin = 9999999.0; $bMax = -9999999.0; $bFrames = 0
      $deadline = [DateTime]::Now.AddMilliseconds(8000)
      while ([DateTime]::Now -lt $deadline) {
        $r = Invoke-Msp -Cmd 109 -TimeoutMs 300 -Retries 0
        if ($null -ne $r -and $r.Length -ge 6) {
          $av = [double](Get-I32 $r 0)
          if ($av -lt $bMin) { $bMin = $av }
          if ($av -gt $bMax) { $bMax = $av }
          $bFrames++
        }
        Start-Sleep -Milliseconds 40
        if ($bFrames -gt 0 -and ($bMax - $bMin) -ge $BaroDeltaMinCm) { break }
      }
      $span = 0.0
      if ($bFrames -gt 0) { $span = $bMax - $bMin }
      if ($bFrames -gt 0 -and $span -ge $BaroDeltaMinCm) {
        Result 'PASS' '气压响应' ('高度变化 {0:F0} cm（{1:F0} → {2:F0} cm，{3} 帧，要求 ≥ {4} cm）' -f $span, $bMin, $bMax, $bFrames, $BaroDeltaMinCm)
      } else {
        Result 'FAIL' '气压响应' ('高度变化 {0:F0} cm（{1} 帧），未检测到加压动作（要求 ≥ {2} cm）' -f $span, $bFrames, $BaroDeltaMinCm)
      }
    } else {
      Say '  （加 -BaroResponse 可做 8 秒轻压响应测试：需密封袋/盒轻压）' 'DarkGray'
    }
  }

  # 5b. 黑匣子 / 板载 Flash（可选）
  if ($Blackbox) {
    Section '黑匣子（MSP_DATAFLASH_SUMMARY / MSP_BLACKBOX_CONFIG）'
    $df = Invoke-Msp -Cmd 70 -TimeoutMs 600
    $bb = Invoke-Msp -Cmd 80 -TimeoutMs 600
    $bbSupported = $false
    $bbDevice = -1
    if ($null -ne $bb -and $bb.Length -ge 2) {
      $bbSupported = (($bb[0] -band 1) -ne 0)
      $bbDevice = [int]$bb[1]
    }
    $devNames = @{ 0 = '未配置'; 1 = '板载 Flash'; 2 = 'SD 卡'; 3 = '串口'; 4 = '虚拟' }
    $devName = '未知'
    if ($devNames.ContainsKey($bbDevice)) { $devName = $devNames[$bbDevice] }
    if ($null -eq $df -or $df.Length -lt 13) {
      Result 'FAIL' '黑匣子' 'MSP_DATAFLASH_SUMMARY 无响应或长度异常：固件不支持或该板无板载黑匣子（无黑匣子的板子请勿加 -Blackbox）'
    } else {
      $flags = [int]$df[0]
      $supported = (($flags -band 2) -ne 0)
      $ready = (($flags -band 1) -ne 0)
      $totalMB = [Math]::Round((Get-U32 $df 5) / 1MB, 1)
      $usedMB = [Math]::Round((Get-U32 $df 9) / 1MB, 1)
      if (-not $supported) {
        Result 'FAIL' '黑匣子' ('未检测到板载黑匣子 Flash（DATAFLASH_SUMMARY flags=0x{0:X2}，黑匣子设备配置：{1}）' -f $flags, $devName)
      } elseif (-not $ready) {
        Result 'FAIL' '黑匣子' ('黑匣子 Flash 未就绪（flags=0x{0:X2}，容量 {1} MB）：请检查芯片焊接/供电或重新上电' -f $flags, $totalMB)
      } elseif ($bbSupported -and $bbDevice -ne 1) {
        Result 'FAIL' '黑匣子' ('黑匣子 Flash 就绪（{0} MB），但固件黑匣子设备未配置为板载 Flash（当前：{1}），请在 Betaflight 黑匣子页设置后重测' -f $totalMB, $devName)
      } else {
        Result 'PASS' '黑匣子' ('板载 Flash 黑匣子就绪：容量 {0} MB，已用 {1} MB，黑匣子设备：{2}' -f $totalMB, $usedMB, $devName)
      }
    }
  }

  # 5c. SD 卡（可选）
  if ($SdCard) {
    Section 'SD 卡（MSP_SDCARD_SUMMARY）'
    $sc = $null
    for ($try = 0; $try -lt 8; $try++) {
      $sc = Invoke-Msp -Cmd 79 -TimeoutMs 600
      if ($null -eq $sc -or $sc.Length -lt 11) { break }
      $stateNow = [int]$sc[1]
      if ($stateNow -eq 2 -or $stateNow -eq 3) { Start-Sleep -Milliseconds 300; continue }
      break
    }
    if ($null -eq $sc -or $sc.Length -lt 11) {
      Result 'FAIL' 'SD 卡' 'MSP_SDCARD_SUMMARY 无响应：固件未启用 SD 卡或该板无 SD 卡槽（无 SD 卡的板子请勿加 -SdCard）'
    } else {
      $scFlags = [int]$sc[0]
      $scState = [int]$sc[1]
      $scLastErr = [int]$sc[2]
      $freeKB = Get-U32 $sc 3
      $totalKB = Get-U32 $sc 7
      $stateNames = @('未插入', '故障', '卡初始化中', '文件系统初始化中', '就绪')
      $stName = '未知状态'
      if ($scState -ge 0 -and $scState -lt $stateNames.Count) { $stName = $stateNames[$scState] }
      if (($scFlags -band 1) -eq 0) {
        Result 'FAIL' 'SD 卡' '固件未启用 SD 卡（SDCARD_SUMMARY flags supported 位为 0）：无 SD 卡槽的板子请勿加 -SdCard'
      } elseif ($scState -eq 4 -and $totalKB -gt 0) {
        Result 'PASS' 'SD 卡' ('SD 卡就绪：总容量 {0:F1} GB，可用 {1:F1} GB' -f ($totalKB / 1MB), ($freeKB / 1MB))
      } else {
        $hint = ''
        if ($scState -eq 0) { $hint = '；请插入 SD 卡（FAT32）后重试' }
        elseif ($scState -eq 1) { $hint = '；请检查卡座焊接/接触或更换 SD 卡' }
        elseif ($scState -eq 2 -or $scState -eq 3) { $hint = '；SD 卡初始化超时，请更换 SD 卡或检查卡座' }
        Result 'FAIL' 'SD 卡' ('SD 卡异常：{0}（state={1}，lastError={2}，flags=0x{3:X2}）{4}' -f $stName, $scState, $scLastErr, $scFlags, $hint)
      }
    }
  }

  # 6. 电源遥测
  Section '电源遥测（MSP_ANALOG）'
  $ana = Invoke-Msp -Cmd 110
  if ($null -eq $ana -or $ana.Length -lt 7) {
    Result 'WARN' 'MSP_ANALOG' ('无响应或长度不足：{0}' -f (Format-Hex $ana))
  } else {
    $volt = $ana[0] / 10.0
    $mah = Get-U16 $ana 1
    $rssi = Get-U16 $ana 3
    $amps = (Get-I16 $ana 5) / 100.0
    $volt2 = ''
    if ($ana.Length -ge 9) { $volt2 = ('；扩展电压字段 {0:F2} V' -f ((Get-U16 $ana 7) / 100.0)) }
    Result 'INFO' 'MSP_ANALOG' ('电压 {0:F1} V（0.1V/LSB）· 电流 {1:F2} A · 已用 {2} mAh · RSSI {3} · 响应 {4} 字节{5}' -f $volt, $amps, $mah, $rssi, $ana.Length, $volt2)
    if ($volt -eq 0) {
      Say '  提示：USB 供电且未接电池时电压读数为 0 属正常；请接电池或程控电源后再验证电压采样。' 'DarkGray'
    }
  }

  # 6. RC（可选）
  if ($Rc) {
    Section 'RC 输入（MSP_RC）'
    $rc = Invoke-Msp -Cmd 105
    if ($null -eq $rc -or $rc.Length -lt 8) {
      Result 'FAIL' 'MSP_RC' ('无响应或长度不足：{0}' -f (Format-Hex $rc))
    } else {
      $ch = @()
      for ($i = 0; $i + 1 -lt $rc.Length; $i += 2) { $ch += Get-U16 $rc $i }
      Result 'INFO' 'MSP_RC' ('{0} 路通道，前 12 路：{1}' -f $ch.Count, (($ch | Select-Object -First 12) -join ', '))
      Say '  提示：未接接收机时飞控返回默认值/失控值，RC 测试需在接好接收机并开机后验证。' 'DarkGray'
    }
  }

  # 7. 加速度计校准（可选，会修改飞控校准数据）
  if ($AccCal) {
    Section '加速度计校准（MSP_ACC_CALIBRATION）'
    Say '请把飞控水平静置并保持不动。' 'Yellow'
    $ans = Read-Host '输入 YES 继续校准，其他任意输入跳过'
    if ($ans -eq 'YES') {
      Send-Msp -Cmd 205
      Say '已发送校准指令，等待 1.5 s …' 'DarkGray'
      Start-Sleep -Milliseconds 1500
      $cx = 0.0; $cy = 0.0; $cz = 0.0; $cn = 0
      for ($i = 0; $i -lt 10; $i++) {
        $a = Invoke-Msp -Cmd 102 -TimeoutMs 500
        if ($null -ne $a -and $a.Length -ge 6) {
          $cx += (Get-I16 $a 0) / 2048.0
          $cy += (Get-I16 $a 2) / 2048.0
          $cz += (Get-I16 $a 4) / 2048.0
          $cn++
        }
        Start-Sleep -Milliseconds 40
      }
      if ($cn -lt 5) {
        Result 'FAIL' '加速度计校准' '校准后未能读取 IMU 数据'
      } else {
        $cx /= $cn; $cy /= $cn; $cz /= $cn
        $ok = ([Math]::Abs($cx) -lt 0.15) -and ([Math]::Abs($cy) -lt 0.15) -and ($cz -gt 0.85) -and ($cz -lt 1.15)
        if ($ok) { Result 'PASS' '加速度计校准' ('校准后重力向量 ({0:F2}, {1:F2}, {2:F2}) g' -f $cx, $cy, $cz) }
        else { Result 'FAIL' '加速度计校准' ('重力向量异常 ({0:F2}, {1:F2}, {2:F2}) g，请确认飞控水平静置后重试' -f $cx, $cy, $cz) }
      }
    } else {
      Result 'SKIP' '加速度计校准' '未执行（操作员跳过）'
    }
  }

  # 8. 电机输出（可选，高危：必须先拆桨；RPM 遥测自动判定）
  if ($MotorTest) {
    Section '电机输出（MSP_SET_MOTOR + RPM 遥测）'
    Say '危险操作：必须已拆下全部螺旋桨！飞控保持未解锁状态；多数板子需接电池（或程控电源）给电调供电才能驱动电机，USB 仅作数据通信。' 'Yellow'
    $ans = $MotorConfirm
    if (-not $ans) { $ans = Read-Host '确认已拆桨并准备好观察电机，输入 PROPS-OFF 继续' }
    if ($ans -ne 'PROPS-OFF') {
      Result 'SKIP' '电机输出' '未执行（安全确认未通过）'
    } else {
      $pct = [Math]::Max(5, [Math]::Min(15, $MotorPercent))
      $val = 1000 + [Math]::Round($pct * 10)
      $via = ''
      $probe = Invoke-Msp -Cmd 139 -TimeoutMs 500 -Retries 0
      if ($null -ne $probe -and $null -ne (Convert-MotorTelemetry $probe)) {
        $via = 'MOTOR_TELEMETRY'
      } else {
        $probe = Invoke-Msp -Cmd 134 -TimeoutMs 500 -Retries 0
        if ($null -ne $probe -and $null -ne (Convert-EscSensorData $probe)) { $via = 'ESC_SENSOR_DATA' }
      }
      if (-not $via) {
        Result 'FAIL' '电机输出' '飞控未返回电机 RPM 遥测（MSP_MOTOR_TELEMETRY 139 / MSP_ESC_SENSOR_DATA 134 均无响应）：请确认固件 MSP API ≥ 1.42；电机测试需要 RPM 遥测自动判定'
      } else {
        Say ('RPM 遥测通道：{0}；判定阈值 ≥ {1} RPM' -f $via, $MotorRpmMin) 'DarkGray'
        $allPayload = New-MotorPayload -ActiveMotors @(1..$MotorCount) -Value $val
        Say ('全部 {0} 路电机同时输出 {1}（{2}% 油门）{3} ms，采集 RPM…' -f $MotorCount, $val, $pct, $MotorSpinMs) 'Cyan'
        $all = Invoke-MotorSpinRpm -Payload $allPayload -Millis $MotorSpinMs -Via $via
        $allOk = $true
        $rpmText = @()
        for ($i = 0; $i -lt $MotorCount; $i++) {
          $rpm = [int][Math]::Round($all.MaxRpm[$i])
          $rpmText += ('M{0} {1}' -f ($i + 1), $rpm)
          if ($rpm -lt $MotorRpmMin) { $allOk = $false }
        }
        if ($allOk) {
          Result 'PASS' '电机输出' ('{0} 路电机同时输出 RPM 正常（{1} RPM，阈值 ≥ {2}；MSP 值 {3}，油门 {4}%，采样 {5} 次）' -f $MotorCount, ($rpmText -join ' / '), $MotorRpmMin, $val, $pct, $all.Samples)
        } else {
          Say ('全部输出 RPM 异常（{0} RPM），开始逐路定位（每路 {1} ms）…' -f ($rpmText -join ' / '), $MotorEachMs) 'Yellow'
          $passed = 0
          $failed = @()
          $eachText = @()
          for ($m = 1; $m -le $MotorCount; $m++) {
            $payload = New-MotorPayload -ActiveMotors @($m) -Value $val
            $r = Invoke-MotorSpinRpm -Payload $payload -Millis $MotorEachMs -Via $via
            $rpm = [int][Math]::Round($r.MaxRpm[$m - 1])
            $eachText += ('M{0} {1}' -f $m, $rpm)
            if ($rpm -ge $MotorRpmMin) {
              $passed++
              Result 'PASS' ('电机 M{0}' -f $m) ('RPM {0}（阈值 ≥ {1}，输出值 {2}）' -f $rpm, $MotorRpmMin, $val)
            } else {
              $failed += $m
              Result 'FAIL' ('电机 M{0}' -f $m) ('RPM {0}（阈值 ≥ {1}）：无反应 / 遥测无效' -f $rpm, $MotorRpmMin)
            }
            Start-Sleep -Milliseconds 120
          }
          if ($failed.Count -eq 0 -and $passed -eq $MotorCount) {
            Result 'PASS' '电机输出' ('{0} 路逐路复检 RPM 均正常（{1} RPM）' -f $MotorCount, ($eachText -join ' / '))
          } else {
            Result 'FAIL' '电机输出汇总' ('异常：M{0}；正常 {1}/{2}；逐路 RPM：{3}' -f ($failed -join ', M'), $passed, $MotorCount, ($eachText -join ' / '))
          }
        }
      }
    }
  }
} catch {
  Say ('脚本异常：' + $_.Exception.Message) 'Red'
  if ($exitCode -eq 0) { $exitCode = 2 }
} finally {
  if ($null -ne $script:sp) {
    try { if ($script:sp.IsOpen) { $script:sp.Close() } } catch {}
  }
}

Section '汇总'
Say ('PASS {0} · FAIL {1} · INFO {2} · SKIP {3}' -f $script:Stats.Pass, $script:Stats.Fail, $script:Stats.Info, $script:Stats.Skip) 'White'
if ($script:Stats.Fail -eq 0 -and $exitCode -eq 0) {
  Say '结果：未发现失败项。' 'Green'
} else {
  Say '结果：存在失败或异常，请查看上方输出。' 'Red'
  if ($exitCode -eq 0) { $exitCode = 1 }
}

$logPath = $OutFile
if (-not $logPath) {
  $logPath = Join-Path (Get-Location) ('FC真机验证记录_{0}.txt' -f (Get-Date -Format 'yyyyMMdd-HHmmss'))
}
try {
  Set-Content -Path $logPath -Value $script:Lines -Encoding UTF8
  Say ('验证记录已保存：{0}' -f $logPath) 'DarkGray'
} catch {
  Say ('保存记录失败：' + $_.Exception.Message) 'Yellow'
}
exit $exitCode
