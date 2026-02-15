param(
  [Parameter(Mandatory = $true)]
  [string]$Port,
  [int]$Baud = 38400,
  [string]$OutDir = "logs"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path $OutDir)) {
  New-Item -ItemType Directory -Path $OutDir | Out-Null
}

$ts = Get-Date -Format "yyyyMMdd-HHmmss"
$outFile = Join-Path $OutDir ("linebot-" + $ts + ".csv")

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, "None", 8, "One"
$sp.NewLine = "`n"
$sp.ReadTimeout = 500

try {
  $sp.Open()
  Write-Host "Capturing $Port @ $Baud to $outFile"
  Write-Host "Press Ctrl+C to stop."

  while ($true) {
    try {
      $line = $sp.ReadLine().Trim()
      if ($line.Length -gt 0) {
        Add-Content -Path $outFile -Value $line
        Write-Host $line
      }
    } catch [System.TimeoutException] {
      # Keep waiting for incoming lines.
    }
  }
}
finally {
  if ($sp.IsOpen) { $sp.Close() }
}
