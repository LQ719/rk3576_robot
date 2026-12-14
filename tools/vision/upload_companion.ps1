[CmdletBinding()]
param(
    [string]$Board = 'cat@192.168.137.229',
    [string]$ModelDir,
    [switch]$BatchMode
)

$ErrorActionPreference = 'Stop'
# Windows PowerShell 5.1 默认向本机命令发送 ASCII。板端脚本与诊断消息使用 UTF-8。
$OutputEncoding = New-Object System.Text.UTF8Encoding($false)
[Console]::OutputEncoding = $OutputEncoding
$options = @('-o', 'ConnectTimeout=8')
if ($BatchMode) { $options += @('-o', 'BatchMode=yes') }

$manifest = Join-Path $PSScriptRoot 'COMPANION.sha256'
$files = @()
foreach ($line in (Get-Content -LiteralPath $manifest -Encoding UTF8)) {
    if ($line -cnotmatch '^([0-9a-f]{64})  ([a-zA-Z0-9_.-]+)$') { throw 'Invalid companion manifest.' }
    $expected = $Matches[1]
    $name = $Matches[2]
    if ($name -in @('best.rknn', '.', '..')) { throw "Invalid payload: $name" }
    $file = Join-Path $PSScriptRoot $name
    if ((Get-FileHash -LiteralPath $file -Algorithm SHA256).Hash -ne $expected) { throw "Checksum mismatch: $name" }
    $files += $file
}
$files += $manifest
$contentsHash = (Get-FileHash -LiteralPath $manifest -Algorithm SHA256).Hash.ToLowerInvariant()
$modelHash = (Get-Content -LiteralPath (Join-Path $PSScriptRoot 'model.json') -Raw -Encoding UTF8 | ConvertFrom-Json).rknn_sha256
if ($modelHash -cnotmatch '^[0-9a-f]{64}$') { throw 'Invalid model SHA256.' }
# 5.1 的本机管道对中文脚本文字的编码依赖控制台。用 ASCII 传送原文件字节。
$encodedHelper = [Convert]::ToBase64String([IO.File]::ReadAllBytes((Join-Path $PSScriptRoot 'install_companion.py')))
$helper = "import base64; exec(compile(base64.b64decode('$encodedHelper'), 'install_companion.py', 'exec'))"
$find = "python3 -X utf8 - prepare $modelHash $contentsHash"
if ($ModelDir) {
    $encoded = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($ModelDir))
    $find += " --model-dir64 $encoded"
}
# 先按模型摘要匹配，再取得本次连接独用的临时收件目录。
$reply = @($helper | & ssh.exe -T @options $Board $find)
if ($LASTEXITCODE -ne 0) { throw 'SSH authentication or model lookup failed.' }
if ($reply.Count -ne 1 -or $reply[0] -cnotmatch '^/home/cat/robot_vision/\.rknn-companion-[A-Za-z0-9_-]+$') {
    throw "Unexpected staging path: $reply"
}
$stage = $reply[0]
& scp.exe @options @files "${Board}:$stage/"
if ($LASTEXITCODE -ne 0) {
    $helper | & ssh.exe -T @options $Board "python3 -X utf8 - cleanup $stage"
    throw 'SCP transfer failed.'
}
$receipt = @($helper | & ssh.exe -T @options $Board "python3 -X utf8 - install $stage")
if ($LASTEXITCODE -ne 0) { throw 'Installation or remote checksum verification failed.' }
$verified = ($receipt -join "`n") | ConvertFrom-Json
if ($verified.status -ne 'verified' -or $verified.rknn_sha256 -ne $modelHash) { throw 'Invalid board receipt.' }
$verified | ConvertTo-Json -Compress
