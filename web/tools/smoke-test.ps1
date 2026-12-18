# 前端无头冒烟测试：用无头 Edge 打开开发服务器上的 ?debug=1 页面，抓取自检报告并打印摘要。
# 自检报告包含：连接状态、各话题频率、TF 链、显示列表、2D 离屏渲染像素分类、WebGL 绘制统计，
# 以及"下发导航目标 -> 路径/反馈/状态"的第二阶段结果。
#
# 用法（先在 web/ 下启动开发服务器，例如 npm run dev -- --port 5180）：
#   pwsh -ExecutionPolicy Bypass -File web/tools/smoke-test.ps1 -Port 5180 [-Shot]
#   -Shot 额外保存 2d.png / 3d.png 截图到 web/.smoke/，可用 analyze-shot.py 做像素分析。
param(
  [int]$Port = 5180,
  [switch]$Shot,
  # 可选：以 ROS 模式连接指定 rosbridge（可配合 tools/fake_rosbridge.py）测试真实客户端路径
  [string]$RosUrl = ''
)
$root = Split-Path -Parent $PSScriptRoot
$out = Join-Path $root '.smoke'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$edge = 'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe'
if (-not (Test-Path $edge)) { $edge = 'C:\Program Files\Google\Chrome\Application\chrome.exe' }
$base = "http://127.0.0.1:$Port"
try { Invoke-WebRequest -Uri "$base/" -UseBasicParsing -TimeoutSec 5 | Out-Null } catch { "开发服务器未启动：$base"; exit 1 }
$modeQuery = if ($RosUrl) { "&source=ros&url=$RosUrl" } else { '' }

$common = @('--headless=new','--no-first-run','--no-default-browser-check','--disable-extensions','--hide-scrollbars',"--user-data-dir=$out\profile",'--window-size=1600,1000','--virtual-time-budget=14000','--use-angle=swiftshader','--enable-unsafe-swiftshader')
$fail = 0
foreach ($v in @('2d','3d')) {
  if ($Shot) { & $edge @common "--screenshot=$out\$v.png" "$base/?view=$v" 2> $null | Out-Null }
  $dom = & $edge @common '--dump-dom' "$base/?view=$v&debug=1$modeQuery" 2> $null | Out-String
  $m = [regex]::Match($dom, '<script id="debug-report" type="application/json">(.*?)</script>', 'Singleline')
  if (-not $m.Success) { "[$v] FAIL: 未生成自检报告（页面可能报错）"; $fail++; continue }
  $json = $m.Groups[1].Value
  [System.IO.File]::WriteAllText("$out\report-$v.json", $json)
  $r = $json | ConvertFrom-Json
  "===== $v ====="
  "status=$($r.status) detail=$($r.statusDetail) err=$($r.lastError)"
  "frames=[$($r.frames -join ',')] chainLaser=[$($r.chainLaserToMap -join ',')]"
  "odom=$($r.odom | ConvertTo-Json -Compress) simTime=$($r.simTime) urdfChars=$($r.robotDescriptionChars)"
  "topics: " + (($r.topics | ForEach-Object { "$($_.topic)=$($_.hz)Hz/$($_.count)" }) -join ' ')
  "canvases: " + (($r.canvases | ForEach-Object { "$($_.w)x$($_.h)" }) -join ' ')
  "render2d: " + ($r.render2d | ConvertTo-Json -Compress)
  if ($r.mapOrientation) { "mapOrientation.ok=$($r.mapOrientation.ok)"; if (-not $r.mapOrientation.ok) { $r.mapOrientation.probes | ForEach-Object { "  probe $($_.name) expect=$($_.expect) ok=$($_.ok)" } } }
  "extraDiff: " + (($r.extraDiff.PSObject.Properties | ForEach-Object { "$($_.Name)=$($_.Value.diff | ConvertTo-Json -Compress)" }) -join ' ')
  "webgl: " + ($r.webgl | ConvertTo-Json -Compress)
  $m2 = [regex]::Match($dom, '<script id="debug-report-2" type="application/json">(.*?)</script>', 'Singleline')
  if ($m2.Success) {
    $g = $m2.Groups[1].Value | ConvertFrom-Json
    "--- $v 下发目标后 ---"
    "goalPublished=$($g.goalPublished) nav=$($g.nav | ConvertTo-Json -Compress)"
    "goal topics: " + (($g.topics | Where-Object { $_.topic -match 'plan|goal|navigate' } | ForEach-Object { "$($_.topic)=$($_.count)" }) -join ' ')
  }
  $m3 = [regex]::Match($dom, '<script id="debug-report-3" type="application/json">(.*?)</script>', 'Singleline')
  $tele = $null
  if ($m3.Success) { $tele = $m3.Groups[1].Value | ConvertFrom-Json; "--- $v 遥控按钮 ---"; "teleop=$($m3.Groups[1].Value)" }
  $m4 = [regex]::Match($dom, '<script id="debug-report-4" type="application/json">(.*?)</script>', 'Singleline')
  $m5 = [regex]::Match($dom, '<script id="debug-report-5" type="application/json">(.*?)</script>', 'Singleline')
  $sim = $null
  if ($m5.Success) { $sim = $m5.Groups[1].Value | ConvertFrom-Json; if (-not $sim.skipped) { "--- $v 仿真世界管理 ---"; "sim=$($m5.Groups[1].Value)" } }
  $live = $null
  if ($m4.Success) { $live = $m4.Groups[1].Value | ConvertFrom-Json; "--- $v 从头建图 ---"; "localmap=$($m4.Groups[1].Value)" }
  # 简单判定
  if ($r.status -notmatch 'connected') { "[$v] FAIL: 未连接"; $fail++ }
  elseif ($r.chainLaserToMap -notcontains 'map') { "[$v] FAIL: TF 链缺少 map"; $fail++ }
  elseif ($r.lastError) { "[$v] WARN: lastError=$($r.lastError)"; }
  elseif ($r.mapOrientation -and -not $r.mapOrientation.ok) { "[$v] FAIL: 地图方向探针失败（地图可能被镜像）"; $fail++ }
  elseif ($live -and -not $live.ok) { "[$v] FAIL: 从头建图探针失败（墙体未从激光长出）"; $fail++ }
  elseif ($sim -and -not $sim.skipped -and -not $sim.ok) { "[$v] FAIL: 仿真世界管理链路失败（建模 / 启动 / 停止）"; $fail++ }
  elseif ($tele -and $tele.disabled) { "[$v] FAIL: 遥控按钮被禁用"; $fail++ }
  elseif ($tele -and -not ($tele.moved -gt 0)) { "[$v] FAIL: 遥控未使机器人运动 ($($m3.Groups[1].Value))"; $fail++ }
  else { "[$v] PASS" }
}
exit $fail
