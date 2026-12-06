$src = 'c:\Users\win11\Desktop\fly\firmware\xw-drone\web_rc_html.h'
$dst = 'c:\Users\win11\Desktop\fly\firmware\xw-drone\src\web_rc_html.html'
$c = Get-Content -Raw -LiteralPath $src
$i = $c.IndexOf('R"rawliteral(')
$j = $c.IndexOf(')rawliteral"')
if ($i -ge 0 -and $j -gt $i) {
    $start = $i + 'R"rawliteral('.Length
    $s = $c.Substring($start, $j - $start)
    $s = $s.TrimStart("`r", "`n")
    [System.IO.File]::WriteAllText($dst, $s)
    Write-Output ("written " + $s.Length + " chars")
} else {
    Write-Output ("markers not found i=" + $i + " j=" + $j)
}
