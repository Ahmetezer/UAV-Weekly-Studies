$root = Join-Path $PSScriptRoot "web"
$listener = New-Object System.Net.HttpListener
$listener.Prefixes.Add("http://localhost:8080/")
$listener.Start()
Write-Host "ESP32 RF Monitor calisiyor: http://localhost:8080/"

try {
    while ($listener.IsListening) {
        $ctx = $listener.GetContext()
        $reqPath = $ctx.Request.Url.AbsolutePath
        if ($reqPath -eq "/" -or $reqPath -eq "") { $reqPath = "/index.html" }
        $rel = $reqPath.TrimStart('/').Replace('/', '\')
        $full = [System.IO.Path]::GetFullPath((Join-Path $root $rel))
        if (-not $full.StartsWith([System.IO.Path]::GetFullPath($root), [System.StringComparison]::OrdinalIgnoreCase)) {
            $ctx.Response.StatusCode = 403
            $ctx.Response.Close()
            continue
        }
        if (Test-Path $full -PathType Leaf) {
            $bytes = [System.IO.File]::ReadAllBytes($full)
            $ext = [System.IO.Path]::GetExtension($full).ToLower()
            switch ($ext) {
                ".html" { $ctx.Response.ContentType = "text/html; charset=utf-8" }
                ".js"   { $ctx.Response.ContentType = "application/javascript; charset=utf-8" }
                ".css"  { $ctx.Response.ContentType = "text/css; charset=utf-8" }
                ".json" { $ctx.Response.ContentType = "application/json; charset=utf-8" }
                default { $ctx.Response.ContentType = "application/octet-stream" }
            }
            $ctx.Response.ContentLength64 = $bytes.Length
            $ctx.Response.OutputStream.Write($bytes, 0, $bytes.Length)
        } else {
            $ctx.Response.StatusCode = 404
            $msg = [System.Text.Encoding]::UTF8.GetBytes("Not found")
            $ctx.Response.OutputStream.Write($msg, 0, $msg.Length)
        }
        $ctx.Response.Close()
    }
} finally {
    $listener.Stop()
}
