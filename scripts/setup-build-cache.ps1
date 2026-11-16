# Shares one compiler cache (sccache) between every checkout and worktree on
# this machine: run once per machine. See README.md, "Builds for agents".
#
#   powershell -ExecutionPolicy Bypass -File scripts/setup-build-cache.ps1           # set up
#   powershell -ExecutionPolicy Bypass -File scripts/setup-build-cache.ps1 -Remove   # undo
#
# It installs sccache with `cargo install sccache --locked` when it is not on
# PATH, then sets `[build] rustc-wrapper` in your user-level
# ~/.cargo/config.toml, which every cargo run on this machine reads. Nothing
# in the repository names sccache, so machines without it (and CI) build
# with plain cargo.
param([switch]$Remove)
$ErrorActionPreference = 'Stop'

$config = Join-Path $env:USERPROFILE '.cargo\config.toml'
$marker = '# apex-sim: scripts/setup-build-cache.ps1'
$block = "$marker`n[build]`nrustc-wrapper = `"sccache`"`n"
$text = if (Test-Path $config) { [IO.File]::ReadAllText($config) } else { '' }

if ($Remove) {
    if ($text.Contains($marker)) {
        [IO.File]::WriteAllText($config, $text.Replace($block, '').Replace($block.Replace("`n", "`r`n"), ''))
        Write-Output "Removed the sccache wrapper from $config."
    } else {
        Write-Output "$config has no wrapper set by this script; nothing to remove."
    }
    return
}

if (-not (Get-Command sccache -ErrorAction SilentlyContinue)) {
    Write-Output 'sccache is not on PATH: installing it (cargo install sccache --locked, a few minutes).'
    cargo install sccache --locked
    if ($LASTEXITCODE -ne 0) { throw 'cargo install sccache failed' }
}

if ($text.Contains($marker)) {
    Write-Output "$config already uses sccache."
} elseif ($text -match '(?m)^\s*rustc-wrapper\s*=' -or $text -match '(?m)^\s*\[build\]') {
    Write-Output "$config already has a [build] table or a rustc-wrapper: add rustc-wrapper = `"sccache`" under [build] by hand."
    exit 1
} else {
    $sep = if ($text.Length -gt 0 -and -not $text.EndsWith("`n")) { "`n" } else { '' }
    [IO.File]::WriteAllText($config, $text + $sep + $block)
    Write-Output "Set rustc-wrapper = `"sccache`" in $config."
}
Write-Output "$(sccache --version): cargo starts its server on the next build; ``sccache --show-stats`` shows the hits."
