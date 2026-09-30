$ErrorActionPreference = 'Stop'

$jdkHome = 'C:\Users\j1080\AppData\Local\Programs\Microsoft\jdk-17.0.20.1+1'
$androidHome = 'C:\Users\j1080\AppData\Local\Android\Sdk'

if (-not (Test-Path -LiteralPath (Join-Path $jdkHome 'bin\java.exe'))) {
    throw "JDK not found: $jdkHome"
}
if (-not (Test-Path -LiteralPath (Join-Path $androidHome 'platform-tools\adb.exe'))) {
    throw "Android SDK not found: $androidHome"
}

[Environment]::SetEnvironmentVariable('JAVA_HOME', $jdkHome, 'User')
[Environment]::SetEnvironmentVariable('ANDROID_HOME', $androidHome, 'User')
[Environment]::SetEnvironmentVariable('ANDROID_SDK_ROOT', $androidHome, 'User')

$userPath = [Environment]::GetEnvironmentVariable('Path', 'User')
if ($null -eq $userPath) { $userPath = '' }
$entries = @(
    (Join-Path $jdkHome 'bin'),
    (Join-Path $androidHome 'platform-tools'),
    (Join-Path $androidHome 'cmdline-tools\latest\bin'),
    'C:\Users\j1080\AppData\AndroidCLI'
)

foreach ($entry in $entries) {
    if (($userPath -split ';') -notcontains $entry) {
        $userPath = ($userPath.TrimEnd(';') + ';' + $entry).TrimStart(';')
    }
}
[Environment]::SetEnvironmentVariable('Path', $userPath, 'User')

Write-Host 'User environment configured successfully.' -ForegroundColor Green
Write-Host "JAVA_HOME=$jdkHome"
Write-Host "ANDROID_HOME=$androidHome"
Write-Host 'Close and reopen CMD before using java, adb, or android.'
