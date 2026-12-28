$ErrorActionPreference='Stop'
$folder=Join-Path $env:LOCALAPPDATA 'YYB-Robot'
try {
    Write-Host '1  原控制码（视觉管理员自用）'
    Write-Host '2  相机观看码（只看画面）'
    Write-Host '3  比赛页账号和密码（视觉调试无需此项）'
    Write-Host '4  电控 1 的控制码'
    Write-Host '5  电控 2 的控制码'
    Write-Host '6  电控 3 的控制码'
    Write-Host '7  视觉管理员登录账号和密码'
    Write-Host '8  电控 1 登录账号和密码'
    Write-Host '9  电控 2 登录账号和密码'
    Write-Host '10 电控 3 登录账号和密码'
    $i=Read-Host '请输入 1 到 10'
    if ($i -in '7','8','9','10') {
        $user=@('vision','control01','control02','control03')[([int]$i-7)]
        $s=Get-Content -LiteralPath (Join-Path $folder "account-$user.dat") | ConvertTo-SecureString
        Write-Host 'https://8.217.153.127/debug/'
        Write-Host ("调试账号  "+$user)
        Write-Host ("登录密码  "+[Net.NetworkCredential]::new('',$s).Password)
        Write-Host '只发给对应成员。登录后申请控制权，无需相机码。'
    } elseif ($i -in '4','5','6') {
        $slot=[int]$i-3
        $s=Get-Content -LiteralPath (Join-Path $folder "control-$slot.dat") | ConvertTo-SecureString
        Write-Host 'https://8.217.153.127/debug/'
        Write-Host ("电控 $slot 控制码  "+[System.Net.NetworkCredential]::new('',$s).Password)
        Write-Host '只发给对应的同学。连接后点击申请控制权。'
    } elseif ($i -eq '3') {
        $s=Get-Content -LiteralPath (Join-Path $folder 'web-login.dat') | ConvertTo-SecureString
        $login=([System.Net.NetworkCredential]::new('',$s).Password).Split(':',2)
        Write-Host 'https://8.217.153.127/competition/'
        Write-Host ('网页登录账号  '+$login[0])
        Write-Host ('网页登录密码  '+$login[1])
    } elseif ($i -in '1','2') {
        $k=Get-Content -LiteralPath (Join-Path $folder 'camera.dat')
        $s=ConvertTo-SecureString $k[([int]$i-1)]
        Write-Host ([System.Net.NetworkCredential]::new('',$s).Password)
    } else { Write-Host '无效选项' }
} catch { Write-Host '无法读取登录信息，请使用设置时的电脑和 Windows 账户。' }
Read-Host '按回车清屏并退出' | Out-Null
if(-not [Console]::IsOutputRedirected){ Clear-Host }
