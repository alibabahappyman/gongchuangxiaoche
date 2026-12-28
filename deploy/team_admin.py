"""USB-only member provisioning on the administrator's Windows account."""
import hashlib
import os
import secrets
import subprocess
from pathlib import Path


def prepare(req):
    folder = Path(os.environ['LOCALAPPDATA'])/'YYB-Robot'
    if not (folder/'camera.dat').is_file():
        raise ValueError('仅限视觉管理员电脑')
    # Prove ownership of the original administrator code without returning it to the browser.
    cmd = '''$ErrorActionPreference='Stop'
    $p=Join-Path $env:LOCALAPPDATA 'YYB-Robot/camera.dat'
    $s=ConvertTo-SecureString (Get-Content -LiteralPath $p)[0]
    $b=[Text.Encoding]::ASCII.GetBytes([Net.NetworkCredential]::new('',$s).Password)
    [BitConverter]::ToString([Security.Cryptography.SHA256]::Create().ComputeHash($b)).Replace('-','').ToLowerInvariant()'''
    req['adminProof'] = subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-Command',cmd],
        stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,timeout=8,
        creationflags=subprocess.CREATE_NO_WINDOW,check=True).stdout.decode('ascii').strip()
    slot = req.get('slot')
    if req.get('op') != 'reset':
        return None
    if slot not in ('1','2','3'):
        raise ValueError('成员无效')
    code = secrets.token_urlsafe(18)
    req['digest'] = hashlib.sha256(code.encode()).hexdigest()
    cmd = "$ErrorActionPreference='Stop'; ConvertFrom-SecureString (ConvertTo-SecureString ([Console]::ReadLine()) -AsPlainText -Force)"
    protected = subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-Command',cmd],
        input=(code+'\n').encode(),stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,
        timeout=8,creationflags=subprocess.CREATE_NO_WINDOW,check=True).stdout.strip()
    if len(protected)<128 or not all(c in b'0123456789ABCDEFabcdef' for c in protected):
        raise ValueError('加密失败')
    target = folder/('control-'+slot+'.dat')
    pending = folder/('control-'+slot+'-'+req['digest']+'.pending')
    pending.write_bytes(protected)
    return lambda: os.replace(pending,target)
