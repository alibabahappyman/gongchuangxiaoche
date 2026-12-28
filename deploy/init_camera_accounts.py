"""Run on the administrator PC. Only password verifiers are copied to Nano."""
import os
import secrets
import sqlite3
import subprocess
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from camera_accounts import SLOTS, derive

folder = Path(os.environ['LOCALAPPDATA'])/'YYB-Robot'


def local_password(user):
    command = """
    $ErrorActionPreference='Stop'
    $file=Join-Path $env:LOCALAPPDATA ('YYB-Robot/'+$args[0]+'.dat')
    if(!(Test-Path -LiteralPath $file)){
        $value=ConvertTo-SecureString ([Console]::ReadLine()) -AsPlainText -Force
        ConvertFrom-SecureString $value | Out-File -Encoding ascii -NoClobber -LiteralPath $file
    }
    $s=Get-Content -LiteralPath $file | ConvertTo-SecureString
    [Console]::Write([Net.NetworkCredential]::new('', $s).Password)
    """
    return subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-Command',
        '& {'+command+'} account-'+user],input=(secrets.token_urlsafe(18)+'\n').encode(),
        stdout=subprocess.PIPE,check=True).stdout.decode('ascii')


if __name__=='__main__':
    folder.mkdir(exist_ok=True)
    path = folder/'camera-users.db'
    if path.exists():
        sys.exit('Database already exists. Keep the original credentials.')
    tmp = folder/'camera-users.tmp'
    with sqlite3.connect(str(tmp)) as db:
        db.execute('CREATE TABLE IF NOT EXISTS users(username TEXT PRIMARY KEY,salt BLOB,verifier BLOB)')
        for user in SLOTS:
            password = local_password(user)
            if len(password)!=24:
                sys.exit('Invalid stored password')
            salt = secrets.token_bytes(16)
            db.execute('INSERT OR REPLACE INTO users VALUES(?,?,?)',(user,salt,derive(password,salt)))
    db.close()
    tmp.rename(path)
    print('4 accounts prepared')
