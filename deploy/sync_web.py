from pathlib import Path
import subprocess, os, tempfile
base = Path('/var/lib/robot-web')
repo = base/'source.git'
def git(*args):
    return subprocess.check_output(['git','--git-dir='+str(repo),*args])
if not repo.exists():
    git('init','--bare')
git('fetch','--depth=1','https://github.com/alibabahappyman/gongchuangxiaoche.git','refs/heads/main')
rev = git('rev-parse','FETCH_HEAD').decode().strip()
current = base/'current'
if (current/'wifi_panel.html').is_file() and (current/'version').read_text()==rev:
    raise SystemExit(0)
html = git('show',rev+':stm32-debug-console-v2.html').decode('utf-8-sig')
wifi = git('show',rev+':deploy/wifi_panel.html').decode('utf-8-sig')
if 'id="transport"' not in wifi or '</html>' not in wifi:
    raise ValueError('Incomplete WiFi panel')
header, body = html.split('<body>',1)
panel, _ = body.split('id="nano-view">',1)[1].split('<!-- nano-end -->',1)
script, _ = body.split('<script id="nano-script">',1)[1].split('</script>',1)
debug = header.replace('STM32 分区调试台','小车视觉系统')+'<body><main class="wrap"><section class="view on" id="nano-view">'+panel+'</main><script>'+script+'</script></body></html>'
if 'camera/' not in script or 'nano-connection' not in panel or '</html>' not in body:
    raise ValueError('Incomplete console')
release = Path(tempfile.mkdtemp(dir=base,prefix='release-'))
for name,data in [('index.html',html),('debug.html',debug),('wifi_panel.html',wifi),('version',rev)]:
    (release/name).write_text(data,encoding='utf-8')
release.chmod(0o755)
link=base/'pending'
link.unlink(missing_ok=True)
link.symlink_to(release)
os.replace(link,current)
print(rev)
