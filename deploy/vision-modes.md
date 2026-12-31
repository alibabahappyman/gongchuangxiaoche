# Nano 视觉模式部署与验收

以下步骤只适用于车旁维护。确认小车静止、任务已停、调试相机已关，并保持 USB 直连。先核对板上实际服务、串口设备名、守护脚本和 sudo 配置。不要在比赛过程中执行。

1. 检查 systemd 系统与用户服务、crontab、rc.local 和桌面自启动中调用 pm_vision/run_forever.sh、vision_main.py 或创建 /run/yyb-debug-ready 的旧入口。确认来源并停用重复启动项后才可继续。保留 NetworkManager 和热点自动连接。核对电控串口确实位于 /dev/serial/by-id，核对比赛程序会监听 8000。
2. 检查 robot-camera-bench 服务仍绑定回环地址、已配置 CAMERA_MEMBER_FILE、账号与现有 sudo 授权。以下命令从已审核的工程根目录以 root 执行。首次安装默认调试。已有模式文件不覆盖。

```sh
set -eu
systemctl stop robot-camera-bench.service robot-match-vision.service robot-ecs-tunnel.service
systemctl disable robot-ecs-tunnel.service
install -d -m 755 /var/lib/yyb-vision
if [ ! -e /var/lib/yyb-vision/mode ]; then
    printf 'debug\n' > /var/lib/yyb-vision/mode
fi
chmod 644 /var/lib/yyb-vision/mode
install -m 644 deploy/yyb_wifi.py /usr/local/lib/yyb_wifi.py
install -m 644 deploy/robot-match-vision.service deploy/robot-vision-boot.service /etc/systemd/system/
install -o jetson -m 644 nano_cameras.py vision_probe.py match_readiness.py stm32-debug-console-v2.html /home/jetson/yyb-camera-bench/
systemctl daemon-reload
systemd-analyze verify /etc/systemd/system/robot-match-vision.service /etc/systemd/system/robot-vision-boot.service
systemctl enable robot-vision-boot.service robot-camera-bench.service
cat /var/lib/yyb-vision/mode
```

3. 在车旁核对上电模式后安排重启。不要单独 enable 比赛服务或隧道。8090 保留本地管理，只有调试模式允许打开相机。若配置损坏，直连登录申请控制权后重新选择模式。
4. 在 04 视觉调试申请控制权，切到比赛。核对 8000、串口、实际相机占用、下次上电模式和公网只读预览。断网冷启动验证 STM32 通信。再用直连切回调试，确认比赛进程退出、相机可用、公网调试恢复，重启复验。检查 journalctl -u robot-vision-boot -u robot-match-vision -b。端口正常不代表识别和电控联调已通过。

## 比赛监看

比赛和调试均异步启动隧道。比赛进程不等待网络。不要安装或调度旧的 yyb-relay-stop。切换模式仍由控制权持有人在停车后执行。
ECS 同步 camera_fanout.py 和 robot-nginx.conf 对应的比赛流路由，检查 nginx -t 后再加载。单独更新 GitHub 网页不会更新 Nano 和 ECS 服务。
比赛画面由登录后的 POST /camera/stream/match 读取本机 8000 的 MJPEG。只有观看时才请求，不另开相机。旧版无标记时保留整幅画面。
match-preview.patch 根据离线副本生成。先核对车上 vision_main.py 的左右拼接顺序、任务回包和预览编码实现，在源目录用 git apply --check 检查匹配，差异需人工合并。标记仅附在预览 JPEG 上。串口模式下回包显示按 `comm._format_payload` 编码的 9 字节内容，耗时从程序取到指令计至发送函数返回，不能证明 STM32 已收到。相机窗口表示这一帧的来源，不表示硬件电源状态。
验收时检查无人观看、双人观看、断网重连和切回调试。核对每步的画面、坐标及电控实际收到的回包，比较有人观看和无人观看时的任务耗时。


## 分段视觉联调

本功能只用于静止的小车。先核对车上的 pm_vision 启动参数、相机别名和串口，确认 /dev/serial/by-id 下仅有主控一台设备。使用比赛程序默认波特率和相机参数。若实车另有矫正 YAML 或其他参数，需先同步到联调入口。安装前在调试服务目录执行以下只读检查。

```sh
python3 -c "from pathlib import Path; from vision_probe import adapt; p=Path('/home/jetson/pm_vision/vision_main.py'); compile(adapt(p.read_text(encoding='utf-8-sig')),str(p),'exec')"
```

更新 8090 服务、vision_probe.py 和两端网页，重启 robot-camera-bench。用 stm32-web-debug/USER/Template.uvprojx 构建网页调试固件，握手需含 PROBE。独立相机页面没有 DAPLink，请使用完整调试台。进入 04，登录、取得控制权、切调试模式、关闭预览相机。展开分段视觉联调，先测 x，再实扫二维码。手填任务码只影响本次物料任务，不写主控任务库或比赛配置。

每次请求都新开子进程，只在内存中调整已安装调度器的初始化和串口入口，加载模型可能较慢。没有扫码缓存跨任务复用。收到有效相机帧后才允许发送，扫码第一包通过两端校验后再请求第二包。取消时结束本次等待，不会发运动指令。停止轮询约 7 秒后回收进程，子进程最长 60 秒。若掉线请等待主控 15 秒接收超时，再重新连接。

监控比对串口写入成功的完整帧与 STM32 校验帧头尾后报告的 9 字节。协议无事务号，不能排除内容相同的延迟包。通信一致只代表数据相同，识别是否成功另看结果。比赛模式不启用该联调进程。

## 比赛就绪检查

连接后所有已登录成员可在相机监看中手动检查。控制者确认静止并切到比赛后自动弹出结果。POST /camera/readiness/front 只读取设备、配置、进程和本次日志，不开相机、不写串口。设备在位不代表能取帧。扫码和避障检查启动记录，朝下按任务启动。握手写入记录不证明 STM32 已收到，等待指令属正常情况。若最近 512 KiB 日志缺少对应启动记录，部分结果显示待核实。Wi-Fi 状态不代表公网可达，也不影响本地比赛。切回调试仍需控制权和静止确认。

## 维护热点服务

在 Nano 上将 install_wifi.sh、nano_cameras.py、yyb_wifi.py、wifi_tls.py 和 robot-wifi-tls.service 放在同一临时目录后再运行安装脚本。脚本会重启调试服务，须在调试模式下关闭相机后执行。新设备生成证书后需同步公开证书到客户端，私钥只保留在 Nano。
