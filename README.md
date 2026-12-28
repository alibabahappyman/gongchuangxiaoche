# 工创小车

## 电控

- 原车工程用 `yyb_stm32ceshi3/USER/Template.uvprojx`。
- 网页调试用 `stm32-web-debug/USER/Template.uvprojx`。该版本启用了 WEB_DEBUG_MODE。
- 使用 Keil µVision 打开对应工程。保留 C 源文件原编码。编译后核对目标板、程序模式和机械安全条件再手动烧录。
- 网页中的源码快照不会随 C 文件修改而自动刷新。

## 调试台

Windows 安装 Python 3 和 OpenSSH 客户端后运行「启动调试台.cmd」。主页面为 stm32-debug-console-v2.html。USB、局域网和 WiFi 辅助功能依赖本机服务及已配置的设备连接。查看相机访问码.cmd 读取管理员电脑上已有的凭据，克隆仓库不会获得密码。

## Nano

nano_cameras.py 是调试服务入口，camera_accounts.py 和 camera_team.py 负责认证与控制权。nano_web_vision 包含识别和标定模块。新设备需要另外配置相机、账号、OpenCV、NumPy、模型和现场参数。保留原机 best.onnx、ipm_zone1.json、ipm_zone2.json、vision_modules 下的 ring_yolo.onnx 和 ring_digit_cnn.onnx。比赛主程序及现场配置由车端维护。请勿用仓库目录整体覆盖实车。

## 协作

从最新 main 创建个人分支，提交并推送后发起 Pull Request。合并前检查页面与设备兼容性。GitHub 仓库公开，禁止提交密码、私钥、相机照片、账号数据库和实车标定文件。服务器网页发布、Nano 更新和 STM32 烧录分别管理。

## 网页发布

ECS 的 robot-web.timer 每两分钟从公开 main 分支读取 stm32-debug-console-v2.html。服务器使用预先安装的 sync_web.py 生成首页和 /debug/ 页面，再一次切换两个文件。首页使用比赛页的 HTTP 登录，视觉接口仍需团队账号。比赛监看页、服务器脚本、Nano 和电控不随网页更新。若仓库改为私有，需重新配置只读访问。原工程目录与本仓库相互独立，后续请在本仓库修改并推送。
