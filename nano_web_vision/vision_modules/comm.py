# -*- coding: utf-8 -*-
"""
工创赛·智能搬运 —— 视觉模块:通信抽象
=============================================================================
调度器不直接管相机/串口,通过这个抽象层拿指令、发结果。
现在支持两种"后端":
    1. 键盘模拟 (KeyboardCommandSource + PrintResultSink)
       —— 没接 STM32 时用,按 1/2/7/9 模拟串口指令
    2. 真串口   (SerialCommandSource + SerialResultSink)
       —— 装车后用,完全照金牌协议

【协议来源】金牌 zongchengxu20250724chusai.py + 2026-09-09 视觉定稿(主控未写)
    串口: 9600 8N1, timeout=0.1
    接收(STM32→视觉): readline() 读一行, 子串匹配指令字符
                      "1"->二维码(发两次) "2"->转盘定标 "4"->转盘三物块(第一圈)
                      "a"->转盘三物块(第二圈) "5"/"6"/"b"/"c"->爪子稳定
                      "7"->色环一标 "8"->色环精标 "9"->码垛一标
                      "d"/"0"->占位回全0 "r"->重启 "end"->结束
    发送(视觉→STM32): send_data(s)
                      s 每字符转ASCII -> 补齐到9字节 -> 包成 0xFF + 9字节 + 0xFE
                      例: "035802001" -> FF 30 33 35 38 30 32 30 30 31 FE
    启动握手: 发 "987654321" 告诉 STM32 视觉就绪
    超时兜底: 8秒没结果发 "000000000" (全零, 第9位'0'=没检测到)
    标志位: 回包第9位 '0'=失败(重测), '1'-'6'=成功且=颜色号/数字环号
            (不照金牌'4'=失败: 6色下绿色=4会撞车, 见 FAIL_SIGNAL 注释)

对外接口:
    CommandSource.get_command()   拿当前指令(str 或 None)
    ResultSink.send(cmd, result)  发结果
    ResultSink.handshake()        启动握手(仅串口需要)
=============================================================================
"""
import sys
import time

try:
    import serial  # pyserial
    _HAS_SERIAL = True
except ImportError:
    _HAS_SERIAL = False


# 指令映射(2026-09-17 改版: '2'/'3'/'4' 复用为爪下判色第1/2/3块)
# key 是 STM32 发来的字符;value 是中文描述(给提示用)。
# 【2026-09-17 定稿】转盘策略改"停-判-抓": 转盘转-停-转-停, 主控在每个停留
#   间隙发 '2'/'3'/'4', 视觉只在爪下 ROI 判"是不是本批第N个目标色",
#   连续稳定(STABLE_FRAMES帧)才回成功包, 转着的时候永远回失败兜底。
#   → '2'(旧:转盘定标) '4'(旧:三物块映射) 'a'(旧:第二圈映射) 的金牌语义退役,
#     '5'/'6'/'b'/'c' 不再使用。第二圈爪下判色用 a/b/c。
#   目标色视觉端自己从缓存任务码按序取: '2'=第1色 '3'=第2色 '4'=第3色
#   (第一圈=A+B组三色), 'a'=第1色 'b'=第2色 'c'=第3色(第二圈=C+D组三色)。
COMMANDS = {
    '1': '读二维码(STM32发两次: 第1次回A+B组, 第2次回C+D组, 各6字符)',
    '2': '爪下判色: 本批第1个目标色(稳定→发xxxx yyyy+色号, 否则回全0)',
    '3': '爪下判色: 本批第2个目标色(同上)',
    '4': '爪下判色: 本批第3个目标色(同上)',
    'a': '爪下判色(第二圈): 第1个目标色',
    'b': '爪下判色(第二圈): 第2个目标色',
    'c': '爪下判色(第二圈): 第3个目标色',
    '7': '色环对板中心(发1次, 扫空板回中间环ring2坐标 xxxx yyyy+数字, 可反复发)',
    '8': '色环精标',
    '9': '码垛定标',
    '0': '码垛精标(串口占位回全0, 照金牌)',
    'm': '码垛查坐标: batch2第1个色(稳定→发xxxx yyyy+色号, 否则回全0)',
    'n': '码垛查坐标: batch2第2个色(同上)',
    'o': '码垛查坐标: batch2第3个色(同上)',
    'g': '码垛对中: 回3物料中间块圆心 f"{x:04}{y:04}0"(第9位0占位, 不判色不依赖任务码)',
    'd': '偏航角: 3圆心(码垛物料/空环数字位)连线角度 {sign}{int2}{dec}00000, ±99.9°',
    'x': '圆盘对准: 车停到抓取位后发, 视觉报盘心像素 f"{cx:04}{cy:04}0"(第9位0占位)',
    'p': '避障检测(仅键盘调试, 串口协议未定; 原占o, 2026-09-21让给码垛)',
    'k': '障碍区格子定位 zone1: 俯视相机YOLO+IPM, 回数量+格号(如202170000)',
    'l': '障碍区格子定位 zone2: 同k, 用zone2标定',
    'r': '重置',
    't': '[调试] 手动切换相机: 关扫码相机开朝下(跳过扫码/避障, 直接测x等)',
    'q': '退出',
}

# ---- 协议常量(2026-09-09 定稿) ----
BAUDRATE = 9600
PACKET_HEAD = 0xFF
PACKET_TAIL = 0xFE
PACKET_PAYLOAD_LEN = 9
HANDSHAKE = '987654321'        # 视觉就绪信号
# 检测失败/超时兜底: 全零, 第9位'0'=没检测到(STM32 抖5mm重测)。
# ★不能照金牌用尾'4'=失败: 金牌3色成功位永远到不了'4'; 今年6色绿色=4,
#   成功包 xxxx yyyy4 会和失败标志撞车。定稿: 第9位'0'=失败, '1'-'6'=成功
#   且该位就是颜色号/数字环号, STM32 判断一句 packet[8] > '0'。
FAIL_SIGNAL = '000000000'


# =============================================================================
# 指令源
# =============================================================================
class KeyboardCommandSource:
    """
    【键盘模拟】STM32指令源。
    主循环把 cv2.waitKey 收到的字符喂进来,取走一次就清空(防重复触发)。
    """
    def __init__(self):
        self.last_key = None

    def feed_key(self, key_char):
        """主循环把 waitKey 的字符喂进来。返回是否是有效指令。"""
        if key_char is None:
            return False
        self.last_key = key_char
        return key_char in COMMANDS

    def get_command(self):
        """取走当前指令(取完清空,防止重复触发)。"""
        c = self.last_key
        self.last_key = None
        return c

    def close(self):
        pass


class SerialCommandSource:
    """
    【真串口】STM32指令源。照金牌 receive_data() + handle_serial_data()。
    非阻塞读一行,子串匹配指令字符。

    ★串口韧性补丁(2026-12-08): CH340 USB抖动(实测dmesg: urb stopped -32 →
    disconnect → 0.3s后重枚举)会让 in_waiting 抛 OSError: Errno 5, 原实现
    没接住 → vision_main 整个进程崩溃(网页/相机/切换全死)。
    现在 get_command() 全程 try 保护: 掉线即关废句柄、循环重试重开
    (设备重枚举约0.3s, 每轮循环~33ms, 几轮内必追上); 重开成功无缝继续,
    重开失败只丢本轮, 主循环/网页/相机完全不受影响。
    """
    _REOPEN_RETRY = 300     # 重连最大尝试次数(~10s, 每轮循环一次), 超过则下轮再试

    def __init__(self, port, baudrate=BAUDRATE):
        if not _HAS_SERIAL:
            raise RuntimeError('pyserial 未安装, 无法用串口模式。pip install pyserial')
        self._port = port           # 保存供重连用
        self._baudrate = baudrate
        # serial_for_url: 'COMx' 走真串口, 'socket://host:port' 走TCP(联调用)
        self.ser = serial.serial_for_url(
            port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            stopbits=serial.STOPBITS_ONE,
            parity=serial.PARITY_NONE,
            timeout=0.1,
        )
        self.last_data_time = time.time()
        self._dead = False          # 串口掉线标志(重连成功后清除)
        self._retry = 0
        self._pending = None        # 掉线期间发送失败待补发的payload
        print(f'  串口已打开: {port} @ {baudrate}')

    def _reopen(self):
        """掉线后重开串口。CH340 重枚举约0.3s, 每轮主循环试一次, 最多
        _REOPEN_RETRY 次; 失败静默(只打一次提示), 下轮循环再试。"""
        try:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = serial.serial_for_url(
                self._port,
                baudrate=self._baudrate,
                bytesize=serial.EIGHTBITS,
                stopbits=serial.STOPBITS_ONE,
                parity=serial.PARITY_NONE,
                timeout=0.1,
            )
            self._dead = False
            self._retry = 0
            print('  [串口] 掉线重连成功, 继续工作')
            # ★补发缓存: 掉线期间发送失败的结果在这里自动补发一次
            if self._pending is not None:
                pending, self._pending = self._pending, None
                try:
                    pkt = _format_payload(pending)
                    self.ser.write(pkt)
                    print(f'  [串口] 重连补发: {pending!r} -> '
                          f'{" ".join("%02x" % b for b in pkt)}')
                except Exception as e:
                    self._pending = pending   # 还是发不出去, 继续留着
                    print(f'  [串口] 补发失败({type(e).__name__}), 继续缓存')
        except Exception:
            self._retry += 1
            if self._retry == 1 or self._retry % 60 == 0:
                print(f'  [串口] 掉线, 重连中... (第{self._retry}次尝试, 设备重枚举中)')

    def get_command(self):
        """非阻塞读一行。匹配到指令字符就返回该字符,否则 None。
        全程 try 保护: 串口掉线(OSError/SerialException)不再杀死进程。"""
        # ---- 已知掉线状态: 每轮尝试重开, 不做读操作 ----
        if self._dead:
            self._reopen()
            return None
        try:
            if self.ser.in_waiting > 0:
                data = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not data:
                    return None
                self.last_data_time = time.time()
                print(f'  [串口收] {data!r}')
                # end 是多字符指令, 必须先判: 'end' 含 'd', 若逐字符先扫会把
                # 'end' 误识别为 'd'(线校正)。金牌的 in-data 顺序也有这个隐患,
                # 但金牌 STM32 端实际不发 end 所以没触发; 我们用 end 退出串口
                # 模式(vision_main), 所以必须先判 end。r 是单字符, 走下面的循环。
                if 'end' in data:
                    return 'end'
                # 金牌:子串匹配。返回第一个命中的指令字符
                for ch in data:
                    if ch in COMMANDS and ch not in ('q',):
                        return ch
                return None
            return None
        except (OSError, Exception) as e:
            # USB掉线(Errno 5)/设备消失等: 进入重连态, 下一轮循环重试
            # (readline 里原来的裸 except 已被这里覆盖, 语义不变)
            self._dead = True
            self._retry = 0
            print(f'  [串口] 收发异常({type(e).__name__}), 进入自动重连')
            return None

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()


# =============================================================================
# 结果出口
# =============================================================================
def _format_payload(result_str):
    """
    把结果字符串打包成金牌格式: 0xFF + 9字节ASCII + 0xFE。
    result_str 超过9字符截断,不足补0。
    """
    array = [ord(c) for c in str(result_str)]
    while len(array) < PACKET_PAYLOAD_LEN:
        # 用 '0'(0x30) 补齐, 不能用 0x00: STM32 端按 ASCII 解析, 空字节会截断/解析失败
        array.append(ord('0'))
    return bytes([PACKET_HEAD] + array[:PACKET_PAYLOAD_LEN] + [PACKET_TAIL])


class PrintResultSink:
    """
    【打印模拟】结果去向。把视觉结果打印到控制台。
    之后换串口:这里改成 send_data(f"{x:04}{y:04}{color}")。
    """
    def send(self, command, result):
        """command=触发指令, result=视觉返回的结果(字符串/dict/None)。"""
        if result is None:
            print(f'  [结果] {COMMANDS.get(command, command)}: 无结果')
            return
        if isinstance(result, dict):
            # 物料结果:打印人读格式,真机会发 send 字段
            name = result.get('color_name', '?')
            code = result.get('color', '?')
            print(f'  [结果] {COMMANDS.get(command, command)}: '
                  f'{name}({code}) 坐标({result.get("x")},{result.get("y")}) '
                  f'send={result.get("send")}')
        else:
            print(f'  [结果] {COMMANDS.get(command, command)}: {result}')

    def handshake(self):
        print(f'  [握手] (键盘模式不发握手, 真机发 {HANDSHAKE})')

    def send_raw(self, payload_str):
        """直接发一个原始字符串(比如失败信号),键盘模式只打印。"""
        print(f'  [发送] {payload_str}')

    def close(self):
        pass


class SerialResultSink:
    """
    【真串口】结果去向。照金牌 send_data()。
    物料结果发 9 字符: f"{x:04}{y:04}{color}"  例 "035802001"
    二维码结果发任务码补齐到9字节。

    用法:
        sink = SerialResultSink(ser)         # 复用一个已打开的串口对象
        sink = SerialResultSink.open(port)   # 自己开一个串口(指令源独立时用)
    """
    def __init__(self, ser):
        """兼容旧用法:直接传 serial.Serial 对象。
        ★2026-12-08: 与 SerialCommandSource 共用时建议传 source 对象
        (见 make_backends)——CH340 重连时 source.ser 会重新绑定新对象,
        持旧引用会导致重连后发送永远打在已关闭的旧句柄上。"""
        self._holder = [ser]
        print(f'  结果出口复用串口: {getattr(ser, "port", "?")}')

    @classmethod
    def from_source(cls, src):
        """★推荐: 传 SerialCommandSource, 发送动态取 src.ser(重连后自动跟随)。"""
        obj = cls.__new__(cls)
        obj._src = src
        print(f'  结果出口复用串口(动态跟随): {getattr(src.ser, "port", "?")}')
        return obj

    @property
    def ser(self):
        if hasattr(self, '_src'):
            return self._src.ser
        return self._holder[0]

    @classmethod
    def open(cls, port, baudrate=BAUDRATE):
        """自己开一个串口(指令源和结果出口分开时用)。"""
        if not _HAS_SERIAL:
            raise RuntimeError('pyserial 未安装, 无法用串口模式。pip install pyserial')
        # serial_for_url: 'COMx' 走真串口, 'socket://host:port' 走TCP(联调用)
        ser = serial.serial_for_url(
            port, baudrate=baudrate,
            bytesize=serial.EIGHTBITS, stopbits=serial.STOPBITS_ONE,
            parity=serial.PARITY_NONE, timeout=0.1,
        )
        print(f'  结果串口已打开: {port} @ {baudrate}')
        return cls(ser)

    def _send_str(self, s):
        """内部:把字符串打包发送,并打印。
        ★韧性1(2026-12-08): 发送时串口可能已掉线(CH340抖动), 原实现直接抛
        异常杀死进程。现在捕获并标掉线态, 不再崩进程。
        ★韧性2 补发缓存(2026-12-08): 掉线期间发送的结果存入 _pending,
        _reopen() 重连成功后自动补发一次——CH340 掉线周期(秒级)短于
        "收指令→检测→回包"耗时(约1s), 回包几乎必然撞掉线窗口, 纯丢弃
        会让主控永远收不到结果(x任务实测连挂8次)。"""
        pkt = _format_payload(s)
        try:
            self.ser.write(pkt)
            # py3.6 兼容(Nano): bytes.hex(sep) 的分隔符参数是 py3.8 才有的
            print(f'  [串口发] {s!r} -> {" ".join("%02x" % b for b in pkt)}')
        except (OSError, Exception) as e:
            self._pending = s
            print(f'  [串口] 发送失败({type(e).__name__}), 已缓存待重连后补发')

    def send(self, command, result):
        """
        command=触发指令, result=视觉返回的结果。
        result 可以是:
            str          直接当 payload 发(自行保证<=9字符,超了截断)
            dict         物料结果 {'x','y','color'} -> f"{x:04}{y:04}{color}"
            None         发失败兜底 FAIL_SIGNAL
        """
        if result is None:
            self._send_str(FAIL_SIGNAL)
            return
        if isinstance(result, dict):
            # 物料结果:只发 xxxx.yyyy.color
            payload = f"{result['x']:04}{result['y']:04}{result['color']}"
            self._send_str(payload)
            return
        # 字符串(如二维码任务码):截断到9字符
        self._send_str(str(result)[:PACKET_PAYLOAD_LEN])

    def handshake(self):
        """启动握手:发就绪信号。照金牌 run() 第一行。"""
        self._send_str(HANDSHAKE)
        print(f'  [握手] 已发送就绪信号 {HANDSHAKE}')

    def send_raw(self, payload_str):
        """直接发一个原始字符串(比如失败信号)。"""
        self._send_str(str(payload_str)[:PACKET_PAYLOAD_LEN])

    def close(self):
        # 复用指令源的串口对象时,由指令源负责关闭,这里不动
        pass


# =============================================================================
# 工厂:根据是否传 --serial 决定用哪套后端
# =============================================================================
def make_backends(use_serial, port, baudrate=BAUDRATE):
    """
    返回 (command_source, result_sink)。
    use_serial=True  -> 真串口(指令源和结果出口共用一个串口对象)
    use_serial=False -> 键盘模拟
    """
    if not use_serial:
        return KeyboardCommandSource(), PrintResultSink()

    if not _HAS_SERIAL:
        raise RuntimeError('pyserial 未安装: pip install pyserial')

    # 指令源和结果出口共用同一个串口(全双工,9600 8N1)
    src = SerialCommandSource(port, baudrate)
    # ★2026-12-08: 用 from_source 让 sink 动态跟随 src.ser——
    # _reopen() 重连会重新绑定新 serial 对象, sink 持旧引用会永远发送失败。
    sink = SerialResultSink.from_source(src)
    return src, sink
