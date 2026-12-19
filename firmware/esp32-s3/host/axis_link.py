import asyncio
import base64
import json
import os
import shutil
import subprocess
import threading
from time import monotonic
from pathlib import Path
from struct import pack

import httpx
import serial
from serial.tools import list_ports


def available_ports():
    return sorted(list_ports.comports(), key=lambda port: (port.vid != 0x303A, port.device))


class Board:
    def __init__(self):
        self.port = None
        self.closed = False
        self.lock = threading.Lock()
        self.rpc_id = 0
        self.heartbeat = None

    @property
    def is_connected(self):
        return self.port is not None and self.port.is_open

    async def connect(self, device):
        if not device:
            raise ValueError("请选择 ESP32 的 USB 串口")
        try:
            self.port = serial.Serial(device, 115200, timeout=2, write_timeout=2)
            self.port.reset_input_buffer()
            if await self.request("H") != b"AxisHub USB 1":
                raise ValueError("ESP32 固件的 USB 协议版本不匹配")
            await self.rpc("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                          "clientInfo": {"name": "AxisHub Windows", "version": "1.0"}})
            await self.rpc("notifications/initialized", notification=True)
            self.tools = (await self.rpc("tools/list"))["tools"]
            self.heartbeat = asyncio.create_task(self.keepalive())
        except BaseException:
            if self.port:
                self.port.close()
            raise

    def exchange(self, text):
        with self.lock:
            self.port.write(text.encode("ascii") + b"\n")
            deadline = monotonic() + 2
            while monotonic() < deadline:
                header = self.port.read_until(b"\n", 128)
                if not header.startswith(b"AXISUSB "):
                    continue
                kind, raw_size = header[8:].split()
                if kind not in (b"D", b"E"):
                    raise ValueError("USB 响应类型无效")
                size = int(raw_size)
                if not 0 <= size <= 4096:
                    raise ValueError("USB 响应长度无效")
                data = self.port.read(size)
                if len(data) != size:
                    raise ValueError("USB 数据未接收完整")
                if kind == b"E":
                    detail = {
                        b"ERR Open AI Control on ESP32": "请先在 ESP32 屏幕上打开「AI 控制」。",
                        b"ERR Open USB session": "设备的 USB 会话已结束，请重新连接。",
                    }
                    raise ValueError(detail.get(data, data.decode("ascii", "replace")))
                return data
            raise ValueError("ESP32 USB 无响应，请核对 COM 口、固件和数据线，并关闭烧录工具。")

    async def request(self, text):
        return await asyncio.to_thread(self.exchange, text)

    async def keepalive(self):
        try:
            while self.is_connected:
                await asyncio.sleep(3)
                await self.request("P")
        except (OSError, ValueError):
            return

    async def disconnect(self):
        if self.heartbeat:
            self.heartbeat.cancel()
            await asyncio.gather(self.heartbeat, return_exceptions=True)
            self.heartbeat = None
        if self.is_connected:
            try:
                await self.request("Q")
            except (OSError, ValueError):
                pass
            finally:
                self.port.close()

    async def read(self):
        return tuple(map(int, (await self.request("P")).split()))

    async def recording(self, state, progress=None):
        _, samples, generation, _, _, chunk = state
        if not 1 <= samples <= 80000 or not 20 <= chunk <= 4096:
            raise ValueError("设备录音参数无效")
        payload = bytearray()
        last_pct = -10
        for offset in range(0, samples, chunk):
            block = await self.request(f"A {generation} {offset}")
            if len(block) != min(chunk, samples - offset):
                raise ValueError("USB 录音分块不完整")
            payload.extend(block)
            pct = len(payload) * 100 // samples
            if progress and (pct - last_pct >= 10 or pct == 100):
                progress(pct)
                last_pct = pct
        await self.request("D")
        return b"".join(MULAW[sample] for sample in payload)

    async def rpc(self, method, params=None, *, notification=False):
        message = {"jsonrpc": "2.0", "method": method}
        if params is not None:
            message["params"] = params
        if not notification:
            self.rpc_id += 1
            message["id"] = self.rpc_id
        payload = json.dumps(message, separators=(",", ":"))
        if len(payload) >= 600:
            raise ValueError("MCP 请求过长")
        data = await self.request(f"M {payload}")
        if notification:
            return None
        response = json.loads(data)
        if response.get("id") != self.rpc_id or response.get("jsonrpc") != "2.0":
            raise ValueError("MCP 响应与请求不匹配")
        if "error" in response:
            raise ValueError(response["error"]["message"])
        return response["result"]

    async def tool(self, name, args):
        tool = next((tool for tool in self.tools if tool["name"] == name), None)
        if tool is None:
            raise ValueError("未知机械臂工具")
        props = tool["inputSchema"].get("properties", {})
        if name == "move" and "speed" in props:
            raise ValueError("开发板仍需单独指定速度，请先更新为统一读取机械臂配置的固件。")
        if type(args) is not dict or args.keys() != props.keys():
            raise ValueError("机械臂参数不完整")
        for key, bounds in props.items():
            if type(args[key]) is not int or not bounds["minimum"] <= args[key] <= bounds["maximum"]:
                raise ValueError(f"参数 {key} 超出允许范围")
        return await self.rpc("tools/call", {"name": name, "arguments": args})


def decode_sample(byte):
    value = byte ^ 255
    amplitude = (((value & 15) << 3) + 132) << ((value >> 4) & 7)
    amplitude -= 132
    return pack("<h", -amplitude if value & 128 else amplitude)


MULAW = tuple(map(decode_sample, range(256)))


class Speech:
    def __init__(self):
        self.process = None
        self.closed = False
        self.lock = threading.Lock()

    def receive(self):
        for line in self.process.stdout:
            if line.startswith("AXIS_ASR "):
                result = json.loads(line.removeprefix("AXIS_ASR "))
                if not result.get("success"):
                    raise ValueError(result.get("error", "VocoType 识别失败"))
                return result
        raise OSError("VocoType 进程已退出")

    def load(self):
        with self.lock:
            if self.closed:
                raise OSError("VocoType 已关闭")
            if self.process is not None and self.process.poll() is None:
                return
            default = Path.home() / "VocoType" / "outputs"
            outputs = Path(os.getenv("VOCOTYPE_OUTPUTS_DIR", default)).resolve()
            repo = Path(os.getenv("VOCOTYPE_REPO_DIR", outputs.parent / "work" / "vocotype-cli-master")).resolve()
            python = repo / ".venv" / "Scripts" / "python.exe"
            if not python.is_file() or not (outputs / "models" / "iic").is_dir():
                raise FileNotFoundError(f"找不到 VocoType 的 Python 环境或模型目录：{outputs}")
            env = {**os.environ, "VOCOTYPE_MODELS_DIR": str(outputs / "models"),
                   "PYTHONUTF8": "1", "FUNASR_DEVICE": "cpu"}
            worker = Path(__file__).with_name("vocotype_worker.py")
            self.process = subprocess.Popen(
                [str(python), "-u", str(worker)], cwd=repo, env=env,
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                text=True, encoding="utf-8", creationflags=subprocess.CREATE_NO_WINDOW)
            try:
                if self.closed:
                    raise OSError("VocoType 已关闭")
                self.receive()
            except Exception:
                self.process.kill()
                self.process.wait()
                self.process = None
                raise

    def transcribe(self, pcm):
        self.load()
        with self.lock:
            self.process.stdin.write(base64.b64encode(pcm).decode("ascii") + "\n")
            self.process.stdin.flush()
            return self.receive()["text"]

    def close(self):
        self.closed = True
        process = self.process
        if process is not None and process.poll() is None:
            process.stdin.close()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


OLLAMA_URL = "http://127.0.0.1:11434"
DEFAULT_QWEN = "qwen3:4b-instruct"


def local_qwen(name, info):
    # A model family alone is insufficient: other models can use Qwen weights.
    return (isinstance(name, str) and name.lower().split("/")[-1].startswith("qwen")
            and "cloud" not in name.lower() and not info.get("remote_host")
            and not info.get("remote_model")
            and "tools" in info.get("capabilities", ["tools"]))


class LocalOllama:
    """Reuse the local service, or start one for this window only."""
    def __init__(self):
        self.process = None
        self.closing = threading.Event()
        self.lock = threading.Lock()

    def start(self):
        with self.lock:
            if self.closing.is_set() or (self.process and self.process.poll() is None):
                return
            executable = shutil.which("ollama")
            if not executable:
                raise FileNotFoundError("未找到 Ollama，请启动本机 Ollama 后刷新。")
            env = {**os.environ, "OLLAMA_HOST": OLLAMA_URL, "OLLAMA_NO_CLOUD": "1",
                   "OLLAMA_NOPRUNE": "1"}
            if Path(r"D:\ollama\manifests").is_dir():
                env.setdefault("OLLAMA_MODELS", r"D:\ollama")
            self.process = subprocess.Popen(
                [executable, "serve"], env=env, stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))

    def models(self):
        with httpx.Client(base_url=OLLAMA_URL, trust_env=False,
                          timeout=httpx.Timeout(30, connect=1)) as client:
            try:
                response = client.get("/api/tags")
            except (httpx.ConnectError, httpx.ConnectTimeout):
                self.start()
                deadline = monotonic() + 30
                while not self.closing.wait(0.3):
                    try:
                        response = client.get("/api/tags")
                        break
                    except (httpx.ConnectError, httpx.ConnectTimeout):
                        if self.process.poll() is not None or monotonic() > deadline:
                            raise OSError("本机 Ollama 启动失败，请启动 Ollama 后刷新。")
                else:
                    return []
            response.raise_for_status()
            names = [m["name"] for m in response.json()["models"] if local_qwen(m.get("name"), m)]
            if not names:
                raise ValueError("未找到支持工具调用的本地 Qwen，请检查 Ollama 模型目录后刷新。")
            return sorted(names, key=lambda name: (name != DEFAULT_QWEN, name))

    def close(self):
        self.closing.set()
        with self.lock:
            if self.process and self.process.poll() is None:
                self.process.terminate()
                self.process.wait(timeout=5)


def qwen_tool(tool):
    # Ollama requires an explicit properties object even for no-argument tools.
    parameters = {"properties": {}, "required": [], **tool["inputSchema"]}
    description = tool["description"]
    if tool["name"] == "move":
        description = "将指定单轴移动到绝对角度。angle 为整数度。速度和加速度由 ESP32 读取该轴已保存的配置。"
    return {"type": "function", "function": {"name": tool["name"],
            "description": description, "parameters": parameters}}


def parse_decision(message):
    calls = message.get("tool_calls") or []
    if len(calls) > 1:
        raise ValueError("请一次只下达一条机械臂指令")
    if not calls:
        return message.get("content") or "没有识别到明确指令"
    call = calls[0]["function"]
    args = call["arguments"]
    if isinstance(args, str):
        args = json.loads(args)
    if not isinstance(args, dict):
        raise ValueError("本地 Qwen 返回的工具参数无效。")
    if call["name"] == "move" and "speed" in args:
        # Ignore a speed copied from older conversations. The board owns the rate.
        args = {k: v for k, v in args.items() if k != "speed"}
    return call["name"], args


def history_turn(text, decision, reply):
    """Keep actual board feedback separate from the model's own replies."""
    user = {"role": "user", "content": text}
    if isinstance(decision, str):
        return [user, {"role": "assistant", "content": decision}]
    name, args = decision
    call = {"function": {"name": name, "arguments": args}}
    return [user, {"role": "assistant", "content": "", "tool_calls": [call]},
            {"role": "tool", "tool_name": name, "content": reply}]


async def interpret(model, text, device_tools, history=()):
    if (history and history[-1][-1]["role"] == "tool"
            and text.strip(" 。！!，,？?") in {"对", "对的", "是", "是的", "没错", "确认", "好", "好的"}):
        return "上一条指令已有设备反馈。如需新的动作，请说出具体指令。"
    tools = [qwen_tool(tool) for tool in device_tools]
    system = f"""
你是六轴机械臂的语音助手，当前使用本地模型 {model}。输入可能来自 VocoType 普通话转写。
先结合最近对话理解动作、轴号和目标。可纠正常见同音术语，保留用户明确说出的数字、单位、正负号和开关方向。缺一个必要参数时，只问那个参数。每次最多调用一个工具。

关节与运动
- “J3”“第三轴”“三号关节”都指 axis=3。“把第三回到零度”在单轴移动语境下指 J3 到绝对 0 度。
- 移动只传 axis 和 angle。每次都使用屏幕「机械臂配置」保存的速度和加速度，不询问或填写速度，不把速度数字当成角度。用户单独要求调速时，提示在屏幕上修改配置，不发起移动。
- “让二轴到负十五度，每秒一点五度” → move(axis=2, angle=-15)。“J4 到 20 度” → move(axis=4, angle=20)。
- “三轴再转十度”“往左十度”是相对运动，本工具只接受绝对目标。询问目标角度，别把增量当目标或自行用旧读数换算。
- “读六个轴现在多少度”“看看关节有没有在线” → status。“停一下”“停止所有轴” → stop。“取消刚才那条”优先提示在屏幕点取消；它与停止正在进行的运动是两件事。

移动到零度与设零
- “把第三轴回到零度” → move(axis=3, angle=0)。
- “把现在这个姿态当零点”“把当前位姿设为软件零点”“把当前姿态规定／规零” → zero。该工具重设六轴软件零点，机械臂不会因此移动。
- 只有“归零”“回原点”“复位”时，问是移动到某一轴的 0 度，还是把当前姿态设为软件零点。

使能、失能与力矩
- “使能第三轴”“给第三轴上使能”“打开第三轴力矩” → enable(axis=3)。“第二轴失能”“撤掉第二轴使能”“关闭第二轴立具” → disable(axis=2)。
- 力距、力举、立具、力矩在机械臂语境中可能都指力矩；“走”也可能是“轴”。“打开机械臂的力举”要问哪一轴；“所有走的力距”要问是查询、调节还是使能。单凭“打开地局”不能确定动作。
- 查询力矩数值、调节力矩大小和使能不同。当前工具不能读取或调节力矩，不能用 status 假装有力矩读数。
- 使能和失能只支持单轴。要求全部轴时，说明当前只支持单轴，并问先操作哪一轴。

多轮确认
- 如果上一条助手消息明确确认一个完整动作，例如“把 J3 移到 0 度吗？”，用户回复“对”“是”“没错”时使用该动作及参数。
- 如果上一条问“J2 还是 J3？”，用户回复“对”没有选轴。只追问轴号。如果用户改口“第四轴，其他一样”，用 J4 和仍然适用的已确认参数。
- 已提交、取消、超时或完成的请求，不能因单独回复“对”而再次提交。动作工具会提交到 ESP32 屏幕等待现场确认，不能声称已经执行。
""".strip()
    messages = [{"role": "system", "content": system}]
    for turn in history:
        messages.extend(turn)
    messages.append({"role": "user", "content": text})
    try:
        async with httpx.AsyncClient(base_url=OLLAMA_URL, trust_env=False,
                                     timeout=httpx.Timeout(120, connect=3)) as client:
            # Check the actual model before sending text, including after a service restart.
            info = await client.post("/api/show", json={"model": model})
            info.raise_for_status()
            if not local_qwen(model, info.json()):
                raise ValueError("请选择支持工具调用的本地 Qwen 模型。")
            response = await client.post("/api/chat", json={
                "model": model, "messages": messages, "tools": tools,
                "stream": False, "think": False,
                "options": {"temperature": 0, "num_predict": 256}})
            response.raise_for_status()
    except httpx.TimeoutException as error:
        raise TimeoutError("本地 Qwen 响应超时，未发送指令。") from error
    except httpx.HTTPStatusError as error:
        raise ValueError(f"Ollama 请求失败 HTTP {error.response.status_code}，请检查模型并刷新。") from error
    except httpx.RequestError as error:
        raise OSError("无法连接本机 Ollama，请断开 USB 会话后刷新模型。") from error
    result = response.json()
    if not result.get("done") or result.get("done_reason") == "length":
        raise ValueError("本地 Qwen 回复不完整，未发送指令。")
    return parse_decision(result["message"])
