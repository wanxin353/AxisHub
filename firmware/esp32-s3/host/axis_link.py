import asyncio
import json
import os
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


ARM_TERMS = (
    "机械臂，第一轴，第二轴，第三轴，第四轴，第五轴，第六轴，关节角度，绝对角度，"
    "负角度，速度，轴使能，轴失能，力矩，扭矩，归零，设零，软件零点，当前姿态，停止"
)


class Speech:
    def __init__(self):
        self.model = None
        self.lock = threading.Lock()

    def load(self, local_only=False):
        from faster_whisper import WhisperModel

        with self.lock:
            if self.model is None:
                models = Path(__file__).resolve().parents[2] / "本地ai部署" / ".models"
                local = models / "whisper-small"
                if local_only and not (local / "model.bin").is_file():
                    return
                source = str(local) if (local / "model.bin").is_file() else "small"
                self.model = WhisperModel(source, device="cpu", compute_type="int8")

    def transcribe(self, pcm):
        import numpy as np

        self.load()
        samples = np.frombuffer(pcm, dtype="<i2").astype(np.float32) / 32768.0
        segments, _ = self.model.transcribe(
            samples, language="zh", vad_filter=True, beam_size=3,
            condition_on_previous_text=False, hotwords=ARM_TERMS,
            initial_prompt="这是普通话语音，内容可能是关于六轴机械臂的控制指令。请忠实转写数字、轴号和正负号。")
        return "".join(segment.text for segment in segments).strip()


async def interpret(key, text, device_tools, history=()):
    tools = [{"type": "function", "function": {"name": tool["name"],
              "description": tool["description"], "parameters": tool["inputSchema"]}}
             for tool in device_tools]
    model = os.getenv("DEEPSEEK_MODEL", "deepseek-v4-flash")
    system = f"""
你是机械臂语音助手，本次配置的 DeepSeek API 模型名是 {model}。用户问模型时可以告知。
用户输入可能是普通话的自动转写。允许依据动作词、机械臂对象和上下文纠正常见术语的同音词。
只纠正术语。轴号、角度、正负号和动作开关方向都不能猜。每次最多调用一个工具。
如果上一条助手消息是在确认一个具体动作，用户回复“对”“是”“没错”等时，结合上一轮确定的参数继续；参数齐全就调用对应工具，不要再问同一问题。如果上一轮列出多个选项，或上一条消息已经记录工具提交结果，单独回复“对”不能触发动作。
明确说“回到零度”表示移动到绝对角度 0 度；“把当前位置设成零度”表示设软件零点。例如明确说“把第三轴回到零度”即可调用 move(axis=3, angle=0, speed=20)。

- “当前姿态规定”“当前姿态规零”，在明确表达把当前姿态设为零的命令中，可按“当前姿态归零”理解，调用 zero。zero 只改软件零点，不让机械臂移动。“回到零位”或“让机械臂归零”可能指实际运动，含义不明先问。
- “力距”“力举”“立具”在机械臂语境里可能是“力矩”。明确说“打开第三轴力矩”可调用 enable(axis=3)，“关闭第二轴立具”可调用 disable(axis=2)。力矩读数、力矩大小与轴使能不同，此设备没有相应的力矩读数或调节工具。只说“打开机械臂的力举”时，先确认是要开启力矩并请对方指定 J1 到 J6 的哪一轴。
- “所有走的力距”可猜“所有轴的力矩”，但动作不明，应问是要查询还是要使能。只支持单轴使能和失能；明确要求全部轴时也应请用户指定单轴，不能自行挑一轴。“打开地局”信息不足，应简短询问。
- 移动只接受明确指定的单轴和绝对目标角度。“转到负十度”要保留负号，若没给轴号须追问。相对移动或轨迹请先问清楚。明确给了轴号与绝对角度但没指定速度时用 speed=20（每秒 2 度）。
- 读取在线状态、关节角度或软件零点用 status。动作工具由 ESP32 屏幕现场确认，不能把提议当成执行成功。
""".strip()
    messages = [{"role": "system", "content": system}]
    for previous_input, previous_reply in history:
        messages.extend([{"role": "user", "content": previous_input},
                         {"role": "assistant", "content": previous_reply}])
    messages.append({"role": "user", "content": text})
    async with httpx.AsyncClient(timeout=25) as client:
        response = await client.post("https://api.deepseek.com/chat/completions",
            headers={"Authorization": f"Bearer {key}"},
            json={"model": model,
                  "thinking": {"type": "disabled"}, "temperature": 0,
                  "messages": messages,
                  "tools": tools, "tool_choice": "auto"})
        if response.is_error:
            try:
                detail = response.json().get("error", {}).get("message", "")[:240].replace(key, "***")
            except (ValueError, AttributeError):
                detail = ""
            raise ValueError(f"DeepSeek HTTP {response.status_code} {detail}")
    message = response.json()["choices"][0]["message"]
    calls = message.get("tool_calls") or []
    if len(calls) > 1:
        raise ValueError("请一次只下达一条机械臂指令")
    if not calls:
        return message.get("content") or "没有识别到明确指令"
    call = calls[0]["function"]
    args = json.loads(call["arguments"])
    return call["name"], args
