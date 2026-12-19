import asyncio
from collections import deque

import queue
import threading
from time import perf_counter
import tkinter as tk
from tkinter import ttk

from axis_link import Board, LocalOllama, Speech, available_ports, history_turn, interpret


def preload(speech, events):
    try:
        speech.load()
    except Exception as error:
        events.put(("log", f"VocoType 预加载失败 · {error}"))


class App:
    def __init__(self, root):
        self.root = root
        root.title("AxisHub 机械臂 · 本地 Qwen 控制")
        root.geometry("660x465")
        root.minsize(560, 400)
        content = ttk.Frame(root, padding=16)
        content.pack(expand=True, fill="both")
        content.columnconfigure(1, weight=1)
        content.rowconfigure(5, weight=1)

        self.ollama = LocalOllama()
        self.model = tk.StringVar()
        self.port = tk.StringVar()
        self.command = tk.StringVar()
        self.status = tk.StringVar()
        ttk.Label(content, text="本地 Qwen").grid(row=0, column=0, sticky="w", padx=(0, 8))
        self.model_box = ttk.Combobox(content, textvariable=self.model, state="readonly")
        self.model_box.grid(row=0, column=1, sticky="ew", pady=4)
        self.refresh = ttk.Button(content, text="刷新模型", command=self.refresh_models)
        self.refresh.grid(row=0, column=2, padx=(8, 0), sticky="ew")
        ttk.Label(content, text="USB 串口").grid(row=1, column=0, sticky="w")
        self.port_box = ttk.Combobox(content, textvariable=self.port, state="readonly",
                                    postcommand=self.refresh_ports)
        self.port_box.grid(row=1, column=1, sticky="ew", pady=4)
        self.refresh_ports()
        self.connect = ttk.Button(content, text="连接 ESP32", command=self.start)
        self.connect.grid(row=1, column=2, padx=(8, 0))
        ttk.Label(content, textvariable=self.status, wraplength=500).grid(
            row=2, columnspan=3, sticky="w", pady=10)
        ttk.Label(content, text="文字指令").grid(row=3, column=0, sticky="w")
        entry = ttk.Entry(content, textvariable=self.command)
        entry.grid(row=3, column=1, sticky="ew", pady=4)
        entry.bind("<Return>", lambda _: self.submit())
        self.send = ttk.Button(content, text="发送", command=self.submit, state="disabled")
        self.send.grid(row=3, column=2, padx=(8, 0))
        ttk.Label(content, text="语音输入请在 ESP32 屏幕上点「开始录音」。").grid(
            row=4, columnspan=3, sticky="w", pady=6)
        self.log = tk.Text(content, state="disabled", height=10, wrap="word")
        self.log.grid(row=5, columnspan=3, sticky="nsew")

        self.events = queue.SimpleQueue()
        self.commands = queue.Queue(maxsize=1)
        self.worker = None
        self.cancel = threading.Event()
        self.speech = Speech()
        self.closing = False
        self.refresh_models()
        threading.Thread(target=preload, args=(self.speech, self.events), daemon=True).start()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(100, self.poll)

    def refresh_models(self):
        self.status.set("正在检查本机 Ollama 和 Qwen 模型…")
        self.refresh.config(state="disabled")
        self.connect.config(state="disabled")
        self.model_box.config(state="disabled")

        def discover():
            try:
                self.post("models", self.ollama.models())
            except Exception as error:
                self.post("model_error", str(error))

        threading.Thread(target=discover, daemon=True).start()

    def refresh_ports(self):
        choices = [f"{port.device} — {port.description}" for port in available_ports()]
        self.port_box["values"] = choices
        if self.port.get() not in choices:
            self.port.set(choices[0] if choices else "")

    def post(self, kind, message=""):
        self.events.put((kind, message))

    def poll(self):
        while not self.events.empty():
            kind, message = self.events.get()
            if kind in ("ready", "status", "disconnected"):
                self.status.set(message)
            if kind in ("models", "model_error"):
                names = message if kind == "models" else []
                self.model_box.config(values=names, state="readonly")
                if self.model.get() not in names:
                    self.model.set(names[0] if names else "")
                self.refresh.config(state="normal")
                self.connect.config(state="normal" if names else "disabled")
                if names:
                    self.status.set("本地模型已就绪。请打开 ESP32 的「AI 控制」，选择 COM 口。")
                else:
                    self.status.set(message)
                    self.post("log", f"Ollama · {message}")
            elif kind == "ready":
                self.send.config(state="normal")
            elif kind == "disconnected":
                self.send.config(state="disabled")
                self.model_box.config(state="readonly")
                self.port_box.config(state="readonly")
                self.refresh.config(state="normal")
                self.connect.config(text="连接 ESP32", state="normal")
            elif kind == "log":
                self.log.config(state="normal")
                self.log.insert("end", message + "\n")
                self.log.see("end")
                self.log.config(state="disabled")
        if self.closing and (self.worker is None or not self.worker.is_alive()):
            self.root.destroy()
        else:
            self.root.after(100, self.poll)

    def start(self):
        if self.worker is not None and self.worker.is_alive():
            self.cancel.set()
            self.connect.config(state="disabled")
            self.status.set("正在断开 USB…")
            return
        model = self.model.get()
        if not model:
            self.status.set("请先刷新并选择本地 Qwen 模型。")
            return
        self.refresh_ports()
        port = self.port.get().split(" — ", 1)[0]
        if not port:
            self.status.set("没有发现 COM 口，请使用 USB 数据线连接 ESP32。")
            return
        self.commands = queue.Queue(maxsize=1)
        self.cancel.clear()
        self.model_box.config(state="disabled")
        self.port_box.config(state="disabled")
        self.refresh.config(state="disabled")
        self.connect.config(text="断开")
        self.status.set("正在连接 ESP32 USB 串口…")
        self.worker = threading.Thread(target=lambda: asyncio.run(self.run(port, model)), daemon=True)
        self.worker.start()

    def submit(self):
        text = self.command.get().strip()
        if text and str(self.send.cget("state")) == "normal":
            try:
                self.commands.put_nowait(text)
                self.command.set("")
            except queue.Full:
                self.post("log", "上一条文字指令正在等待处理。")

    def close(self):
        self.closing = True
        self.cancel.set()
        self.root.withdraw()

    async def run(self, port, model):
        end_status = "USB 串口已断开。"
        session = asyncio.create_task(self.session(port, model))
        while not session.done() and not self.cancel.is_set():
            await asyncio.sleep(0.1)
        if not session.done():
            session.cancel()
        try:
            await session
        except asyncio.CancelledError:
            pass
        except Exception as error:
            self.post("log", f"连接已结束 · {error}")
            end_status = f"连接已断开 · {error}"
        finally:
            self.post("disconnected", end_status)

    async def session(self, port, model):
        board = Board()
        await board.connect(port)
        try:
            self.post("ready", f"ESP32 已连接，使用本机 Ollama · {model}。")
            pending = False

            history = deque(maxlen=8)
            while board.is_connected:
                state = await board.read()
                action = state[3]
                if pending and not action:
                    status = {1: "已由 ESP32 提交，驱动反馈可用状态查询读取。", 2: "已在 ESP32 上取消。",
                              3: "轴无有效反馈，指令未提交。", 4: "确认已超时，指令未提交。",
                              5: "控制器忙，指令未提交。"}
                    outcome = status.get(state[4], "本次确认已结束。")
                    self.post("status", outcome)
                    self.post("log", outcome)
                    if history:
                        history[-1][-1]["content"] += f"\n设备反馈：{outcome}"
                    pending = False
                if state[0] == 2:
                    started = perf_counter()
                    self.post("status", "正在接收 USB 录音…")
                    pcm = await board.recording(
                        state, lambda pct: self.post("status", f"正在接收 USB 录音 {pct}%"))
                    self.post("log", f"USB 传输 {perf_counter() - started:.1f} 秒")
                    started = perf_counter()
                    self.post("status", "正在用本地 VocoType 转写…")
                    try:
                        command = await asyncio.to_thread(self.speech.transcribe, pcm)
                        self.post("log", f"本地转写 {perf_counter() - started:.1f} 秒")
                    except Exception as error:
                        self.post("log", f"本地转写失败 · {error}")
                        command = ""
                    if not command:
                        self.post("status", "没有识别到文字，可以重新录音。")
                elif state[0] == 0 and not action and not self.commands.empty():
                    command = self.commands.get_nowait()
                else:
                    command = ""
                if command:
                    self.post("log", f"输入  {command}")
                    self.post("status", f"本地 {model} 正在解析指令，首次加载可能较慢…")
                    try:
                        started = perf_counter()
                        decision = await interpret(model, command, board.tools, history)
                        self.post("log", f"本地 {model} · {perf_counter() - started:.1f} 秒")
                        if isinstance(decision, str):
                            reply = f"Qwen 回复（未发送指令）  {decision}"
                        else:
                            name, args = decision
                            result = await board.tool(name, args)
                            feedback = result["content"][0]["text"]
                            if name == "move":
                                summary = f"J{args['axis']} 到 {args['angle']} 度"
                            else:
                                summary = f"J{args['axis']} " if "axis" in args else ""
                                summary += name
                            reply = f"{summary}。设备响应：{feedback}"
                            pending = name != "status" and not result.get("isError")
                        history.append(history_turn(command, decision, reply))
                        self.post("log", reply)
                        status = "请在 ESP32 屏幕上确认或取消。" if pending else "ESP32 已连接。"
                    except Exception as error:
                        self.post("log", f"处理失败 · {error}")
                        status = "可以重试。"
                    self.post("status", status)
                await asyncio.sleep(0.24)
        finally:
            await board.disconnect()


if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    try:
        root.mainloop()
    finally:
        app.ollama.close()
        app.speech.close()
