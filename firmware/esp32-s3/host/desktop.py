import asyncio
from collections import deque

import os
import queue
import threading
from time import perf_counter
import tkinter as tk
from tkinter import ttk

from axis_link import Board, Speech, available_ports, interpret


def preload(speech, events):
    try:
        speech.load(local_only=True)
    except Exception as error:
        events.put(("log", f"Whisper 预加载失败 · {error}"))


class App:
    def __init__(self, root):
        self.root = root
        root.title("AxisHub 机械臂 · AI 上位机")
        root.geometry("660x465")
        root.minsize(560, 400)
        content = ttk.Frame(root, padding=16)
        content.pack(expand=True, fill="both")
        content.columnconfigure(1, weight=1)
        content.rowconfigure(5, weight=1)

        self.key = tk.StringVar(value=os.getenv("DEEPSEEK_API_KEY", ""))
        self.port = tk.StringVar()
        self.command = tk.StringVar()
        self.status = tk.StringVar(value="用 USB 数据线连接 ESP32，打开「AI 控制」，选择 COM 口。")
        ttk.Label(content, text="DeepSeek API Key").grid(row=0, column=0, sticky="w", padx=(0, 8))
        key_entry = ttk.Entry(content, textvariable=self.key)
        key_entry.grid(row=0, column=1, columnspan=2, sticky="ew", pady=4)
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
        threading.Thread(target=preload, args=(self.speech, self.events), daemon=True).start()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(100, self.poll)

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
            if kind == "ready":
                self.send.config(state="normal")
            elif kind == "disconnected":
                self.send.config(state="disabled")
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
        key = self.key.get().strip()
        if not key:
            self.status.set("请粘贴 DeepSeek API Key。")
            return
        self.refresh_ports()
        port = self.port.get().split(" — ", 1)[0]
        if not port:
            self.status.set("没有发现 COM 口，请使用 USB 数据线连接 ESP32。")
            return
        self.commands = queue.Queue(maxsize=1)
        self.cancel.clear()
        self.connect.config(text="断开")
        self.status.set("正在连接 ESP32 USB 串口…")
        self.worker = threading.Thread(target=lambda: asyncio.run(self.run(port, key)), daemon=True)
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

    async def run(self, port, key):
        end_status = "USB 串口已断开。"
        session = asyncio.create_task(self.session(port, key))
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

    async def session(self, port, key):
        board = Board()
        await board.connect(port)
        try:
            self.post("ready", "ESP32 已连接。")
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
                    if history:
                        previous_input, previous_reply = history.pop()
                        history.append((previous_input, f"{previous_reply}\n设备反馈：{outcome}"))
                    pending = False
                if state[0] == 2:
                    started = perf_counter()
                    self.post("status", "正在接收 USB 录音…")
                    pcm = await board.recording(
                        state, lambda pct: self.post("status", f"正在接收 USB 录音 {pct}%"))
                    self.post("log", f"USB 传输 {perf_counter() - started:.1f} 秒")
                    started = perf_counter()
                    self.post("status", "正在用本地 Whisper 转写…")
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
                    self.post("status", "DeepSeek 正在判断要调用的工具…")
                    try:
                        started = perf_counter()
                        decision = await interpret(key, command, board.tools, history)
                        self.post("log", f"DeepSeek {perf_counter() - started:.1f} 秒")
                        if isinstance(decision, str):
                            reply = decision
                        else:
                            result = await board.tool(*decision)
                            feedback = result["content"][0]["text"]
                            reply = f"工具 {decision[0]}，参数 {decision[1]}。设备响应：{feedback}"
                            pending = decision[0] != "status" and not result.get("isError")
                        history.append((command, reply))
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
    App(root)
    root.mainloop()
