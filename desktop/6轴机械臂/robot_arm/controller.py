"""Single-owner I/O worker; GUI never blocks on serial transactions.

Six-axis moves are validated together, then sent as individual absolute moves.
There is deliberately no claim of cross-port hardware synchronisation.
"""
from __future__ import annotations

import copy
import logging
import math
import queue
import threading
import time
from logging.handlers import RotatingFileHandler

from PySide6.QtCore import QObject, Signal

from .config import ROOT, RobotConfig
from .protocol import Protocol
from .transport import SerialTransport


class AxisOffline(Exception):
    pass


class Controller(QObject):
    snapshot_changed = Signal(object)
    log_message = Signal(str)

    def __init__(self, config: RobotConfig):
        super().__init__()
        config.validate()
        self.config = copy.deepcopy(config)
        self._lock = threading.RLock()
        self._jobs = queue.Queue(maxsize=8)
        self._stop_event = threading.Event()
        self._quit_event = threading.Event()
        self._thread = None
        self._transports = {}
        self._protocols = {}
        self._active = {}
        self._members = set()
        self._deadline = 0.0
        self._last_tick = time.monotonic()
        self._generation = 0
        self._state = self._new_state()
        self._logger = logging.getLogger(f"robot_arm.{id(self)}")
        self._logger.setLevel(logging.INFO)
        self._logger.propagate = False
        try:
            (ROOT / "logs").mkdir(exist_ok=True)
            handler = RotatingFileHandler(ROOT / "logs" / "controller.log", maxBytes=2_000_000, backupCount=3, encoding="utf-8")
            handler.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
            self._logger.addHandler(handler)
        except OSError:
            self._logger.addHandler(logging.NullHandler())

    def _new_state(self):
        return dict(connected=False, simulation=True, latched=False, referenced=False,
                    setup_confirmed=False, busy=False, message="未连接 · 默认离线仿真",
                    axes=[dict(name=a.name,joint_deg=0.0,motor_deg=0.0,speed_deg_s=0.0,
                               target_deg=0.0,enabled=False,reached=True,voltage=0.0,
                               fault="",online=False,ready=False,position_scale=10,
                               timestamp=0.0) for a in self.config.axes])

    def snapshot(self):
        with self._lock:
            return copy.deepcopy(self._state)

    def _emit(self):
        self.snapshot_changed.emit(self.snapshot())

    def _log(self, message):
        self._logger.info(message)
        self.log_message.emit(time.strftime("%H:%M:%S") + "  " + message)

    def _clear_jobs(self):
        while True:
            try:
                self._jobs.get_nowait()
            except queue.Empty:
                break

    def set_config(self, config):
        if self._thread and self._thread.is_alive():
            raise ValueError("请先断开连接再修改配置")
        config.validate()
        self.config = copy.deepcopy(config)
        with self._lock:
            self._state = self._new_state()
        self._emit()

    def connect_controller(self, simulation=True):
        if self._thread and self._thread.is_alive():
            self._log("连接操作尚未结束")
            return
        self.config.validate()
        if not simulation:
            for b in self.config.buses:
                if any(a.bus == b.name for a in self.config.axes) and not b.port.strip():
                    raise ValueError(f"请为串口组 {b.name} 选择 COM 口")
        self._clear_jobs()
        self._stop_event.clear()
        self._quit_event.clear()
        self._active.clear()
        self._members.clear()
        with self._lock:
            self._state = self._new_state()
            self._state.update(simulation=bool(simulation),busy=True,message="正在连接…")
        self._emit()
        self._thread = threading.Thread(target=self._run, name="robot-serial-worker", daemon=True)
        self._thread.start()

    def _enqueue(self, name, *args):
        with self._lock:
            if not self._state["connected"] or self._quit_event.is_set():
                self._log("请先连接")
                return
            if name in ("move","slider","jog","enable") and self._state["latched"] and not (name == "enable" and not args[0]):
                self._log("停止已锁定，请检查状态后解除锁定")
                return
            generation = self._generation
        try:
            self._jobs.put_nowait((generation,name,args))
        except queue.Full:
            self._log("操作队列已满，请等待当前操作完成")

    def enable_all(self, enabled=True):
        self._enqueue("enable",bool(enabled))

    def move_slider(self, index, target, speed):
        self._enqueue("slider", {index:float(target)}, float(speed))

    def move_joint(self, index, target, speed):
        self._enqueue("move",{index:float(target)},float(speed))

    def move_all(self, targets, speed):
        if len(targets) != 6:
            raise ValueError("六轴点位必须提供 6 个关节角度")
        self._enqueue("move",dict(enumerate(map(float,targets))),float(speed))

    def move_targets(self, targets, speed):
        self._enqueue("move",dict(targets),float(speed))

    def jog(self, index, delta, speed):
        self._enqueue("jog",index,float(delta),float(speed))

    def confirm_setup(self):
        self._enqueue("setup")

    def set_zero(self):
        self._enqueue("zero")

    def reset_stop(self):
        self._enqueue("reset")

    def stop(self):
        with self._lock:
            self._state["latched"] = True
            self._state["message"] = "停止锁定 · 正在请求各轴停止"
            self._generation += 1
            self._stop_event.set()
            self._clear_jobs()
        self._emit()

    def disconnect_controller(self):
        if self._thread and self._thread.is_alive():
            self.stop()
            self._quit_event.set()

    def shutdown(self):
        self.disconnect_controller()
        if self._thread:
            self._thread.join(timeout=3.0)

    def _check_cancelled(self):
        if self._stop_event.is_set() or self._quit_event.is_set():
            raise InterruptedError("操作已被停止请求取消")

    def _run(self):
        try:
            if self._state["simulation"]:
                self._members = set(range(6))
                with self._lock:
                    for a, s in zip(self.config.axes,self._state["axes"]):
                        s.update(online=True,ready=True,voltage=24.0,motor_deg=a.zero_motor_deg,timestamp=time.monotonic())
                    self._state.update(referenced=True,setup_confirmed=True)
            else:
                for b in self.config.buses:
                    self._check_cancelled()
                    if not any(a.bus == b.name for a in self.config.axes):
                        continue
                    protocol = Protocol(b.checksum)
                    transport = SerialTransport(b.port,b.baudrate,checksum=b.checksum,timeout=0.15,
                        logger=lambda direction,frame,name=b.name:self._log(f"[{name}] {direction} {frame.hex(' ').upper()}"))
                    self._transports[b.name] = transport
                    self._protocols[b.name] = protocol
                    transport.open()
                for i in range(6):
                    self._check_cancelled()
                    try:
                        self._poll_axis(i)
                        self._members.add(i)
                    except AxisOffline:
                        self._log(f"提醒：{self.config.axes[i].name} 未连接，已跳过")
            self._check_cancelled()
            with self._lock:
                self._state.update(connected=True,busy=False,message="仿真已连接" if self._state["simulation"] else "实机已连接 · 请确认参数并建立零点")
            self._log(self._state["message"])
            self._log(self._availability())
            self._emit()
            poll_index = 0
            next_poll = next_emit = 0.0
            self._last_tick = time.monotonic()
            while True:
                if self._stop_event.is_set():
                    self._perform_stop()
                    self._stop_event.clear()
                if self._quit_event.is_set():
                    break
                try:
                    generation, name, args = self._jobs.get_nowait()
                except queue.Empty:
                    name = None
                if name:
                    with self._lock:
                        cancelled = generation != self._generation
                    if not cancelled:
                        try:
                            self._dispatch(name,args)
                        except InterruptedError:
                            pass
                        except (ValueError, RuntimeError) as exc:
                            self._log(f"操作未完成：{exc}")
                        except Exception as exc:
                            self._fault_stop(f"通信异常：{exc}")
                now = time.monotonic()
                if self._state["simulation"]:
                    self._advance_simulation(now)
                elif now >= next_poll and not self._stop_event.is_set() and self._members:
                    if poll_index not in self._members:
                        poll_index = min(self._members)
                    try:
                        self._poll_axis(poll_index)
                        s = self._state["axes"][poll_index]
                        if s["fault"] and not self._state["latched"]:
                            self._fault_stop(f"{s['name']}：{s['fault']}")
                    except InterruptedError:
                        pass
                    except Exception as exc:
                        with self._lock:
                            self._state["axes"][poll_index].update(online=False,fault="通信中断")
                        if not self._state["latched"]:
                            self._fault_stop(f"{self.config.axes[poll_index].name} 轮询失败：{exc}")
                    poll_index = (poll_index + 1) % 6
                    next_poll = time.monotonic() + 0.04
                self._check_completion()
                if now >= next_emit:
                    self._emit()
                    next_emit = now + 0.1
                self._stop_event.wait(0.01)
        except InterruptedError:
            if self._transports:
                self._perform_stop()
        except Exception as exc:
            self._log(f"连接失败：{exc}")
            with self._lock:
                self._state.update(latched=True,message=f"连接失败：{exc}")
            if self._transports:
                self._perform_stop()
        finally:
            for transport in self._transports.values():
                try:
                    transport.close()
                except Exception:
                    pass
            self._transports.clear()
            self._protocols.clear()
            self._active.clear()
            self._members.clear()
            with self._lock:
                self._state.update(connected=False,busy=False,referenced=False,setup_confirmed=False)
                if not self._state["message"].startswith("连接失败"):
                    self._state["message"] = "已断开 · 再次连接需重新建立实机零点"
                for s in self._state["axes"]:
                    s.update(online=False,ready=False)
            self._emit()

    def _request(self, index, method, *args, **kwargs):
        self._check_cancelled()
        a = self.config.axes[index]
        frame = getattr(self._protocols[a.bus],method)(a.address,*args,**kwargs)
        result = self._transports[a.bus].request(frame,optional=method.startswith("read_"))
        if result is None:
            with self._lock:
                self._state["axes"][index].update(online=False,ready=False,enabled=False)
            raise AxisOffline(f"{a.name} 地址 {a.address} 未应答")
        return result

    def _availability(self):
        missing = [s["name"] for s in self._state["axes"] if not s["online"]]
        return f"在线 {6-len(missing)}/6" + (" · 未连接："+"、".join(missing)+"（已跳过）" if missing else "")

    @staticmethod
    def _ack(result):
        if result.get("status") != 0x02:
            raise RuntimeError(f"驱动器拒绝命令，状态码 0x{result.get('status',0):02X}")

    def _poll_axis(self, index):
        a = self.config.axes[index]
        # Fixed-length individual reads also work on firmware without 0x43 support.
        ready_result = self._request(index,"read_ready")
        position = self._request(index,"read_position")["value"]
        speed = self._request(index,"read_speed")["value"]
        status = self._request(index,"read_status")["value"]
        voltage = self._request(index,"read_voltage")["value"]
        ready = ready_result["value"]
        fault = "堵转/堵转保护" if status & 0x0C else ""
        if ready & 0x08:
            fault = "驱动器回零失败"
        elif ready & 0x04:
            fault = "驱动器正在回零"
        elif ready & 0x03 != 0x03:
            fault = "编码器或校准表未就绪"
        with self._lock:
            self._state["axes"][index].update(motor_deg=position,joint_deg=a.to_joint(position),
                speed_deg_s=a.direction*speed*6.0/a.ratio,enabled=bool(status&1),reached=bool(status&2),
                online=True,ready=(ready&0x0F)==0x03,fault=fault,voltage=voltage,
                position_scale=ready_result.get("position_scale",100 if ready&0x80 else 10),timestamp=time.monotonic())

    def _refresh_all(self):
        if not self._state["simulation"]:
            for i in sorted(self._members):
                self._poll_axis(i)

    def _healthy(self):
        if not self._members:
            raise ValueError("当前没有在线驱动器，请检查接线后重新连接")
        for i in sorted(self._members):
            s = self._state["axes"][i]
            if not s["online"] or not s["ready"] or s["fault"]:
                raise ValueError(f"{s['name']} 未就绪：{s['fault'] or '离线'}")
            if time.monotonic()-s["timestamp"] > 2.0:
                raise ValueError(f"{s['name']} 反馈已过期")

    def _dispatch(self, name, args):
        self._check_cancelled()
        if name == "reset":
            self._refresh_all()
            self._healthy()
            with self._lock:
                self._state.update(latched=False,message="停止锁定已解除 · 等待新的运动指令")
            self._log("解除停止锁定；没有恢复先前运动")
        elif name == "setup":
            self.config.validate()
            with self._lock:
                self._state["setup_confirmed"] = True
            self._log("已确认关节方向、减速比、软限位和速度设置")
        elif name == "zero":
            if self._state["busy"]:
                raise ValueError("运动中不能建立零点，请先停止")
            if not self._state["setup_confirmed"]:
                raise ValueError("请先确认关节参数")
            self._refresh_all()
            self._healthy()
            if any(abs(self._state["axes"][i]["speed_deg_s"]) > 0.02 for i in self._members):
                raise ValueError("电机仍在运动，不能建立零点")
            with self._lock:
                for i in sorted(self._members):
                    a,s = self.config.axes[i],self._state["axes"][i]
                    a.zero_motor_deg = s["motor_deg"]
                    s.update(joint_deg=0.0,target_deg=0.0)
                self._state.update(referenced=True,message="在线轴的软件零点已建立 · "+self._availability())
            self._log("已建立本次连接的软件零点；未发送驱动器清零或自动回零命令")
        elif name == "enable":
            enabled = args[0]
            if self._state["busy"]:
                raise ValueError("请先停止运动，再修改使能")
            if enabled and self._state["latched"]:
                raise ValueError("请先解除停止锁定")
            try:
                if enabled:
                    self._refresh_all()
                    self._healthy()
                for i,s in enumerate(self._state["axes"]):
                    if i not in self._members:
                        continue
                    self._check_cancelled()
                    if not self._state["simulation"]:
                        self._ack(self._request(i,"enable",enabled))
                    with self._lock:
                        s["enabled"] = enabled
            except InterruptedError:
                raise
            except Exception as exc:
                self._fault_stop(f"使能操作未全部完成：{exc}")
                return
            self._log(("在线轴已使能 · " if enabled else "在线轴已解除使能 · ")+self._availability())
        elif name == "slider":
            self._move(*args, retarget=True)
        elif name == "move":
            self._move(*args)
        elif name == "jog":
            i,delta,speed = args
            if type(i) is not int or not 0 <= i < 6 or not math.isfinite(delta):
                raise ValueError("点动参数无效")
            if self._state["busy"]:
                raise ValueError("上一段运动尚未结束")
            self._refresh_all()
            self._move({i:self._state["axes"][i]["joint_deg"]+delta},speed)

    def _move(self, targets, speed, retarget=False):
        if self._state["latched"]:
            raise ValueError("停止已锁定")
        if self._state["busy"] and not (retarget and len(targets) == 1 and set(targets) == set(self._active)):
            raise ValueError("上一段运动尚未结束，请等待或停止")
        if not self._state["setup_confirmed"] or not self._state["referenced"]:
            raise ValueError("请确认关节参数并建立本次连接的软件零点")
        self._refresh_all()
        self._healthy()
        if not all(self._state["axes"][i]["enabled"] for i in self._members):
            raise ValueError("请先使能本次连接的在线轴")
        if any(type(i) is not int or not 0 <= i < 6 for i in targets):
            raise ValueError("关节序号无效")
        missing = [i for i in targets if i not in self._members]
        if missing:
            self._log("提醒：跳过未连接轴 "+"、".join(self.config.axes[i].name for i in missing))
        targets = {i:q for i,q in targets.items() if i in self._members}
        if not targets:
            raise ValueError("目标关节未连接")
        packets = []
        planned = {}
        duration = 0.0
        for i,target in targets.items():
            if type(i) is not int or not 0 <= i < 6:
                raise ValueError("关节序号无效")
            a,s = self.config.axes[i],self._state["axes"][i]
            a.validate_target(target,speed)
            if not s["enabled"]:
                raise ValueError(f"{a.name} 尚未使能")
            if not a.min_deg <= s["joint_deg"] <= a.max_deg:
                raise ValueError(f"{a.name} 当前位置超出软限位，请重新核实零点与限位")
            scale = s["position_scale"]
            motor_target = round(a.to_motor(target)*scale)/scale
            quantized_target = a.to_joint(motor_target)
            if not a.min_deg-1e-9 <= quantized_target <= a.max_deg+1e-9:
                raise ValueError(f"{a.name} 量化后的目标超出软限位")
            # Floor limits: rounding up would exceed the requested joint speed
            # and acceleration after the gearbox conversion.
            rpm = math.floor(a.motor_rpm(speed)*10+1e-9)/10
            accel = math.floor(a.motor_acceleration()+1e-9)
            actual_speed = rpm*6/a.ratio
            actual_accel = accel*6/a.ratio
            if rpm < 0.1 or accel < 1:
                raise ValueError(f"{a.name} 速度或加速度低于协议最小非零分辨率")
            p = Protocol() if self._state["simulation"] else self._protocols[a.bus]
            frame = p.move(a.address,motor_target,rpm,accel,
                           absolute=True,sync=False,position_scale=scale)
            packets.append((i,frame))
            planned[i] = (quantized_target,actual_speed)
            duration = max(duration,abs(quantized_target-s["joint_deg"])/actual_speed+2*actual_speed/actual_accel)
        # All targets and packet ranges have been validated before the first write.
        self._check_cancelled()
        try:
            for i,frame in packets:
                self._check_cancelled()
                if not self._state["simulation"]:
                    self._ack(self._transports[self.config.axes[i].bus].request(frame))
        except InterruptedError:
            raise
        except Exception as exc:
            self._fault_stop(f"运动下发未全部成功，已请求各轴停止：{exc}")
            return
        with self._lock:
            self._active = planned
            for i,(target,_) in planned.items():
                self._state["axes"][i].update(target_deg=target,reached=False)
            self._deadline = time.monotonic()+max(10.0,duration*2+5)
            self._state.update(busy=True,message="关节点位运动中 · 各轴独立梯形加减速")
        self._log("点位指令已接受："+", ".join(f"{self.config.axes[i].name}={q:g}°" for i,(q,_) in planned.items()))

    def _advance_simulation(self, now):
        dt = min(0.1,max(0.0,now-self._last_tick))
        self._last_tick = now
        with self._lock:
            for i,(a,s) in enumerate(zip(self.config.axes,self._state["axes"])):
                s["timestamp"] = now
                if i not in self._active:
                    continue
                target,speed = self._active[i]
                error = target-s["joint_deg"]
                accel = math.floor(a.motor_acceleration()+1e-9)*6/a.ratio
                desired = math.copysign(min(speed,math.sqrt(2*accel*abs(error))),error)
                v = s["speed_deg_s"]
                dv = accel*dt
                v += max(-dv,min(dv,desired-v))
                step = v*dt
                if abs(error) < 1e-5 or (step*error>=0 and abs(step)>=abs(error)):
                    s.update(joint_deg=target,speed_deg_s=0.0,reached=True)
                else:
                    s.update(joint_deg=s["joint_deg"]+step,speed_deg_s=v,reached=False)
                s["motor_deg"] = a.to_motor(s["joint_deg"])

    def _check_completion(self):
        if not self._active or self._stop_event.is_set():
            return
        if time.monotonic() > self._deadline:
            self._fault_stop("点位运动超时")
            return
        for i,s in enumerate(self._state["axes"]):
            if i not in self._members:
                continue
            if not s["online"] or s["fault"] or not s["enabled"] or not s["ready"]:
                self._fault_stop(f"{s['name']} 在运动中离线、失能或故障")
                return
            if time.monotonic()-s["timestamp"] > 2.0:
                self._fault_stop(f"{s['name']} 在运动中反馈超时")
                return
            a = self.config.axes[i]
            if not a.min_deg-0.01 <= s["joint_deg"] <= a.max_deg+0.01:
                with self._lock:
                    self._state["referenced"] = False
                self._fault_stop(f"{s['name']} 反馈位置超出软限位，请重新核实零点")
                return
        if any(not self._state["axes"][i]["reached"] or
               abs(self._state["axes"][i]["joint_deg"]-target)>max(0.01,0.5/self.config.axes[i].ratio)
               for i,(target,_) in self._active.items()):
            return
        with self._lock:
            self._active.clear()
            self._state.update(busy=False,message="点位运动已完成")
        self._log("所有运动关节已到达目标")

    def _fault_stop(self, message):
        self._log(message)
        if not self._state["simulation"]:
            with self._lock:
                self._state["referenced"] = False
        self.stop()

    def _perform_stop(self):
        failures = []
        if not self._state["simulation"]:
            # First issue stop to every bus, then check individual acknowledgements.
            for name,transport in self._transports.items():
                try:
                    transport.send(self._protocols[name].stop(0))
                except Exception as exc:
                    failures.append(f"{name}: {exc}")
            for i in sorted(self._members):
                a = self.config.axes[i]
                if a.bus not in self._transports:
                    continue
                try:
                    self._ack(self._transports[a.bus].request(self._protocols[a.bus].stop(a.address)))
                except Exception as exc:
                    failures.append(f"{a.name}: {exc}")
        with self._lock:
            self._active.clear()
            self._state.update(busy=False,latched=True,message="停止已锁定" if not failures else "停止已锁定 · 部分驱动器未确认停止")
            for s in self._state["axes"]:
                s["target_deg"] = s["joint_deg"]
                if self._state["simulation"]:
                    s.update(speed_deg_s=0.0,reached=True)
        self._log("已请求停止，保持使能状态；后续运动已锁定")
        if failures:
            self._log("无法确认所有轴停止："+"；".join(failures))
        self._emit()
