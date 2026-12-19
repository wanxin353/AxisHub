# AxisHub 衡枢 · 六轴机械臂控制系统

面向 ZDT X57 V2 驱动的六轴机械臂。项目包含 Windows 上位机、浏览器 URDF 工作台，以及 ESP32-S3 和 STM32F407 两套触屏固件。

| 模块 | 主要功能 | 技术 |
| --- | --- | --- |
| [桌面上位机](desktop/6轴机械臂) | 关节点动、示教点、离线仿真、串口状态读取、软限位和通信超时处理 | Python、PySide6、pyserial |
| [URDF 工作台](desktop/URDF查看器) | URDF/STL 模型预览、关节映射、正运动学试算、末端位置求解和控制器反馈同步 | Node.js、Three.js、urdf-loader |
| [ESP32-S3 触屏面板](firmware/esp32-s3) | 六轴正运动学、梯度下降逆解、3D 预览和本地语音控制。各控制方式使用同一套关节速度与加速度配置 | ESP-IDF、C、USB CDC、UART、FunASR、Qwen、MCP |
| [STM32F407 触屏面板](firmware/stm32f407) | LVGL 触屏界面、机械臂姿态显示和 USART2 驱动通信 | C、STM32 HAL、LVGL、CMake |

## 六轴机械臂整机模型

SolidWorks 整机装配图展示了底座、关节连接件与步进电机的安装关系。

![AxisHub 衡枢六轴机械臂 SolidWorks 整机装配图](docs/images/solidworks-full-assembly.png)

## 运行桌面演示

在 Windows 安装 Python 3.11+ 和 Node.js，从仓库根目录运行以下 PowerShell 命令。上位机默认使用离线仿真。

```powershell
python -m pip install -r './desktop/6轴机械臂/requirements.txt'
npm --prefix './desktop/URDF查看器' ci
python './desktop/6轴机械臂/main.py' --viewer
```

单独运行 URDF 工作台可执行 `node './desktop/URDF查看器/server.cjs'`。上位机串口配置、自动化测试和实机接线说明见[桌面上位机文档](desktop/6轴机械臂/README.md)。

## ESP32-S3 运动学预览

下载并打开[离线交互预览](firmware/esp32-s3/AxisHub-交互预览.html)，选择「运动学正逆解」，选中 X 行，点 `+10`，再点「逆解」和「预览解」即可查看模型变化。预览不连接硬件。坐标系、关节限位和编译步骤见[面板说明](firmware/esp32-s3/README.md)。

## STM32F407 屏幕姿态预览

![STM32F407 控制面板显示机械臂 3D 姿态](docs/images/stm32-lcd-preview.png)

## 依赖与许可

STM32 HAL、CMSIS、LVGL 及 ESP32 面板使用的 Noto Sans SC 字形附带各自的许可文件。桌面依赖由 Python 和 npm 安装。
