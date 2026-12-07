# AxisHub 衡枢 · STM32F407 六轴控制面板

使用 STM32 HAL 和 LVGL 实现触屏交互，通过软件渲染显示机械臂姿态，经 USART2 与驱动器通信。

- `App/arm.c` 负责界面和关节控制，`App/view.c` 负责 3D 姿态显示。
- `App/drive.c` 负责驱动器串口收发，`BSP/` 包含 LCD 和触摸驱动。
- `Core/`、`Drivers/` 和 `Middlewares/` 提供初始化、芯片支持和 LVGL。

## 构建

安装 CMake 3.22+、Ninja 和 Arm GNU Toolchain，并将工具加到 PATH。从本目录执行：

```powershell
cmake --preset Release
cmake --build --preset Release
```

输出为 `build/Release/axishub.elf` 和 `build/Release/axishub.bin`。

[屏幕姿态预览](../../docs/images/stm32-lcd-preview.png) · [零位预览](../../docs/images/stm32-zero-pose.png)
