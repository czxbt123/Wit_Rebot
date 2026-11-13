# camera

相机驱动、时间戳和内参的适配层。每种相机使用独立目录，避免 SDK、
原生库和运行参数相互污染。

当前后端：

- `geminiproplus/`：Orbbec Gemini Pro Plus / Gemini OEM（PID `0614`）。

后续更换相机时，在本目录下新增平级后端，不将厂商 SDK 并入公共
视觉代码。
