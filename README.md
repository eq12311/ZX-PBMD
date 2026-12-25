# 众鑫胚布码垛项目（ZX-PBMD）

众鑫项目「胚布码垛」的机械臂控制程序与视觉识别程序源码汇总仓库。

仓库顶层按职责分为两个目录：

```
ZX-PBMD/
├── robot/    机械臂控制程序（上位机 + RCS/PLC/动作/打印等）
└── vision/   视觉识别程序（D435 相机 + ONNX 模型）
```

## robot/ —— 机械臂控制程序

来源：`fabric3.23b - 副本10.17自动视觉测试前.zip` 内的主目录 `fabric3.23b - 副本/`。

- 主程序：`FabricPackagingBusiness.py`
- 业务模块：`ProcessExecutor.py`、`MotionSequencer.py`、`SingleAction.py`、`SingleActionRefactored.py`、`BufferMaterialManager.py`、`FilmMachine.py`、`film.py`、`Printer.py`、`Printer1.py`、`label_printer.py`、`PLC.py`、`PLCcp.py`、`RCS.py`、`RCSClient.py`、`Visual.py`、`visual1.py`、`Management.py`、`ConfigLoader.py`、`config.py`、`params.yaml`、`config_coords.yaml` 等
- 保留的旧版/对照副本：`FabricPackagingBusiness9.23.py`、`FabricPackagingBusiness - 副本 lainxutb.py`
- GUI 资源：`logo.png`、启动脚本 `机械臂.bat`
- 说明：`CLAUDE.md`

## vision/ —— 视觉识别程序

来源：`visual10.20.zip`。

- 主程序与 GUI：`robot.py`、`gui_main.py`、`frame_get_d435.py`、`Management.py`、`YoloOnnx.py`、`config.py`、`params.yaml`、`1.json`、`D455.json`、`bundling_pvc_utils.py`、`roll_endpoint_utils.py`、`hsvtest.py`、`generate_srs.py`、`compare_protocols.py`、`requirements.txt`
- 当前运行所需 ONNX 模型（`vision/config.py` 中指定）：
  - `best_D435.onnx`（约 12.6MB，纸箱/目标检测）
  - `pvc0508.onnx`（约 45.2MB，PVC/胚布相关识别）
- 通信协议：`众鑫胚布码垛上位机与视觉通信协议json版本V0.1F(陈伟20260428).xlsx`

## 启动说明（原包内 .bat 为原始开发机路径，现场按实际目录调整）

- 机械臂：`cd` 到 `robot/` 后用项目 Python 环境执行 `python FabricPackagingBusiness.py`
- 视觉：`cd` 到 `vision/` 后用项目 Python 环境执行 `python robot.py`（GUI 入口 `gui_main.py`）

依赖见 `vision/requirements.txt`。

## 本次上传范围说明

- 已上传：两份压缩包中的程序源码、运行必需配置与 ONNX 模型、通信协议文档、GUI 资源与启动脚本。
- 未上传：
  - 机械臂包中的各类运行日志目录（`BusinessLogs/`、`PLCLogs/`、`visualLogs/`、`scaraLogs/`、`SingleActionLogs/`、`filmLogs/`、`PrinterLogs/`、`ProcessExecutorLogs/`）、`__pycache__/*.pyc`、`.cursor/`、`.trae/` 等 IDE/AI 工具配置；
  - 视觉包中的 4 个历史/重复模型 `pvc.onnx`、`pvc0414.onnx`、`pvc0507.onnx`、`best-box-all-0126.onnx`（当前 `config.py` 只使用 `best_D435.onnx` 与 `pvc0508.onnx`）、`cleanup_state.json`、`.sln/.pyproj` 与原始 `.bat`（内含开发机绝对路径）。
- 脱敏：`robot/config_coords.yaml` 中的数据库密码已替换为 `${DB_PASSWORD}` 占位符（原包为明文）。
