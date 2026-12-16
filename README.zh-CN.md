# NativeIOA2Audio

面向 UniXNU ARM64 平台的纯内核态 `IOAudio2Device` 音频驱动，目标为 iOS 27.0.1（`24A446`）原装预链接 `com.apple.iokit.IOAudio2Family`。

驱动通过延迟 `OSMetaClass` 注册在内核中直接继承 `IOAudio2Device`，使系统原装 `audiomxd`（`HALS_IOA2Manager`）直接发现并驱动内置端点（`Speaker`、`Receiver`、`HPMic` 以及可选的 `Actuator`），**无需任何用户态 HAL 插件（`.pdev` / `.driver`）**，**零修改 Apple 原装 OS 文件**。

> English documentation: [README.md](README.md).

## 设计与边界

- **与板级和触觉完全解耦**：`NativeIOA2Audio` 不包含任何板级头文件、不解析 `boot-arg`、不包含 DSP/Codec/功放驱动、不包含语音/基带图逻辑，也不引用任何触觉驱动符号。
- **可配置端点与时序（`NativeIOA2Config`）**：
  - 支持按位掩码 `endpoint_mask`（`NATIVE_IOA2_EP_SPEAKER` / `NATIVE_IOA2_EP_RECEIVER` / `NATIVE_IOA2_EP_MIC`，默认全开）裁剪端点（例如平板可省略听筒），支持每端点 `1..8` 声道。
  - 固定 48 kHz、16-bit 有符号打包 LPCM，使用 4096 帧（2 的幂，立体声 16 KiB）`IOBufferMemoryDescriptor`（`kIOMemoryKernelUserShared`）共享环形缓冲。
  - 支持自定义输入/输出/执行器延迟与安全偏移、`manufacturer` 字符串（默认 `"Apple"`），以及可选的 8 元素 `service_counters` 遥测数组。
- **可选 3 周期 ZTS 启动平滑（Slew）**：
  - CoreAudio `24A446` `HALS_IOClock` 启动时默认假定 24.0 MHz 主机时钟（48 kHz 下 500 ticks/frame）。
  - **默认关闭**（24.0 MHz 平台保持精确 1:1 周期）。
  - 非 24 MHz 平台可传入单调非递减的 3 周期累计额外硬件帧曲线；`native_ioa2_config_set_slew_19_2mhz()` 提供适用于 19.2 MHz ARM 通用计时器（如高通 SM8550）的 `{716, 1126, 1280}`（`470 -> 440 -> 415 -> 400` ticks/frame）。
- **DMA 锁相时钟与兜底定时器**：
  - 硬件 PCM 后端调用 `native_ioa2_on_output_dma()` / `native_ioa2_on_input_dma()` 进行精确线性插值，并保证 `mHostTime` 严格单调递增。
  - 在 DMA 未锁相或空闲超过 250 ms 时，由 `thread_call` 兜底定时器推进零时间戳。
- **可选触觉执行器输出钩子（`NativeIOA2ActuatorOps`）**：
  - 仅当 `enable_actuator` 为真且 `actuator_ops->start` 非空并返回 `0` 时，额外发布单声道 `Actuator`（`'pact'`）端点，按可配置窗口提取 7-bit 峰值包络（`0..127`）并通过 `enqueue_sample` / `reset_cancel` / `cancel` 回调交付给板级触觉驱动。
  - 未提供钩子或 `start` 失败时，音频端点仍正常发布且零触觉依赖。
- **PCM 后端契约（不包含在本仓库）**：
  - 本仓库仅负责 `IOAudio2Device` 端点、共享环形缓冲、音量曲线（`-36 dB .. 0 dB`，101 点 Q15 线性 dB 表）与 `IOAudio2EngineStatus` 时间戳。
  - 具体的 DSP/Codec/功放驱动由各 SoC/设备仓库实现并通过 `NativeIOA2SharedState` 读写环形缓冲（高通 AudioReach/GPR 平台可参考 UniXNU [DSP、音频与电源文档](https://unixnu.com/zh/porting/power#audio) 及 `UniXNU-sheng` 的 `ShengGpr` / `ShengAudioReach`）。
  - 如需复用调用方自有状态结构体，可调用 `native_ioa2_audio_publish_into()`。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `include/NativeIOA2Audio.h` | 公开 C11/C++20 驱动 API、配置、执行器钩子与共享状态结构体 |
| `include/NativeIOA2Core.h` | 纯 C（零 XNU 头文件）核心数学与状态机声明 |
| `include/OriginalIOAudio2ABI.h` | iOS 27.0.1（`24A446`）`IOAudio2Device` 类布局与 29 个虚表槽位 |
| `src/NativeIOA2Core.c` | 纯整数、GPR-only、独立编译的音量/时基/平滑/时钟/包络实现 |
| `src/NativeIOA2Audio.cpp` | `NativeIOA2Device : public IOAudio2Device` IOKit 驱动与延迟 `OSMetaClass` 注册 |
| `abi/ios27-24A446/IOAudio2Bindings.S` | 面向 `24A446` 原装 `com.apple.iokit.IOAudio2Family` 的 `vm_kernel_slide` + BTI 跳转桩 |
| `scripts/patch_ioa2_asm.py` | 剥离 `__DATA,__mod_init_func`、导出初始化符号、修补 6 个未命名槽位 PAC 鉴别器，并可选对照本地 `kernelcache` 校验全部 197/197 槽位 |
| `scripts/run_host_tests.sh` | 编译并运行 C11/C++20 主机单元测试及汇编修补脚本测试 |
| `tests/` | 主机单元测试（`test_native_ioa2.cpp`、`test_native_ioa2_c11.c`、`test_patch_ioa2_asm.py`） |

## 构建与集成

### 1. 主机测试

```sh
./scripts/run_host_tests.sh
```

如需使用 Clang，可传 `CC=clang CXX=clang++`（未安装 `libclang_rt.asan` 时加 `SAN_FLAGS=""`）。

### 2. 内核交叉编译（`arm64e-apple-ios27.0`）

1. 使用 `-std=c11 -Oz -mkernel -fapple-kext -ffreestanding -mgeneral-regs-only -I include` 将 `src/NativeIOA2Core.c` 编译为 `NativeIOA2Core.o`（`__TEXT_EXEC` 余量紧张时建议使用 `-Oz`；`patch_ioa2_asm.py` 会完整保留 Clang `-Oz` 生成的 `.zerofill __MergedGlobals`）。
2. 将 `abi/ios27-24A446/IOAudio2Bindings.S` 汇编为 `IOAudio2Bindings.o`。
3. 使用 XNU IOKit C++2b 编译参数（`-fapple-kext -mkernel -mgeneral-regs-only -I include`）加 `-S` 将 `src/NativeIOA2Audio.cpp` 编译为 `NativeIOA2Audio.raw.s`。
4. 执行汇编后处理（建议传入本地解压的 `24A446` `kernelcache.decompressed` 以校验全部 197/197 PAC 虚表鉴别器）：
   ```sh
   python3 scripts/patch_ioa2_asm.py \
     --in NativeIOA2Audio.raw.s \
     --out NativeIOA2Audio.s \
     --kernelcache /path/to/kernelcache.decompressed
   ```
5. 将 `NativeIOA2Audio.s` 汇编为 `NativeIOA2Audio.late.o`。
6. 将 `NativeIOA2Core.o`、`NativeIOA2Audio.late.o`、`IOAudio2Bindings.o` 以及板级薄适配层链入内核，并确保 `com.apple.iokit.IOAudio2Family` 已预链接进 fileset。

## 验证状态

- **主机**：`scripts/run_host_tests.sh` 在 GCC 15.2（`-fsanitize=address,undefined`）与 Clang 21.1（`SAN_FLAGS=""`）下以 `-Wall -Wextra -Werror` 全部通过，直接覆盖 `NativeIOA2Core.c` 生产代码、纯 C11 头文件编译及 `patch_ioa2_asm.py`（含 `-Oz` `.zerofill` 保留回归测试）。
- **交叉编译与严格预链接（`arm64e-apple-ios27.0`，`clang-24`，`-Oz`）**：
  - `NativeIOA2Core.o`（`-Oz` 下仅引用 `_memcpy`，`-O2` 下 0 未定义符号）、`NativeIOA2Audio.late.o`（197/197 PAC 虚表鉴别器对照 `24A446` `kernelcache.decompressed` 精确一致，0 个 `__mod_init_func`）与 `IOAudio2Bindings.o` 在零板级头文件下干净编译，0 条 FP/SIMD 指令，0 个板级/触觉/`boot-arg`/128 位除法/用户态写符号。
  - 链入 `xigua` iOS 27.0.1（`24A446`）内核（`__TEXT_EXEC=0xaf0000`，总 `__TEXT` 较原单文件 `-O2` 减少 `4,254 B`），通过严格 fileset prelink（`167` 个重定位虚表校验通过，0 个未解析闭包引用，0 个桩函数）。
- **真机**（一加 Ace 2 Pro `xigua`，SM8550，iOS 27.0.1 `24A446`，临时 RAM 启动，`2026-12-16`）：
  - **Stage 2（120 s）**：正常启动并安全返回 Android（`phone_writes=false`，0 panic，0 Sahara reset）；发布 `Speaker`、`Receiver`、`HPMic` 与 `Actuator`（`ring=4096 slew=1`），可选板级触觉钩子初始化 `fault=0`。
  - **Stage 5（180 s，无人值守）**：正常启动并安全返回 Android（`phone_writes=false`，0 panic，0 Sahara reset）；`audiomxd` 完成端点发现与缓冲映射（`maps=10`，`service ready status=0 stage=80 published=1`），实际运行 `Speaker`（`startIO`/`stopIO`，`mixed=486720` 帧，`speaker_peak=293`，`ctrl=1`，`gap=2894`，ADSP PCM `1019/1019` 写入全部返回且 `fault=0`）与 `Actuator`（`startIO`/`stopIO`，空载 `env=0`），并干净退出（`service end status=0 stage=70`）。
  - **拆分后尚未交互式复测**：`Receiver` 听筒主动播放、`HPMic` 麦克风采集与非零 `Actuator` 触觉包络波形（本次无人值守运行中为 `rcvr:0`、`mic:0`、`env:0`；拆分前的单文件基线已实机验证）。

## 专有输入与署名

本仓库不包含任何 Apple IPSW、`kernelcache`、二进制镜像、私钥或厂商固件。开发者需自行准备对应版本的 XNU 头文件与 `kernelcache` 完成交叉编译与 PAC 校验。

延迟 `IOAudio2Device` 继承模式（`OriginalIOAudio2ABI.h` + 剥离 `__mod_init_func` + 显式 `OSMetaClass::preModLoad`/`postModLoad`）参考自 `UniXNU/SoftwareAES`。本仓库采用 `BSD-2-Clause-Patent` 许可证，详见 [LICENSE](LICENSE)。
