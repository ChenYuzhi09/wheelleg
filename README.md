# 2025RoboMaster辽宁科技大学COD战队电控通用控制系统(达妙MC02 STM32H723VGT6)

## **1** **简介**

开发工具：Keil V5.38 STM32CubeMX V6.12.0 VsCode

软件环境：Windows11

硬件环境：达妙MC-02开发板 (STM32H723VGT6) [购买链接](https://item.taobao.com/item.htm?spm=a21n57.sem.item.1.11333903KJqSFo&priceTId=213e002217390905362315413e1b2b&utparam=%7B%22aplus_abtest%22%3A%223b7279edadc7c1c9bb817ff888417af7%22%7D&id=814954787248&ns=1&abbucket=15&xxc=taobaoSearch&skuId=5681498675796&pisk=gfjKxwtqq5VnVvNYTMzMEkdeuTwMyPXEX6WjqQAnP1COn1wer7WWF3C1ZJRhFW5R2C6P-exBZUd5i_plxgjR70BVUM2eqJ-FL3-7iSqDw9We4UduSmsp1c9FCLgWPPx_ORFNUSq0mOUBL3X_iMj_RWpen0tWRUTs1CJmdQ1WRli6_LJSOLiQBRpy1LgBOLg6CKJ2N01SVh96KKnSO0iB5d9e1QtWV_6_BLDE08AszQiRkSLJjhDFM0i5XpL_StA6bhekBeefpCi7GGpKgI6B60iWtTcVyOB39mWMYO1vn6qsvsBVb1p1GuF94175NLC_0bxFo6S2WOzjfOxp_E9ff8iXZMQGhCKxFk69vBLfxeMoqs6OFZYOj-Z2vHOCrHWoHWXOv6XFXTDS5HKhWEIpcolBZNXA2LIzalCA3G59CsZ8OgJdmiBdqjAvE2wTB4uyRdrDKGTIwgRKGdd0pz0rzF4XBI2TB4uyRdJ9iRjxz48gl)

编译工具：Arm Compiler V6.19，C/C++编译

剩下内容请阅读[README.pdf](./README.pdf)

## 在 CMake 工程中更换 X-CUBE-AI 模型

### 同一固件内切换策略

轮腿任务每 20 ms 采集一份 `PolicyFrame`，调用 `WheellegPolicy_Step(&pipeline, &frame)`。通用管线选择当前策略，依次编码观测、执行 CubeAI、解码动作。整帧成功后，活动策略、上一动作和发布给控制任务的动作在同一个临界区内更新。

其他应用只需包含 `policy_io.h`。用 `PolicyField[]` 按训练顺序指定信号段、历史动作、偏置、方向、限幅及缩放；可选的 `PolicyActionChannel[]` 定义模型输出到动作的通道映射、缩放及偏置。用普通 C 数组和 `PolicyCodec` 结构体描述工作区，编码和解码分别调用 `PolicyObserver_Build()` 和 `PolicyActions_Decode()`。每帧将信号数组包装成 `PolicyObservation` 传给 `Pipeline_Step`。接口支持一个 float32 输入张量和一个 float32 输出张量，每次成功推理产生一个动作向量。可运行的独立示例见 `tests/policy_io_test.c`。

`PolicyDefinition` 绑定模型和 `PolicyCodec`。模型提供 CubeAI 接口与张量尺寸；codec 指定输入输出缓冲区、观测编码、动作解码和可选的首帧历史重置函数。切换按策略对象地址识别。即使两套策略共用模型，切换首帧也按新策略重置历史，默认清零。策略对象、模型和缓冲区须覆盖运行期间的生命周期。

例如，已有第二个模型 `walk_b`，且其输入顺序、缩放和动作含义与默认策略相同，可在顶层 `add_subdirectory(X-CUBE-AI)` 后注册：

```cmake
cube_ai_add_model(walk_b "${CMAKE_CURRENT_SOURCE_DIR}/models/walk_b")
```

在选择策略的应用代码里定义并请求它：

```c
#include "Policy_Task.h"

extern const CubeAi_Model walk_b_model;
static const PolicyDefinition WalkB = {&walk_b_model, &Policy_WheellegCodec};

bool select_walk_b(void)
{
    return Policy_RequestSwitch(&WalkB);
}
```

默认模型由 CMake 的 `CUBE_AI_MODEL` 选择。上层任务提交传感器快照；`Application/Policy/wheelleg_policy_io.c` 按训练顺序生成 35 维 float 观测，校验并输出当帧的 6 维 float 动作。动作序列由每 20 ms 的有效帧组成。输入顺序、缩放或动作含义改变时须提供对应的 codec。切换请求返回 true 表示已受理，在下一帧边界处理。尺寸不匹配的请求返回 false，已运行策略继续工作。

独立使用时包含 `policy_pipeline.h`，初始化 `PolicyPipeline.active`、动作历史与暂存缓冲区及其字节数。依次调用 `Pipeline_Init`、`Pipeline_SetRunning` 和 `Pipeline_Step`；通过 `Pipeline_Request` 选择其他策略。每个实例由一个推理调用方串行执行；多任务访问提供成对的临界区回调。共享模型句柄或 codec 工作区的调用方也须串行运行。发布回调在临界区内执行，收到 NULL 时立即撤销应用已发布的动作。

`Policy_EmergencyStop()` 拒绝后续观测，撤销动作、历史和待切换策略。正在执行的同步推理可以返回，结果会被丢弃。已进入 CAN 硬件 FIFO 的帧仍可能发出。急停期间通信任务执行原有的零电流和电机禁用流程。遥控在线、回到 OFF 且底盘撤销使能后，显式调用 `Policy_ResetEmergency()` 可回到 INIT；通信任务也将遥控从运行挡拨回 OFF 作为复位操作。初始化后在 STOP 等待再次使能。上述控制接口只供任务上下文调用。

### 选择默认模型

轮腿观测布局和缩放在 `Application/Policy/wheelleg_policy_io.c`，模式字段由 `Policy_Task.c` 生成。观测和力矩控制共用的关节方向与髋关节零位定义在 `Application/Policy/wheelleg_chassis.c`。控制任务用最新的位置和速度调用 `Wheelleg_MotorTorque()`。

构建需要 CMake、Ninja 和 `arm-none-eabi-gcc`。如果 PowerShell 找不到这些命令，而本机已安装 STM32Cube 工具包，可以在工程根目录把工具目录加到当前终端的 `PATH`。下面的版本号按本机 `stm32cube/bundles` 里的目录名填写。

```powershell
$bundles = Join-Path $env:LOCALAPPDATA 'stm32cube/bundles'
$cmakeBin = Join-Path $bundles 'cmake/4.4.0+st.1/bin'
$ninjaBin = Join-Path $bundles 'ninja/1.13.2+st.1/bin'
$gccBin = Join-Path $bundles 'gnu-tools-for-stm32/14.3.1+st.2/bin'
$env:Path = "$cmakeBin;$ninjaBin;$gccBin;$env:Path"
```

默认模型为 `rl_policy`。导出面向 STM32 的 **Legacy C API**（命令行选项 `--target stm32 --c-api legacy`），把生成的模型 `.c`、`.h` 文件一起放到 `X-CUBE-AI/App/`。`CUBE_AI_MODEL` 填生成的文件名前缀，也就是 `ai_<name>_run()` 中的 `<name>`。同名模型直接替换文件。换名或关闭模型时，在工程根目录运行对应命令后重新烧录。

```powershell
# 使用生成文件 my_policy.c、my_policy_data.c 等
cmake --preset Debug -DCUBE_AI_MODEL=my_policy
cmake --build --preset Debug

# 禁用模型，构建时可移除生成文件和 AI runtime
cmake --preset Debug -DCUBE_AI_MODEL:STRING=
cmake --build --preset Debug
```

- 生成文件也可以放到独立目录，用 `-DCUBE_AI_MODEL_DIR=<目录>` 选择。恢复当前模型可设置 `-DCUBE_AI_MODEL=rl_policy -DCUBE_AI_MODEL_DIR=X-CUBE-AI/App`。
- 如果换用其他版本的生成器，用 `CUBE_AI_RUNTIME_DIR` 和 `CUBE_AI_RUNTIME_LIBRARY` 指定随该版本提供的 runtime 目录（包含 `Inc` 和 `Lib`）和 Cortex-M7 GCC 库文件名。建议在单独的目录导出模型，避免 CubeMX 重新生成主工程的 CMake 文件并添加模型专用条目。

应用统一包含 `cube_ai.h`。在任务启动时调用 `CubeAi_Init()`，每次推理传入一组 `CubeAi_Input` 和 `CubeAi_Output`。以当前模型为例，`observation` 是按训练时顺序整理的 35 个 `float`，`action` 接收 6 个 `float`。

```c
#include "cube_ai.h"

CubeAi_Status RunPolicy(const float observation[35], float action[6])
{
    const CubeAi_Input input[] = { { observation, 35 * sizeof(float) } };
    const CubeAi_Output output[] = { { action, 6 * sizeof(float) } };
    return CubeAi_Run(input, 1, output, 1);
}
```

模型的输入和输出按生成报告中的张量顺序传入。`CubeAi_GetModelInfo()` 可查询张量个数、各张量的字节数和外部缓冲区的对齐要求。调用方负责按模型格式准备输入并解析输出，包括量化、观测顺序和动作映射。只有 `CubeAi_Run()` 返回 `CUBE_AI_OK` 时才使用输出。每次推理处理一批数据，同一实例由一个任务调用或由调用方串行化访问。退出时可调用 `CubeAi_Deinit()`。如果应用还需支持禁用模型的固件，用 `#if defined(CUBE_AI_ENABLED)` 包住相关调用。

