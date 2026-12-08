# 2025RoboMaster辽宁科技大学COD战队电控通用控制系统(达妙MC02 STM32H723VGT6)

## **1** **简介**

开发工具：Keil V5.38 STM32CubeMX V6.12.0 VsCode

软件环境：Windows11

硬件环境：达妙MC-02开发板 (STM32H723VGT6) [购买链接](https://item.taobao.com/item.htm?spm=a21n57.sem.item.1.11333903KJqSFo&priceTId=213e002217390905362315413e1b2b&utparam=%7B%22aplus_abtest%22%3A%223b7279edadc7c1c9bb817ff888417af7%22%7D&id=814954787248&ns=1&abbucket=15&xxc=taobaoSearch&skuId=5681498675796&pisk=gfjKxwtqq5VnVvNYTMzMEkdeuTwMyPXEX6WjqQAnP1COn1wer7WWF3C1ZJRhFW5R2C6P-exBZUd5i_plxgjR70BVUM2eqJ-FL3-7iSqDw9We4UduSmsp1c9FCLgWPPx_ORFNUSq0mOUBL3X_iMj_RWpen0tWRUTs1CJmdQ1WRli6_LJSOLiQBRpy1LgBOLg6CKJ2N01SVh96KKnSO0iB5d9e1QtWV_6_BLDE08AszQiRkSLJjhDFM0i5XpL_StA6bhekBeefpCi7GGpKgI6B60iWtTcVyOB39mWMYO1vn6qsvsBVb1p1GuF94175NLC_0bxFo6S2WOzjfOxp_E9ff8iXZMQGhCKxFk69vBLfxeMoqs6OFZYOj-Z2vHOCrHWoHWXOv6XFXTDS5HKhWEIpcolBZNXA2LIzalCA3G59CsZ8OgJdmiBdqjAvE2wTB4uyRdrDKGTIwgRKGdd0pz0rzF4XBI2TB4uyRdJ9iRjxz48gl)

编译工具：Arm Compiler V6.19，C/C++编译

剩下内容请阅读[README.pdf](./README.pdf)

## 在 CMake 工程中更换 X-CUBE-AI 模型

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

