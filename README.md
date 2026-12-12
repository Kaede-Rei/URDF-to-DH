# URDF to DH

在本地打开 URDF，选择基座与工具中心点，查看标准 DH、Craig MDH 或原生关节轴链，导出含 C99 正运动学实现的 MCU 模型包

![Linux 工作台运行截图](design/application.png)

## 使用桌面版

Linux x86_64 用户解压 `URDF-to-DH-linux-x64.tar.gz` 后运行目录内的 `urdf-to-dh`，保留同目录资源和动态库，桌面版自带 Python 运行时、计算依赖与 DM-Arm 样例，无需安装 ROS

1. 拖入 `.urdf` 或 `.xml`，也可用 `Ctrl+O` 选择文件，首次启动会打开自带的 DM-Arm 样例
2. 选择基座和工具中心点，多末端模型可在左栏切换，样例中 `link_tcp` 和 `tool0` 相距 86 mm
3. 选中关节，在底部滑动或输入姿态，切换右侧的参数约定，展开基座和工具补偿查看完整矩阵
4. 在精度页对照 URDF 与目标模型，回放最大误差对应的姿态，在 MCU 页可填写单精度误差预算及已标定的映射
5. 用 `Ctrl+S` 导出 ZIP，拖回工作台复算，当前 URDF 哈希一致时还会对照源模型

实体视图优先加载 visual 指定的 GLB、STL 或基本几何，碰撞层默认关闭，资源缺失时在左下角的显示图层中选择与 URI 前缀对应的本地目录，例如将 `package://demo/meshes/` 指向实际的 `meshes` 目录

支持固定、转动、连续和移动关节组成的串联链，其他分支可随整机预览，从动关节按 mimic 联动，选链包含从动或多自由度关节时会指出不能导出的原因

## 模型包与固件

| 文件 | 用途 |
| --- | --- |
| `arm_model.h` 与 `arm_model.c` | 固定长度的 C99 单精度实现，包含首尾补偿和关节检查 |
| `model.json` | 源哈希、轴序、类型、单位、约定、模型参数、可选映射和各文件摘要 |
| `validation.json` | 双精度对比、主机单精度仿真、量化误差和复算样本 |

把两个 C 文件加入工程，按 `model.json` 的 `joint_names` 顺序填写 `q`，转动量使用 rad，移动量使用 m，传入 `arm_fk` 后检查返回码，成功时 `out` 是行优先的 3×4 矩阵，前三列存旋转，最后一列存平移

```c
#include "arm_model.h"

int tcp_pose(const float q[ARM_DOF], float out[3][4])
{
    return arm_fk(q, ARM_DOF, out);
}
```

使用 32 位 float 和严格浮点语义，编译链接时按工具链配置加入数学库，先用 `validation.json` 中的 `q` 和 `expected` 在目标平台复算，按实际精度预算、Flash、SRAM、栈和控制周期验收

已有 DH 接口可选对应约定，原生链保留 URDF 的局部轴和固定变换，三种模型均无需 MCU 解析 XML 或加载 meshes，导出时已计入基座和工具补偿，调用方无需再次叠加

未确认标定时 `ARM_HAS_TRANSMISSION` 为 0，确认后可调用 `arm_joint_to_actuator` 与 `arm_actuator_to_joint`，执行器数组按 `actuator_slot` 排序，对应的设备 ID 见 `arm_actuator_ids`，连续轴映射需定义累计多圈工作范围

应用只做离线计算，不连接驱动器，几何验证、标定确认与实际板端验证分别判定

## 从源码运行

已在 Ubuntu 22.04 x86_64、Python 3.10 和 Node.js 22.22 环境构建，首次安装依赖和获取 Electron 运行时需要网络或本地缓存

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
npm --prefix desktop ci
npm --prefix desktop run dev
```

`npm --prefix desktop run build` 在仓库根目录的 `dist` 下生成可运行目录和压缩包，使用其他 Python 环境时可设置 `URDF_PYTHON` 指向对应解释器

## 命令行导出

```bash
.venv/bin/python scripts/urdf_model_tool.py \
  --urdf urdf/dm_arm.urdf --base base_link --tip link_tcp \
  --convention standard --export-mcu output/dm_arm.zip
```

`--convention` 支持 `standard`、`modified` 和 `native`，默认拒绝覆盖，明确需要覆盖时加 `--overwrite`，省略批量导出参数可进入交互菜单，`--report` 支持重新载入 v3 TXT 报告

[实施记录与技术依据](步骤.md) · [DM-Arm 网格来源与许可](urdf/meshes/SOURCE.md)
