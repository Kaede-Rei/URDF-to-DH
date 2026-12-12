# URDF to DH Studio

把机械臂的 URDF 转换为标准 DH、Craig MDH 或 URDF 原生关节轴链，在三维视图中核对姿态和末端误差，导出可在 MCU 上编译的 C99 正运动学代码

**[下载 v2.1.0 · Linux x86_64 桌面版](https://github.com/Kaede-Rei/URDF-to-DH/releases/download/v2.1.0/URDF-to-DH-linux-x64.tar.gz)** · [SHA256SUMS](https://github.com/Kaede-Rei/URDF-to-DH/releases/download/v2.1.0/SHA256SUMS) · [发布说明](https://github.com/Kaede-Rei/URDF-to-DH/releases/tag/v2.1.0)

![DM-Arm 六轴机械臂的运动学参数、实体网格与关节姿态](design/application.png)

## 运行桌面版

将压缩包和 `SHA256SUMS` 放在同一个目录，在该目录打开终端，校验通过后解压并启动

```bash
sha256sum -c SHA256SUMS &&
tar -xzf URDF-to-DH-linux-x64.tar.gz &&
./URDF-to-DH/urdf-to-dh
```

桌面版自带 Python 运行时、计算依赖和 DM-Arm 样例，可离线使用，无需安装 ROS 或 Node.js，移动应用时请保留整个 `URDF-to-DH` 目录

## 用 DM-Arm 导出第一个模型包

1. 启动后在「运动链选择」核对默认的 `base_link → link_tcp`，如果需要夹指外端的位姿，请改选 `tool0`，两者相距 86 mm
2. 在「运动学参数」选中一行，观察对应连杆和关节，打开「坐标变换」查看基座与工具补偿
3. 在「精度验证」对照原始 URDF 与转换模型的正运动学矩阵，点击「回放最大位置差」或「回放最大姿态差」查看对应姿态
4. 等待「双精度通过」后按 `Ctrl+S` 导出 ZIP，首次试用可保留默认配置，仅导出几何模型
5. 将 ZIP 拖回窗口复验文件摘要和样本，若当前 URDF 的 SHA-256 与导出时一致，工作台还会对照源模型复算

样例导出的 `model.json` 应显示 `dof` 为 6、`tcp_link` 为 `link_tcp` 或你指定的末端，夹爪不计入这六个关节

### 选择模型约定

| 工作台选项 | 命令行参数 | 适用场景 |
| --- | --- | --- |
| 标准 DH | `standard` | 固件或算法使用标准 DH 变换顺序 |
| Craig MDH | `modified` | 与采用 Craig 改进 DH 约定的模型对接 |
| URDF 原生链 | `native` | 直接保留局部关节轴和固定变换，省去 DH 建系 |

三种方式都在电脑上解析 URDF，MCU 只需编译导出的 C 代码，无需解析 XML 或加载网格

## 导入自己的机械臂

按 `Ctrl+O` 或拖入 `.urdf`、`.xml` 文件，在「运动链选择」指定基座和工具中心点（TCP）

- **运动链**　支持由固定、转动、连续和移动关节组成的串联链，其他分支可随整机预览，`mimic` 从动关节参与联动，导出链不能包含从动关节或多自由度关节
- **网格定位**　工作台读取 `visual` 中的 GLB、STL 或基本几何体，若实体缺失，在「模型资源」点击「定位目录」，例如将 `package://demo/meshes/` 映射到本机的 `meshes` 目录
- **模型对照**　可切换实体、叠加与骨架视图，按需显示碰撞网格或 DH 坐标系，面板可停靠在右侧或底部，双击分隔条恢复默认尺寸

### 三维视图与姿态试调

| 操作 | 方法 |
| --- | --- |
| 旋转与平移 | 左键拖动旋转，右键、中键或 `Shift` 加左键拖动平移 |
| 缩放与复位 | 滚轮围绕光标缩放，双击复位，切换视角时可随时拖动接管相机 |
| 调整关节 | 点击关节编号或连杆，用滑块或数值框调整，拖动关节编号会旋转视图 |
| 拖动末端 | 拖动 TCP 圆点在视平面内试调位置，按 `Esc` 取消 |
| 对比姿态 | 点击「固定参考」保留绿色叠影，查看 Δ 显示的 TCP 直线距离 |
| 保存姿态 | 「应用姿态」更新本次预览的还原点，「姿态库」按源文件摘要、基座和末端在本机保存姿态 |

拖动 TCP 时，求解器会在关节行程内寻找附近的可达姿态，末端朝向可变，目标不可达时以实际 TCP 读数为准

按 `Ctrl+K` 搜索功能、关节或子连杆，`Alt+←` 和 `Alt+→` 切换历史页面，`Alt+↑` 返回上级

在「应用设置」或系统中启用「减少动态效果」可关闭面板弹簧、相机惯性和视角过渡

[固定参考与试调](design/reference.png) · [深色执行器配置](design/device.png) · [窄窗口布局](design/narrow.png)

## 接入 MCU

解压模型 ZIP，将 `arm_model.c` 和 `arm_model.h` 加入固件工程，使用 C99、32 位 `float` 和严格浮点语义编译，按工具链要求链接数学库，关闭 `-ffast-math`

```c
#include "arm_model.h"

int tcp_pose(const float q[ARM_DOF], float out[3][4])
{
    return arm_fk(q, ARM_DOF, out);
}
```

- **输入**　按 `model.json` 的 `joint_names` 顺序填入关节量 `q`，转动关节用 rad，移动关节用 m，即使界面显示角度和毫米也需使用这组单位
- **输出**　仅在返回 `ARM_OK` 后读取行优先的 3×4 矩阵，前三列为旋转，最后一列为平移，单位为 m，结果已包含基座与工具补偿
- **板端复算**　依次将 `validation.json` 中 `samples` 的 `q` 传给 `arm_fk`，将输出与对应的 `expected` 比较，再根据控制周期、Flash、SRAM 和栈空间评估板端开销

### 精度与执行器映射

工作台分别报告双精度几何误差与主机单精度仿真误差，在「执行器配置」中可设置最大位置差和最大姿态差，两项留空时仅报告误差，设置后超出预算会阻止导出

默认 `ARM_HAS_TRANSMISSION` 为 0，需要双向换算时请在「执行器配置」完成以下操作

1. 按实物标定电机 ID、槽位、方向、传动比、零点和双端限位，连续关节还需定义累计多圈范围
2. 核对后勾选确认并点击「检查导出配置」，修改映射或重新载入源文件后需再次确认

包含映射的模型包提供 `arm_joint_to_actuator` 与 `arm_actuator_to_joint`，执行器数组按 `actuator_slot` 排列，对应的设备 ID 见 `arm_actuator_ids`

工作台只做离线计算，不连接驱动器，实际控制前仍需在目标板上核验精度和耗时

## 从源码运行

已在 Ubuntu 22.04 x86_64、Python 3.10 和 Node.js 22.22 环境构建，在仓库根目录执行以下命令，首次安装依赖和获取 Electron 运行时需要网络或本地缓存

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
npm --prefix desktop ci
npm --prefix desktop run dev
```

在 Linux x86_64 上执行 `npm --prefix desktop run build`，可在 `dist/` 中生成可运行目录、压缩包和 `SHA256SUMS`，使用其他 Python 环境时可将 `URDF_PYTHON` 设为对应解释器路径

### 命令行导出

只需安装上面的 Python 依赖即可批量转换，以下命令导出 DM-Arm 的标准 DH 几何模型包

```bash
.venv/bin/python scripts/urdf_model_tool.py \
  --urdf urdf/dm_arm.urdf --base base_link --tip link_tcp \
  --convention standard --export-mcu output/dm_arm.zip
```

通过 `--convention` 切换模型约定，目标文件已存在时默认拒绝覆盖，确定要替换时加 `--overwrite`，省略批量导出参数可进入交互菜单，`--report` 可载入 v3 TXT 报告

[DM-Arm 样例 URDF](urdf/dm_arm.urdf) · [网格来源与许可](urdf/meshes/SOURCE.md)
