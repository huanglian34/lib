# Control Algorithms Library - API Documentation Guide

**项目名称：** 控制算法仓库 (Control Algorithms Library)  
**文档生成日期：** 2026-02-24  
**文档工具：** Doxygen  
**版本：** 1.0

---

## 概述 (Overview)

本指南说明如何生成和使用控制算法仓库的API文档。API文档使用Doxygen从源代码注释自动生成，包含所有公共接口的详细说明。

---

## 1. 安装Doxygen (Installing Doxygen)

### 1.1 Windows

**方法1：使用Chocolatey**
```powershell
choco install doxygen.install
```

**方法2：使用winget**
```powershell
winget install DimitriVanHeesch.Doxygen
```

**方法3：手动安装**
1. 访问 https://www.doxygen.nl/download.html
2. 下载Windows安装程序
3. 运行安装程序
4. 将Doxygen添加到系统PATH

### 1.2 Linux (Ubuntu/Debian)

```bash
sudo apt-get update
sudo apt-get install doxygen
```

### 1.3 Linux (Fedora/RHEL)

```bash
sudo dnf install doxygen
```

### 1.4 macOS

```bash
brew install doxygen
```

### 1.5 验证安装

```bash
doxygen --version
```

应该显示Doxygen版本号（如1.9.x或更高）。

---

## 2. 生成API文档 (Generating API Documentation)

### 2.1 使用脚本生成（推荐）

**Windows (PowerShell):**
```powershell
.\generate_docs.ps1
```

**Linux/macOS:**
```bash
chmod +x generate_docs.sh
./generate_docs.sh
```

脚本会自动：
- 检查Doxygen是否安装
- 清理旧文档
- 生成新文档
- 报告警告和错误
- 询问是否打开文档

### 2.2 手动生成

从项目根目录运行：

```bash
doxygen Doxyfile
```

生成的文档位于 `docs/html/` 目录。

### 2.3 查看文档

**Windows:**
```powershell
start docs/html/index.html
```

**Linux:**
```bash
xdg-open docs/html/index.html
```

**macOS:**
```bash
open docs/html/index.html
```

---

## 3. API文档结构 (API Documentation Structure)

生成的API文档包含以下内容：

### 3.1 主页 (Main Page)

- 项目概述
- 快速开始指南
- 模块列表
- 文件列表

### 3.2 模块 (Modules)

算法按功能分组为模块：

#### 核心模块
- **Core Types** - 数据类型定义 (`cal_types.h`)
- **Error Handling** - 错误码和错误处理 (`cal_error.h`)
- **Configuration** - 配置选项 (`cal_config.h`)

#### FOC控制模块
- **Clarke Transform** - Clarke变换 (`cal_clarke.h`)
- **Park Transform** - Park变换 (`cal_park.h`)
- **SVPWM** - 空间矢量PWM (`cal_svpwm.h`)

#### PID控制器模块
- **Position PID** - 位置式PID (`cal_pid.h`)
- **Incremental PID** - 增量式PID
- **Anti-Windup PID** - 抗积分饱和PID
- **Integral Separation PID** - 积分分离PID

#### 电机控制模块
- **Current Loop** - 电流环控制 (`cal_current_loop.h`)
- **Speed Loop** - 速度环控制 (`cal_speed_loop.h`)
- **Position Loop** - 位置环控制 (`cal_position_loop.h`)

#### 电源控制模块
- **Buck Converter** - Buck变换器 (`cal_buck.h`)
- **Boost Converter** - Boost变换器 (`cal_boost.h`)
- **Buck-Boost Converter** - Buck-Boost变换器 (`cal_buck_boost.h`)
- **LLC Resonant** - LLC谐振变换器 (`cal_llc_resonant.h`)
- **Soft Start** - 软启动 (`cal_soft_start.h`)
- **Protection** - 保护功能 (`cal_overcurrent_protection.h`)

#### 滤波器模块
- **First Order LPF** - 一阶低通滤波器 (`cal_first_order_lpf.h`)
- **Second Order LPF** - 二阶低通滤波器 (`cal_second_order_lpf.h`)
- **Moving Average** - 移动平均滤波器 (`cal_moving_average.h`)
- **Kalman Filter** - 卡尔曼滤波器 (`cal_kalman.h`)
- **Butterworth Filter** - 巴特沃斯滤波器 (`cal_butterworth.h`)
- **Median Filter** - 中值滤波器 (`cal_median_filter.h`)
- **IIR/FIR Filters** - IIR/FIR滤波器 (`cal_iir.h`, `cal_fir.h`)

#### 观测器模块
- **Sliding Mode Observer** - 滑模观测器 (`cal_sliding_mode_observer.h`)
- **Extended Kalman Filter** - 扩展卡尔曼滤波器 (`cal_extended_kalman_filter.h`)
- **Luenberger Observer** - 龙伯格观测器 (`cal_luenberger_observer.h`)

#### 无感控制模块
- **I/F Startup** - I/F启动 (`cal_if_startup.h`)
- **High Frequency Injection** - 高频注入 (`cal_hfi.h`)
- **Hybrid Sensorless** - 混合无感控制 (`cal_hybrid_sensorless.h`)

#### 弱磁控制模块
- **Voltage Limit Weakening** - 电压限幅弱磁 (`cal_voltage_limit_weakening.h`)
- **MTPA** - 最大转矩电流比 (`cal_mtpa.h`)

#### 参数辨识模块
- **Resistance Identification** - 电阻辨识 (`cal_resistance_id.h`)
- **Inductance Identification** - 电感辨识 (`cal_inductance_id.h`)
- **RLS** - 递推最小二乘法 (`cal_rls.h`)

#### 数学函数模块
- **Math Functions** - 基本数学函数 (`cal_math.h`)
- **CORDIC** - CORDIC算法 (`cal_cordic.h`)
- **Lookup Table** - 查表法 (`cal_lookup_table.h`)

#### 矩阵运算模块
- **Matrix Operations** - 矩阵运算 (`cal_matrix.h`)

#### 信号处理模块
- **FFT** - 快速傅里叶变换 (`cal_fft.h`)
- **Window Functions** - 窗函数 (`cal_window_functions.h`)

#### 插值拟合模块
- **Linear Interpolation** - 线性插值 (`cal_linear_interp.h`)
- **Cubic Spline** - 三次样条插值 (`cal_cubic_spline.h`)
- **Least Squares** - 最小二乘拟合 (`cal_least_squares.h`)

#### 优化算法模块
- **Gradient Descent** - 梯度下降 (`cal_gradient_descent.h`)
- **Newton Method** - 牛顿法 (`cal_newton_method.h`)
- **Particle Swarm** - 粒子群优化 (`cal_particle_swarm.h`)

#### PWM调制模块
- **SPWM** - 正弦PWM (`cal_spwm.h`)
- **DPWM** - 不连续PWM (`cal_dpwm.h`)
- **Deadtime Compensation** - 死区补偿 (`cal_deadtime_compensation.h`)

#### 先进控制模块
- **Fuzzy PID** - 模糊PID (`cal_fuzzy_pid.h`)
- **Sliding Mode Control** - 滑模控制 (`cal_sliding_mode.h`)
- **Model Predictive Control** - 模型预测控制 (`cal_mpc.h`)
- **Neural PID** - 神经网络PID (`cal_neural_pid.h`)
- **Genetic Algorithm** - 遗传算法 (`cal_genetic_algorithm.h`)

### 3.3 文件列表 (Files)

按字母顺序列出所有头文件和源文件，包含：
- 文件描述
- 包含的函数列表
- 数据结构列表
- 宏定义列表

### 3.4 数据结构 (Data Structures)

所有公共数据结构的详细文档：
- 结构体定义
- 字段说明
- 使用示例

### 3.5 函数列表 (Functions)

所有公共函数的详细文档：
- 函数原型
- 功能描述
- 参数说明
- 返回值说明
- 使用示例
- 注意事项

### 3.6 搜索功能 (Search)

全文搜索功能，可以快速查找：
- 函数名
- 数据类型
- 宏定义
- 关键字

---

## 4. API文档使用指南 (Using API Documentation)

### 4.1 查找函数

1. 点击顶部菜单的 "Modules" 或"Files"
2. 浏览模块列表或文件列表
3. 点击感兴趣的模块或文件
4. 查看函数列表和详细说明

### 4.2 查看示例代码

许多函数包含使用示例，位于函数文档的底部。

### 4.3 理解数据结构

1. 点击顶部菜单的 "Data Structures"
2. 浏览结构体列表
3. 点击结构体名称查看详细说明
4. 查看字段说明和使用示例

### 4.4 搜索功能

1. 点击顶部的搜索框
2. 输入关键字（函数名、类型名等）
3. 查看搜索结果
4. 点击结果查看详细文档

---

## 5. API文档内容示例 (API Documentation Examples)

### 5.1 函数文档示例

```c
/**
 * @brief 执行Clarke变换
 * 
 * 将三相静止坐标系（abc）转换为两相静止坐标系（αβ）。
 * 
 * 数学公式：
 * - Iα = Ia
 * - Iβ = (Ia + 2*Ib) / √3
 * 
 * @param[in]  abc      输入三相电流（Ia, Ib, Ic）
 * @param[out] alphabeta 输出两相电流（Iα, Iβ）
 * 
 * @return 错误码
 * @retval CAL_OK                成功
 * @retval CAL_ERROR_NULL_POINTER 输入或输出指针为空
 * 
 * @note 三相电流应满足 Ia + Ib + Ic = 0
 * 
 * @par 示例：
 * @code
 * cal_abc_t abc = {10.0f, -5.0f, -5.0f};
 * cal_alphabeta_t alphabeta;
 * cal_error_t result = clarke_transform(&abc, &alphabeta);
 * if (result == CAL_OK) {
 *     printf("Iα = %f, Iβ = %f\n", alphabeta.alpha, alphabeta.beta);
 * }
 * @endcode
 * 
 * @see inverse_clarke_transform
 * @see park_transform
 */
cal_error_t clarke_transform(const cal_abc_t* abc, cal_alphabeta_t* alphabeta);
```

### 5.2 数据结构文档示例

```c
/**
 * @brief 三相量结构
 * 
 * 用于表示三相电流、电压或其他三相量。
 * 
 * @note 对于平衡三相系统，应满足 a + b + c = 0
 */
typedef struct {
    cal_real_t a;  /**< A相分量 */
    cal_real_t b;  /**< B相分量 */
    cal_real_t c;  /**< C相分量 */
} cal_abc_t;
```

---

## 6. 文档质量检查 (Documentation Quality Check)

### 6.1 检查警告

生成文档后，检查 `doxygen_warnings.log` 文件：

```bash
cat doxygen_warnings.log
```

理想情况下，该文件应该为空或只有少量警告。

### 6.2 常见警告类型

- **未文档化的函数：** 函数缺少Doxygen注释
- **未文档化的参数：** 函数参数缺少@param标签
- **未文档化的返回值：** 函数缺少@return标签
- **无效的引用：** @see或@ref引用不存在的符号

### 6.3 修复警告

1. 打开警告中提到的源文件
2. 添加或修正Doxygen注释
3. 重新生成文档
4. 验证警告已消除

---

## 7. 自定义文档 (Customizing Documentation)

### 7.1 修改Doxyfile

Doxyfile包含所有Doxygen配置选项。常用配置：

```
PROJECT_NAME           = "Control Algorithms Library"
PROJECT_BRIEF          = "Modular Control Algorithms for Embedded Systems"
OUTPUT_DIRECTORY       = docs
INPUT                  = include/ src/ README.md
RECURSIVE              = YES
EXTRACT_ALL            = YES
GENERATE_HTML          = YES
GENERATE_LATEX         = NO
```

### 7.2 添加自定义页面

在项目根目录创建Markdown文件，然后在Doxyfile中添加：

```
INPUT += custom_page.md
```

### 7.3 修改样式

修改 `docs/html/` 目录下的CSS文件可以自定义文档外观。

---

## 8. 持续集成 (Continuous Integration)

### 8.1 自动生成文档

在CI/CD流水线中添加文档生成步骤：

```yaml
# GitHub Actions示例
- name: Generate Documentation
  run: |
    sudo apt-get install doxygen
    doxygen Doxyfile
    
- name: Deploy Documentation
  uses: peaceiris/actions-gh-pages@v3
  with:
    github_token: ${{ secrets.GITHUB_TOKEN }}
    publish_dir: ./docs/html
```

### 8.2 文档质量门禁

在CI中检查文档警告：

```bash
doxygen Doxyfile 2>&1 | tee doxygen.log
if [ -s doxygen_warnings.log ]; then
    echo "Documentation warnings found!"
    cat doxygen_warnings.log
    exit 1
fi
```

---

## 9. 故障排除 (Troubleshooting)

### 9.1 Doxygen未找到

**问题：** 运行doxygen时提示"command not found"

**解决方案：**
1. 确认Doxygen已安装：`doxygen --version`
2. 检查PATH环境变量
3. 重启终端或IDE

### 9.2 中文乱码

**问题：** 生成的文档中中文显示为乱码

**解决方案：**
1. 确保源文件使用UTF-8编码保存
2. 在Doxyfile中设置：`INPUT_ENCODING = UTF-8`
3. 设置：`ALLOW_UNICODE_NAMES = YES`

### 9.3 文档不完整

**问题：** 某些函数或文件没有出现在文档中

**解决方案：**
1. 检查文件是否在INPUT路径中
2. 检查RECURSIVE是否设置为YES
3. 检查FILE_PATTERNS是否包含文件扩展名
4. 检查函数是否为static（私有函数默认不生成文档）

### 9.4 图表不显示

**问题：** 调用图和依赖图不显示

**解决方案：**
1. 安装Graphviz：`sudo apt-get install graphviz`
2. 在Doxyfile中设置：`HAVE_DOT = YES`
3. 重新生成文档

---

## 10. 最佳实践 (Best Practices)

### 10.1 编写文档注释

- 使用 `/** */` 风格的注释
- 为所有公共函数添加文档
- 使用@param、@return、@note等标签
- 包含使用示例
- 说明算法原理和数学公式

### 10.2 保持文档更新

- 修改代码时同步更新文档
- 定期检查文档警告
- 审查生成的文档确保准确性

### 10.3 组织文档

- 使用@defgroup将相关函数分组
- 使用@ingroup将函数加入组
- 创建模块层次结构

### 10.4 提供示例

- 为复杂函数提供使用示例
- 示例代码应该可以直接运行
- 说明典型使用场景

---

## 11. 参考资源 (References)

- **Doxygen官方网站：** https://www.doxygen.nl/
- **Doxygen手册：** https://www.doxygen.nl/manual/
- **Doxygen命令参考：** https://www.doxygen.nl/manual/commands.html
- **Markdown支持：** https://www.doxygen.nl/manual/markdown.html

---

**文档结束**
