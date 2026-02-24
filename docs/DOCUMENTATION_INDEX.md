# Control Algorithms Library - Documentation Index

**项目名称：** 控制算法仓库 (Control Algorithms Library)  
**文档版本：** 1.0  
**最后更新：** 2026-02-24

---

## 文档概览 (Documentation Overview)

本文档索引提供了控制算法仓库所有文档的快速导航。

---

## 1. 入门文档 (Getting Started)

### 1.1 项目概述
- **README.md** - 项目简介、快速开始、编译指南
- **RELEASE_NOTES.md** - 版本发布说明、功能列表、已知问题

### 1.2 安装和配置
- **README.md** - 系统要求、依赖安装、构建步骤
- **CMakeLists.txt** - CMake构建配置

---

## 2. API文档 (API Documentation)

### 2.1 生成API文档
- **docs/API_DOCUMENTATION_GUIDE.md** - API文档生成和使用指南
- **generate_docs.ps1** - Windows文档生成脚本
- **generate_docs.sh** - Linux/macOS文档生成脚本
- **Doxyfile** - Doxygen配置文件

### 2.2 在线API文档
生成后位于：`docs/html/index.html`

包含内容：
- 所有公共API的详细说明
- 函数参数和返回值
- 数据结构定义
- 使用示例
- 模块分组
- 搜索功能

### 2.3 快速参考
- **docs/API_SUMMARY.md** - API概览和快速参考
- **docs/QUICK_REFERENCE.md** - 常用函数快速查询

---

## 3. 使用指南 (User Guides)

### 3.1 算法使用示例
位于 `examples/` 目录：

#### FOC控制
- **example_foc_complete.c** - 完整FOC控制链示例
- **example_clarke_asm.c** - Clarke变换汇编优化示例
- **example_svpwm_asm.c** - SVPWM汇编优化示例

#### 电源控制
- **example_power_control_complete.c** - 完整电源控制系统示例
- **example_buck_boost.c** - Buck-Boost变换器示例
- **example_llc_resonant.c** - LLC谐振变换器示例
- **example_full_bridge.c** - 全桥变换器示例
- **example_half_bridge.c** - 半桥变换器示例
- **example_soft_start_protection.c** - 软启动和保护示例

#### 先进控制
- **example_fuzzy_pid.c** - 模糊PID控制器示例
- **example_sliding_mode.c** - 滑模控制示例
- **example_neural_pid.c** - 神经网络PID示例
- **example_genetic_algorithm.c** - 遗传算法示例
- **example_particle_swarm.c** - 粒子群优化示例
- **example_gradient_descent.c** - 梯度下降示例
- **example_newton_method.c** - 牛顿法示例

#### 观测器和估计
- **example_luenberger_observer.c** - 龙伯格观测器示例
- **example_rls.c** - 递推最小二乘法示例

#### PWM调制
- **example_spwm.c** - 正弦PWM示例
- **example_deadtime_compensation.c** - 死区补偿示例

#### 滤波器
- **example_iir_fir.c** - IIR/FIR滤波器示例

### 3.2 算法实现文档
位于 `docs/` 目录：

- **CLARKE_ASM_OPTIMIZATION.md** - Clarke变换汇编优化详解
- **SVPWM_ASM_OPTIMIZATION.md** - SVPWM汇编优化详解
- **TRIG_ASM_OPTIMIZATION.md** - 三角函数汇编优化详解
- **BUCK_BOOST_IMPLEMENTATION.md** - Buck-Boost实现详解
- **LLC_RESONANT_IMPLEMENTATION.md** - LLC谐振变换器实现详解
- **GENETIC_ALGORITHM_IMPLEMENTATION.md** - 遗传算法实现详解
- **NEURAL_PID_IMPLEMENTATION.md** - 神经网络PID实现详解
- **GRADIENT_DESCENT.md** - 梯度下降算法详解
- **NEWTON_METHOD.md** - 牛顿法详解
- **PARTICLE_SWARM_OPTIMIZATION.md** - 粒子群优化详解
- **IFFT_VERIFICATION.md** - IFFT验证文档
- **ERROR_RECOVERY_IMPLEMENTATION.md** - 错误恢复实现详解
- **PARAMETER_VALIDATION_SUMMARY.md** - 参数验证总结

---

## 4. 测试文档 (Testing Documentation)

### 4.1 测试指南
- **TESTING.md** - 测试框架使用指南、测试执行方法
- **run_all_tests.ps1** - Windows测试运行脚本
- **run_all_tests.sh** - Linux/macOS测试运行脚本
- **run_tests_only.ps1** - Windows仅运行测试（不重新编译）
- **run_tests_only.sh** - Linux/macOS仅运行测试

### 4.2 测试报告
- **docs/FINAL_TEST_REPORT.md** - 最终测试报告
  - 单元测试结果（14个测试套件）
  - 属性测试结果（6个属性测试）
  - 集成测试结果（2个集成测试）
  - 测试覆盖率分析
  - 已知问题和建议

- **test_results/test_summary_manual.txt** - 手动测试总结
- **test_results/test_report_*.txt** - 详细测试执行日志

### 4.3 测试代码
位于 `tests/` 目录：

#### 单元测试 (`tests/unit/`)
- test_error.c - 错误处理测试
- test_math.c - 数学函数测试
- test_cordic.c - CORDIC算法测试
- test_lookup_table.c - 查表法测试
- test_clarke.c - Clarke变换测试
- test_park.c - Park变换测试
- test_pid.c - 位置式PID测试
- test_pid_incremental.c - 增量式PID测试
- test_pid_integral_separation.c - 积分分离PID测试
- test_pid_anti_windup.c - 抗积分饱和PID测试
- test_first_order_lpf.c - 一阶低通滤波器测试
- test_moving_average.c - 移动平均滤波器测试
- test_kalman.c - 卡尔曼滤波器测试
- test_matrix.c - 矩阵运算测试
- test_reset_functions.c - 重置函数测试

#### 属性测试 (`tests/property/`)
- property_transforms.c - 变换算法属性测试
- property_filters.c - 滤波器属性测试

#### 集成测试 (`tests/integration/`)
- test_foc_chain.c - FOC控制链集成测试
- test_power_control.c - 电源控制系统集成测试

---

## 5. 性能文档 (Performance Documentation)

### 5.1 性能报告
- **docs/FINAL_PERFORMANCE_REPORT.md** - 最终性能基准报告
  - FOC变换性能（Clarke/Park）
  - SVPWM调制性能
  - PID控制器性能
  - 三角函数性能
  - 矩阵运算性能
  - FFT性能
  - C vs 汇编性能对比
  - 实时性能分析

- **benchmark_c_vs_asm_results.md** - C vs 汇编详细对比
- **benchmark_example_results.md** - 基准测试示例结果

### 5.2 基准测试代码
位于 `benchmarks/` 目录：

- **benchmark_framework.c/h** - 基准测试框架
- **benchmark_clarke_park.c** - Clarke/Park变换基准测试
- **benchmark_svpwm.c** - SVPWM基准测试
- **benchmark_pid.c** - PID控制器基准测试
- **benchmark_matrix.c** - 矩阵运算基准测试
- **benchmark_fft.c** - FFT基准测试
- **benchmark_c_vs_asm.c** - C vs 汇编对比测试
- **benchmark_example.c** - 基准测试示例
- **benchmark_template.c** - 基准测试模板
- **benchmarks/README.md** - 基准测试说明

---

## 6. 设计文档 (Design Documentation)

### 6.1 需求和设计
位于 `.kiro/specs/control-algorithms-library/` 目录：

- **requirements.md** - 需求文档
  - 150+种算法的详细需求
  - 验收标准
  - 功能描述

- **design.md** - 设计文档
  - 架构设计
  - 模块划分
  - 数据模型
  - API接口规范
  - 正确性属性定义
  - 测试策略

- **tasks.md** - 实现计划
  - 任务分解
  - 实现顺序
  - 依赖关系
  - 完成状态

### 6.2 配置文件
- **.kiro/specs/control-algorithms-library/.config** - 规格配置

---

## 7. 源代码文档 (Source Code Documentation)

### 7.1 头文件 (`include/`)
所有公共API头文件，包含Doxygen注释：

#### 核心
- cal_types.h - 数据类型定义
- cal_error.h - 错误码定义
- cal_config.h - 配置选项
- cal_math.h - 数学函数接口

#### FOC控制
- cal_clarke.h - Clarke变换
- cal_park.h - Park变换
- cal_svpwm.h - SVPWM调制

#### PID控制器
- cal_pid.h - PID控制器族

#### 电机控制
- cal_current_loop.h - 电流环
- cal_speed_loop.h - 速度环
- cal_position_loop.h - 位置环

#### 电源控制
- cal_buck.h, cal_boost.h, cal_buck_boost.h
- cal_full_bridge.h, cal_half_bridge.h
- cal_llc_resonant.h
- cal_soft_start.h, cal_overcurrent_protection.h

#### 滤波器
- cal_first_order_lpf.h, cal_second_order_lpf.h
- cal_moving_average.h, cal_kalman.h
- cal_butterworth.h, cal_median_filter.h
- cal_iir.h, cal_fir.h

#### 观测器
- cal_sliding_mode_observer.h
- cal_extended_kalman_filter.h
- cal_luenberger_observer.h

#### 无感控制
- cal_if_startup.h, cal_hfi.h
- cal_hybrid_sensorless.h

#### 弱磁控制
- cal_voltage_limit_weakening.h
- cal_mtpa.h

#### 参数辨识
- cal_resistance_id.h, cal_inductance_id.h
- cal_rls.h

#### 数学和信号处理
- cal_cordic.h, cal_lookup_table.h
- cal_matrix.h
- cal_fft.h, cal_window_functions.h
- cal_linear_interp.h, cal_cubic_spline.h
- cal_least_squares.h

#### 优化算法
- cal_gradient_descent.h, cal_newton_method.h
- cal_particle_swarm.h

#### PWM调制
- cal_spwm.h, cal_dpwm.h
- cal_deadtime_compensation.h

#### 先进控制
- cal_fuzzy_pid.h, cal_sliding_mode.h
- cal_mpc.h, cal_neural_pid.h
- cal_genetic_algorithm.h

### 7.2 源文件 (`src/`)
按模块组织的实现文件：
- src/control/ - 控制算法
- src/motor/ - 电机控制
- src/power/ - 电源控制
- src/filter/ - 滤波器
- src/observer/ - 观测器
- src/math/ - 数学运算
- src/signal/ - 信号处理

### 7.3 汇编优化 (`asm/`)
- asm/arm_cortex_m/ - ARM Cortex-M汇编优化

---

## 8. 构建和配置 (Build and Configuration)

### 8.1 构建系统
- **CMakeLists.txt** - 主CMake配置
- **tests/CMakeLists.txt** - 测试CMake配置
- **benchmarks/CMakeLists.txt** - 基准测试CMake配置

### 8.2 配置文件
- **include/cal_config.h** - 算法库配置选项
  - 浮点精度选择
  - 汇编优化开关
  - 数学常数定义
  - 查表法配置

### 8.3 构建脚本
- **generate_docs.ps1/sh** - 文档生成脚本
- **run_all_tests.ps1/sh** - 测试运行脚本

---

## 9. 其他文档 (Other Documentation)

### 9.1 项目管理
- **.gitignore** - Git忽略文件配置
- **LICENSE** - 许可证文件（如果有）

### 9.2 开发工具
- **Doxyfile** - Doxygen配置
- **doxygen_warnings.log** - Doxygen警告日志（生成后）

---

## 10. 文档使用建议 (Documentation Usage Recommendations)

### 10.1 新用户
1. 阅读 **README.md** 了解项目概况
2. 阅读 **RELEASE_NOTES.md** 了解当前版本状态
3. 查看 **examples/** 目录学习使用方法
4. 生成并浏览 **API文档** 了解详细接口

### 10.2 开发者
1. 阅读 **design.md** 了解架构设计
2. 阅读 **requirements.md** 了解需求细节
3. 查看 **源代码注释** 了解实现细节
4. 参考 **测试代码** 了解使用方式

### 10.3 测试人员
1. 阅读 **TESTING.md** 了解测试框架
2. 查看 **FINAL_TEST_REPORT.md** 了解测试状态
3. 运行测试脚本验证功能
4. 查看测试代码了解测试方法

### 10.4 性能优化
1. 阅读 **FINAL_PERFORMANCE_REPORT.md** 了解性能基准
2. 查看汇编优化文档了解优化技术
3. 运行基准测试对比性能
4. 参考优化建议进行改进

---

## 11. 文档维护 (Documentation Maintenance)

### 11.1 文档更新原则
- 代码修改时同步更新文档
- 添加新功能时添加使用示例
- 修复问题时更新已知问题列表
- 性能优化后更新性能报告

### 11.2 文档质量检查
- 定期检查Doxygen警告
- 验证示例代码可运行
- 确保文档与代码一致
- 审查文档可读性

---

## 12. 快速链接 (Quick Links)

### 核心文档
- [README](../README.md)
- [Release Notes](../RELEASE_NOTES.md)
- [API Documentation Guide](API_DOCUMENTATION_GUIDE.md)

### 测试和性能
- [Testing Guide](../TESTING.md)
- [Final Test Report](FINAL_TEST_REPORT.md)
- [Final Performance Report](FINAL_PERFORMANCE_REPORT.md)

### 设计和需求
- [Requirements](../.kiro/specs/control-algorithms-library/requirements.md)
- [Design](../.kiro/specs/control-algorithms-library/design.md)
- [Tasks](../.kiro/specs/control-algorithms-library/tasks.md)

### 示例代码
- [Examples Directory](../examples/)
- [Test Code](../tests/)
- [Benchmark Code](../benchmarks/)

---

**文档索引结束**

如有任何文档相关问题，请参考本索引或联系项目维护者。
