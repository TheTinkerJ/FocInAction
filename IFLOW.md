# iFlow CLI 上下文信息

## 项目概述

这是一个用于记录FOC（Field-Oriented Control）探索过程的项目，名为"FocInAction"。该项目主要包含探索过程中的各个阶段、里程碑以及相关的Arduino脚本。虽然这是一个Python项目，但使用Python主要是为了利用其脚本的便利性来串接一些工作流。项目的核心工作是文档维护和计划阶段的维护。

## 阶段和里程碑管理

项目的各个阶段和里程碑将通过Python脚本进行维护和管理。具体的管理方式和脚本将在后续开发中详细说明。

## Arduino脚本

项目中将包含与FOC探索相关的Arduino脚本，这些脚本将用于实现和测试FOC算法。Arduino脚本的开发和维护将是项目的重要组成部分。

## 时间线展示需求

需要创建一个时间线文档，完整地展示FOC探索过程。时间线应包含日期、事件描述、相关代码文件链接、结果和发现、遇到的问题及解决方案等信息。

## 构建和运行

该项目使用 `pyproject.toml` 文件进行配置，要求 Python 版本 >= 3.12。

要运行项目，可以执行以下命令：

```bash
python hello.py
```

这将输出：

```
Hello from focinaction!
```

## 开发规范和约定

- Python 版本要求：>= 3.12
- 项目使用 `pyproject.toml` 进行依赖管理
- 代码风格遵循标准的 Python 约定
- 使用 `.gitignore` 文件来忽略不需要版本控制的文件和目录
- 文档维护是项目的重要组成部分
- 计划阶段的维护通过Python脚本进行管理
- Arduino脚本的开发和维护遵循特定的命名和结构规范
- 时间线记录需包含日期、事件描述、相关代码链接、结果和问题解决方案
- Arduino代码文件名需包含日期前缀，格式为YYYYMMDD_descriptive_name.ino，以便在时间线中正确排序和引用
- 时间线文档位于docs/timeline.md，模板位于docs/timeline_template.md
- 时间线记录规范详见docs/timeline_guidelines.md