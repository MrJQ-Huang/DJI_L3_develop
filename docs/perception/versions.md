# 版本与开发环境

所有版本位于同一Git仓库，main不直接开发。

| 版本 | 提交 | 稳定标签 | 用途 |
|---|---|---|---|
| 系统标定前1.0版本 | d5f72ab | calibration/pre-v1.0 | 原标定开发前里程碑 |
| 空地感知标定系统V1.0 | 188ea6d | calibration/v1.0 | 精简发布代码，完整联合标定 |
| 基础感知开发 | feature/perception-v1 | 验收后建立 | YOLO视觉与激光距离 |

前两个提交不构成直接祖先链：V1.0是从主分支整理的核心代码快照。标签与这张索引把它们放在同一版本管理体系，保留实际历史，不重写提交。

历史d5f72ab作者为agpc <agpc@localhost.localdomain>，188ea6d作者为LouisRuiY的GitHub noreply身份。Git作者表示提交署名，GitHub登录账号表示推送认证，二者可以不同。本轮沿用仓库本地已配置agpc身份；不改过去署名。

原工作目录 agps-docker/workspace 保留原分支与本地改动。基础感知位于独立worktree agps-perception-v1；两者的代码、数据输出和依赖独立。标定会话复制至新目录供联合标定使用；推理只读选择的标定，不覆盖原会话。模型、数据、日志均不入Git。

查看：
```bash
git log --all --oneline --decorate -20
git tag -n
git worktree list
```

独立检出历史版本（目的地必须尚不存在）：
```bash
git worktree add --detach ../agps-calibration-v1 calibration/v1.0
```

在新工作目录按该版本README准备依赖后启动。Git标签恢复代码，不恢复采集数据、外部SDK、驱动环境或模型。新功能需要撤销时对相关提交使用git revert，避免reset覆盖当前工作。切换前停止该工作目录启动的采集与感知进程。
