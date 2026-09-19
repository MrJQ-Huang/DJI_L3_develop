# 多模态团队工作流

## 1. 仓库信息

- GitHub：<https://github.com/Elaine712/Air_Ground_Perception_System>
- SSH：`git@github.com:Elaine712/Air_Ground_Perception_System.git`
- 稳定分支：`main`
- 合并方式：Squash merge
- 自动测试：GitHub Actions / `software-tests`

`main` 只保存团队确认后的稳定代码。日常开发必须使用独立分支，不在
`main` 上直接修改和提交。

## 2. 如何加入私有仓库

仓库所有者进入：

`Settings -> Collaborators -> Add people`

输入成员的 GitHub 用户名并发送邀请。成员接受邀请后才能 clone、pull 和 push。
每位成员必须使用自己的 GitHub 账号和 SSH key，不共享其他人的私钥或访问令牌。

成员配置 SSH 后测试：

    ssh -T git@github.com

首次下载：

    cd ~/Desktop
    git clone git@github.com:Elaine712/Air_Ground_Perception_System.git
    cd Air_Ground_Perception_System

配置自己的提交身份：

    git config user.name "自己的姓名"
    git config user.email "自己的GitHub邮箱"

检查：

    git remote -v
    git branch --show-current
    git status

## 3. 每次开始开发

不要直接在旧功能分支上继续下一项任务。先同步最新 `main`，再创建新分支：

    git switch main
    git pull --ff-only origin main
    git switch -c feature/lidar-calibration

常用分支前缀：

- `feature/`：新增功能
- `fix/`：修复错误
- `refactor/`：结构调整但不改变功能
- `docs/`：文档
- `test/`：测试

示例：

    feature/lidar-calibration
    feature/camera-radar-projection
    fix/radar-reacquire
    refactor/camera-controller
    docs/deployment-guide

## 4. 修改和本地检查

先查看自己修改了什么：

    git status
    git diff

运行项目当前的基础测试：

    python3 -m compileall -q calibration_system tests
    python3 -m unittest discover -s tests -v
    ./run.sh calibrate --help
    ./run.sh stereo --help
    ./run.sh distance --help

涉及真实硬件时，还要人工记录：

- 使用的相机、雷达或激光雷达型号
- 网络地址、ROS topic 和 frame
- 实际执行的启动命令
- 测试数据与结果
- 没有验证的功能和已知风险

## 5. 第一次操作：只提交并推送分支

只添加本任务相关文件，不建议不检查就直接 `git add .`：

    git add calibration_system/lidar tests docs
    git status
    git commit -m "增加激光雷达标定模块"
    git push -u origin feature/lidar-calibration

到这里先停止，不要刚 push 就立即合并。

在 GitHub 创建：

`feature/lidar-calibration -> main`

的 Pull Request，等待 GitHub Actions 完成。把以下信息发给团队：

- 分支名和 Pull Request 链接
- 修改目的
- 主要文件
- 自动测试结果
- 真实硬件测试结果
- 需要团队确认的问题

当前不强制指定审核者，但至少应给团队留出检查时间。作者可以在团队确认无问题后
自己执行合并。

## 6. 第二次操作：确认后再合并

推荐在 GitHub Pull Request 页面确认：

- CI 显示绿色
- 没有未解决讨论
- 团队没有提出阻止合并的问题
- 功能分支没有落后于 `main`

然后点击 `Squash and merge`。不要使用普通 merge commit。

合并后本地清理：

    git switch main
    git pull --ff-only origin main
    git branch -d feature/lidar-calibration
    git fetch --prune

远程功能分支会在合并后自动删除。

### 必须使用命令行合并时

仍建议先完成“推送分支、等待 CI、通知团队”这第一次操作。确认后第二次执行：

    git switch main
    git pull --ff-only origin main
    git merge --squash feature/lidar-calibration
    git commit -m "增加激光雷达标定模块"
    git push origin main

然后删除分支：

    git branch -d feature/lidar-calibration
    git push origin --delete feature/lidar-calibration

命令行合并不会自动关联 Pull Request，因此优先使用 GitHub 的 Squash merge。

## 7. 分支开发期间 main 更新了

在功能分支中同步最新 `main`：

    git fetch origin
    git rebase origin/main

若出现冲突：

    git status

逐个修改冲突文件，确认无误后：

    git add 冲突文件
    git rebase --continue

完成后重新测试，并更新远程功能分支：

    git push --force-with-lease

只允许对自己的功能分支使用 `--force-with-lease`，禁止对 `main` 使用普通
`--force`。

## 8. 数据和安全要求

禁止提交：

- SSH 私钥、GitHub Token、密码
- MVS SDK 和商业驱动安装包
- 大型 PNG/JPG 原始采集
- rosbag、DB3、PCD 和大型压缩包
- 含个人凭据的配置文件

允许提交：

- 源代码、配置、启动文件和测试
- 小型标定 CSV、JSON、YAML
- 数据目录 README、下载地址和校验值
- 脱敏后的实验结果

提交前检查：

    git status
    git diff --cached

发现密钥已经提交时，不要只删除文件后继续 push，应立即停止、撤销密钥并通知仓库
管理员。

## 9. 常见错误

### 在 main 上误改文件但还没有提交

    git switch -c fix/简短说明

修改会保留到新分支，然后正常提交。

### push 被拒绝

先确认当前分支：

    git branch --show-current
    git remote -v

不要用强制推送覆盖别人的分支。先执行：

    git fetch origin
    git rebase origin/main

### CI 失败

打开 GitHub 的 `Actions` 或 Pull Request 的检查详情，找到第一个失败步骤。修复后：

    git add 相关文件
    git commit -m "修复自动测试"
    git push

同一 Pull Request 会自动更新并重新运行 CI。

## 10. 交给 Codex 的任务模板

可以把下面内容连同具体任务交给团队成员的 Codex：

> 仓库是 https://github.com/Elaine712/Air_Ground_Perception_System。
> 开始前先读取 README.md 和 CONTRIBUTING.md，再按 README 文档导航
> 只读本任务相关的专项文档。先切换 main 并执行
> git pull --ff-only origin main，再创建与任务对应的 feature/fix/refactor/docs
> 分支。不要直接提交 main，不要提交原始传感器大文件、密钥或SDK。完成后运行本地
> 测试，检查 git diff，只提交本任务相关内容并 push 功能分支。第一次操作到 push
> 分支为止，不要立即合并；报告分支、提交、测试和风险。得到团队确认后，第二次操作
> 再通过 GitHub Squash merge 合入 main。

## 11. 最短日常命令

第一次操作：

    git switch main
    git pull --ff-only origin main
    git switch -c feature/任务名
    # 修改并测试
    git add 相关文件
    git commit -m "本次修改"
    git push -u origin feature/任务名

团队确认后的第二次操作：

    # 优先在 GitHub Pull Request 页面执行 Squash and merge
    git switch main
    git pull --ff-only origin main
    git branch -d feature/任务名
    git fetch --prune
