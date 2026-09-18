# 团队协作流程

## 日常开发

从最新主分支创建任务分支：

    git switch main
    git pull --ff-only origin main
    git switch -c feature/简短功能名

完成修改和本地测试后：

    git add 路径
    git commit -m "清晰描述本次修改"
    git push -u origin feature/简短功能名

在 GitHub 创建指向 main 的 Pull Request。CI 通过后进行代码检查，再使用
Squash merge 合并。合并后删除远程任务分支。

## 小团队阶段

- 允许成员直接推送自己的任务分支。
- main 不直接开发；所有正式修改通过 Pull Request 合并。
- 人手不足时可以暂不要求一名批准者，但作者必须自查变更和CI结果。
- 团队扩大后，再启用至少一人批准和禁止管理员绕过。

## 测试边界

GitHub Actions 自动验证纯软件部分：语法、外参数学和离线标定入口。相机SDK、
ARS548、LiDAR及ROS实时链路需要真实硬件，必须在PR中填写人工验证结果。
