# UAVdaohang 完整归档

本目录准备上传到用户自己的私有 GitHub 仓库。顶层 src、scripts、config、docs、tests、simulation 供浏览；完整原始目录（包括 outputs、deliverables 和 .deps）保存在 snapshot 分卷中。

每个分卷不超过 45 MiB。所有分卷必须一并保留。original_files_manifest.json 记录归档前每个文件的 SHA-256，snapshot/snapshot.json 记录整个压缩包的 SHA-256。

验证（需要 Python 3）：

```bash
python3 verify_backup.py
```

恢复（在归档根目录运行）：

```bash
mkdir -p "$HOME/restored_projects"
cat snapshot/UAVdaohang.tar.gz.part* | tar -xzf - -C "$HOME/restored_projects"
```

恢复后项目位于 ~/restored_projects/UAVdaohang。完整归档保存了原始路径引用，换位置使用前应调整。PX4-Autopilot、ROS、Gazebo 等外部依赖不在本归档内。原有符号链接只保存链接本身，不打包链接指向的外部目录。

本地原项目只有在上传成功、重新下载且逐文件校验通过后才能删除。
