# GitHub 推送链路与历史大文件清洗（2026-10-12）

## 推送通道（已持久化到 ~/.ssh/config）

GitHub SSH:22 被墙，可用通道 = ssh.github.com:443 + SOCKS5：

```
Host github.com
    HostName ssh.github.com
    Port 443
    User git
    IdentityFile ~/.ssh/id_ed25519_github
    IdentitiesOnly yes
    ProxyCommand nc -X 5 -x 127.0.0.1:7897 %h %p
```

原来用的 /tmp/gh_ssh443 是临时文件，重启丢失，现在不用了。
克隆/拉取 HTTP 资源仍需三代理环境变量（见 [[network-proxy-7897]]）。

**注意**：443+SOCKS5 通道上传 ~20KB/s 且大流量会中途 Broken pipe（8MB 左右断过一次）。
大推送用分批：`git push origin <中间提交>:refs/heads/main` 逐提交推，断点小。

## 历史里的大文件（GH001 100MB 拒收）

`git filter-repo --force --invert-paths --path <路径>` 从全部历史剔除。
本仓库剔过：humanoid_upper_body_v3/usd/、两个 urdf/*/configuration/（URDF 导入产物
各 290~305MB）、meshes/visual/base_link.STL（117MB）。.git 355MB→38MB。
filter-repo 要求 fresh clone（本地操作后在克隆里做，bundle 备份先行）。
事后 reflog expire + gc 才回收旧对象。

.gitignore 已加：humanoid_upper_body_v3/usd/、humanoid_upper_body_v3/urdf/*/configuration/、
humanoid_upper_body_v3/meshes/visual/base_link.STL、assets/RM65-6FB-V/urdf/configuration/。
**SX_Link.STL 34MB 保留在库里**（低于限制，URDF 渲染要用）。

## commit vs push

VSCode/命令行 commit 只是本地写对象（大文件慢但能成）；push 才会被 GitHub
pre-receive hook 以 GH001 拒（单文件 >100MB 硬限）。文件进了历史后 .gitignore 无效。
VSCode ✓"提交"≠上传，必须再"同步更改"。

## 双远端（2026-10-14 起）

- origin 配了双 push URL：`git push origin main` 先推内网 GitLab
  (git@8.137.122.254:embodied-ai/vla/RouteManager.git) 再推 GitHub；
  另有独立 gitlab remote。内网 SSH 22 直连不走代理，账号 @linjunyi。
- 项目路径是 **embodied-ai/vla/RouteManager**（vla 是子组，不是 linjunyi 名下）。
- **GitLab main 默认受保护禁止 force push**：改写历史后要去
  Settings → Repository → Protected branches 临时 Unprotect，推完再开。
- filter-repo 会清空 remote 和远程跟踪引用，重写后要重配 remote +
  branch.main.remote/merge。
- 改历史提交人：`--mailmap` 文件格式
  `新名 <新邮箱> <旧邮箱>`（只改名邮箱不变也这么写）；
  本仓提交人 2026-10-14 由"眉山大学"改为 o_range（邮箱 gitee noreply 不变），
  user.name 同步改 o_range。

## 研发快照与每周同步（2026-11-23）

- 用户要求立即同步当前新代码到 GitHub/GitLab，并在以后每周五北京时间 17:00 重复执行；日程由 Codex 自动化维护，实际启用状态以应用中的任务为准。
- 本次工作分支为 `codex/platform-cleanup`，同步前两端该分支和 `main` 均为 `1b7d0f1`。将当前研发代码提交到同名分支，不自动合入 `main`，源码备份不改变功能发布和原生/真机验收范围。
- 同步须审查并明确选择源码、配置、文档、测试和必要前端资源；不使用无差别 `git add .`，不强制加入忽略文件。数据、原 CAD、大模型和 `outputs` 数据盘目标继续外置，入口软链必须保留。
- `origin` 的两个 push URL 分别指向 GitLab 与 GitHub；一个推送命令可能部分成功。完成后须分别用 `git ls-remote` 对比目标分支哈希，失败时只重试失败一端，禁止强推和历史重写。
- 本次同步前，200 个候选 Python 文件、8 个 JSON 和 3 个 shell 脚本的语法检查通过；在指定 6.2 Python 中清除 DISPLAY/PYTHONPATH/LD_LIBRARY_PATH 后运行离线 unittest：395 项，394 通过、1 跳过，耗时 66.258 秒。本次未启动 Kit 或扩大现场验收范围。

## 统一同步 main（2026-11-23 后续要求，取代上述分支选择约定）

- 用户随后明确要求将最新代码合入 `main`，推送 GitHub/GitLab；每周五北京时间 17:00 也统一同步 `main`，不再以运行时检出的分支作为远端目标。
- 本机 `main` 从 `728136c` 快进至 `c2a4eea`，包含已同步的完整研发快照，无合并冲突；本轮只追加同步约定和文档状态更新。运行代码与上一轮 395 项离线回归所测版本一致，不重复运行仿真或扩大验收声明。
- 定时任务继续使用 `routemanager-github-gitlab`，更新现有任务而不新建重复任务。若以后工作区位于其它开发分支，须先选择性提交最新代码，再安全合入本机 `main`；发生冲突保留现场，不强推、不丢弃修改。
- 推送必须明确指定 `refs/heads/main`，并分别核对 GitHub 与 GitLab 的 `main` 提交哈希一致。源码进入 `main` 不代表未完成的硬件、现场或训练验收已通过。

## 2026-11-27 每周同步的离线检查

- 本轮从 `main` 的 `c6fff82` 收集 134 个源码、配置、文档和测试文件，约 1.10 MB；原始模型、NuRec、数据集和交付 ZIP 均留在忽略的外部资产目录，三个受保护软链保持原样。
- 为避免并发研发改变待测文件，先将明确审查的路径暂存为固定 Git 树，再用 `git archive` 导出到独立临时目录。完整回归在该快照执行，原工作区后续修改不覆盖、不自动混入本次提交；提交前须再次核对 HEAD 和索引树。
- 80 个 Python、5 个 JSON、7 个 shell、5 个 JavaScript、1 个 TOML 和 1 个 XML 的语法检查通过，常见凭据模式检查无命中。保留 NVIDIA 原始许可证文本的末尾空行，不批量改写第三方许可证格式。
- 指定 Isaac Sim 6.2 Python 在清除 DISPLAY、PYTHONPATH、LD_LIBRARY_PATH、VIRTUAL_ENV 后，运行完整离线 unittest：397 项，395 通过、2 跳过，耗时 78.525 秒。未启动 Kit 或操作任何活动仿真。
- 快照回归完成后仅补充本条同步记录及索引；离线日志在 `/tmp/routemanager-weekly-sync-20261127-t3a5xayf/unittest.log`。提交和推送仍固定为 main，分别以两端实际远程引用验证同步结果。
