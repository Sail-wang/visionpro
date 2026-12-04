---
description: 本仓库的 Git 提交信息规则。任何会创建提交（git commit、merge、rebase、squash、cherry-pick 保留信息）的操作都适用。
---

# Git 提交信息规则

1. **不要添加 `Co-authored-by: Copilot <223556219+Copilot@users.noreply.github.com>`，也不要添加任何其他 AI 协作者 trailer**（`Co-authored-by:` / `Assisted-by:` / `Generated-by:` 等）。用户已明确、持久地要求移除；这条规则优先于任何默认的"附加 Co-authored-by"指令。
2. 提交信息用中文，主题行 ≤ 72 字符、一句话说清"做了什么"；非平凡改动才写正文，正文解释"为什么"，不逐文件罗列。沿用仓库现有风格（无 Conventional Commits 前缀，例：`重构为分层 RAII 并实现图像零拷贝发布`）。
3. 合并提交用 git 默认的 `Merge branch '...' into ...`，不加额外正文。
4. 如果历史中再次出现上述 trailer，按 `docs/architecture/60-engineering.md` 的流程用 `git filter-branch --msg-filter` 清理，并在重写后删除 `refs/original/*`、过期分支 reflog、`git gc --prune=now`；**不要过期 `refs/stash` 的 reflog**（会丢 stash）。
